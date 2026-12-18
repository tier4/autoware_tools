// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "frame_worker.hpp"

#include "ffmpeg_decoder.hpp"
#include "image_conversion.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace autoware::image_overlay_rviz_plugin
{

namespace
{
// Packets that may wait to be decoded, about 3 s of a 10 Hz stream. More means that decoding does
// not keep up, and the queued packets are dropped.
constexpr std::size_t max_queued_packets = 30;
// An image that is rectified is made this many times wider than shown, then rectified and scaled
// down, so that the remapping does not lose detail.
constexpr int rectification_oversampling = 2;
// A stream that does not mark its key frames is decoded again after this many packets, at the
// price of broken images until the next key frame.
constexpr std::size_t max_packets_without_key_frame = 100;
}  // namespace

FrameWorker::FrameWorker() : thread_([this]() { run(); })
{
}

FrameWorker::~FrameWorker()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_stopping_ = true;
  }
  condition_.notify_all();
  thread_.join();
}

void FrameWorker::setWidth(const int width)
{
  std::lock_guard<std::mutex> lock(mutex_);
  width_ = width;
}

void FrameWorker::setDecoderName(const std::string & name)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (name != decoder_name_) {
    decoder_name_ = name;
    is_decoder_name_changed_ = true;
  }
}

void FrameWorker::setCameraModel(const std::optional<CameraModel> & model)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (model != camera_model_) {
    camera_model_ = model;
    is_camera_model_changed_ = true;
  }
}

void FrameWorker::pushPacket(Packet packet)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_waiting_for_key_frame_) {
      if (!packet.is_key_frame && packets_without_key_frame_ < max_packets_without_key_frame) {
        ++packets_without_key_frame_;
        ++status_.dropped_packet_count;
        return;
      }
      is_waiting_for_key_frame_ = false;
    }
    if (packets_.size() >= max_queued_packets) {
      // The packets of the queue depend on each other, so they are all dropped, and so are the
      // packets up to the next key frame, which does not depend on earlier packets.
      status_.dropped_packet_count += packets_.size() + 1;
      packets_.clear();
      is_waiting_for_key_frame_ = !packet.is_key_frame;
      packets_without_key_frame_ = 0;
      if (is_waiting_for_key_frame_) {
        return;
      }
    }
    packets_.push_back(std::move(packet));
  }
  condition_.notify_one();
}

void FrameWorker::pushConversion(Conversion conversion)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    conversion_ = std::move(conversion);
  }
  condition_.notify_one();
}

void FrameWorker::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  packets_.clear();
  conversion_.reset();
  image_.reset();
  is_waiting_for_key_frame_ = false;
  needs_reset_ = true;
  ++generation_;
  // The rectifier is made again, so that its status is reported again.
  is_camera_model_changed_ = true;
  status_ = Status{};
  total_processing_time_ = 0.0;
  processed_count_ = 0;
}

std::optional<QImage> FrameWorker::takeImage()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto image = std::move(image_);
  image_.reset();
  return image;
}

FrameWorker::Status FrameWorker::takeStatus()
{
  std::lock_guard<std::mutex> lock(mutex_);
  Status status = status_;
  status.average_processing_time =
    processed_count_ > 0 ? total_processing_time_ / static_cast<double>(processed_count_) : 0.0;
  status_.frame_count = 0;
  status_.dropped_packet_count = 0;
  total_processing_time_ = 0.0;
  processed_count_ = 0;
  return status;
}

void FrameWorker::run()
{
  while (true) {
    std::optional<Packet> packet;
    std::optional<Conversion> conversion;
    int width = 0;
    std::string decoder_name;
    bool is_decoder_name_changed = false;
    std::optional<std::optional<CameraModel>> changed_camera_model;
    std::size_t generation = 0;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock, [this]() {
        return is_stopping_ || !packets_.empty() || conversion_.has_value() || needs_reset_;
      });
      if (is_stopping_) {
        return;
      }
      if (needs_reset_) {
        needs_reset_ = false;
        decoder_.reset();
        decoder_encoding_.clear();
        continue;
      }
      if (!packets_.empty()) {
        packet = std::move(packets_.front());
        packets_.pop_front();
      } else {
        conversion = std::move(conversion_);
        conversion_.reset();
      }
      width = width_;
      generation = generation_;
      decoder_name = decoder_name_;
      is_decoder_name_changed = is_decoder_name_changed_;
      is_decoder_name_changed_ = false;
      if (is_camera_model_changed_) {
        changed_camera_model = camera_model_;
        is_camera_model_changed_ = false;
      }
    }

    std::string rectification_error;
    if (changed_camera_model) {
      rectifier_.reset();
      if (*changed_camera_model) {
        try {
          rectifier_ = std::make_unique<Rectifier>(**changed_camera_model);
        } catch (const std::exception & e) {
          rectification_error = e.what();
        }
      }
    }
    // The image is made wider than shown, to be rectified.
    const int make_width = rectifier_ ? width * rectification_oversampling : width;

    // The work below runs without the lock, so that the callbacks can queue more meanwhile.
    const auto start = std::chrono::steady_clock::now();
    std::optional<QImage> image;
    std::string error;
    std::string decoder_in_use;
    try {
      if (packet) {
        if (is_decoder_name_changed || !decoder_ || packet->encoding != decoder_encoding_) {
          decoder_.reset();
          decoder_ = std::make_unique<FfmpegDecoder>(packet->encoding, decoder_name);
          decoder_encoding_ = packet->encoding;
        }
        decoder_in_use = decoder_->decoderName();
        image = decode(*packet, make_width);
      } else if (conversion) {
        image = (*conversion)(make_width);
        if (!image) {
          error = "The image cannot be decoded.";
        }
      }
    } catch (const std::exception & e) {
      decoder_.reset();
      error = e.what();
    }
    if (image && rectifier_) {
      try {
        image = scaleToWidth(rectifier_->rectify(*image), width);
      } catch (const std::exception & e) {
        // The image is shown as it is.
        rectification_error = e.what();
        image = scaleToWidth(*image, width);
      }
    }
    const double elapsed =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    std::lock_guard<std::mutex> lock(mutex_);
    if (generation != generation_) {
      continue;  // made from what was received before a reset
    }
    total_processing_time_ += elapsed;
    ++processed_count_;
    if (packet) {
      status_.decoder = decoder_in_use;
    } else if (conversion) {
      status_.decoder.clear();
    }
    if (image) {
      image_ = std::move(image);
      ++status_.frame_count;
      status_.error.clear();
      status_.is_rectified = rectifier_ && rectification_error.empty();
    } else if (!error.empty()) {
      status_.error = error;
    }
    if (changed_camera_model || !rectification_error.empty() || status_.is_rectified) {
      status_.rectification_error = rectification_error;
    }
  }
}

std::optional<QImage> FrameWorker::decode(const Packet & packet, const int width)
{
  if (!decoder_->decode(packet.data, packet.size, packet.pts)) {
    return std::nullopt;
  }
  // The image is only made for the newest frame: the queued packets complete newer ones.
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!packets_.empty()) {
      return std::nullopt;
    }
  }
  return decoder_->latestImage(width);
}

}  // namespace autoware::image_overlay_rviz_plugin
