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

#ifndef FRAME_WORKER_HPP_
#define FRAME_WORKER_HPP_

#include "rectifier.hpp"

#include <QImage>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace autoware::image_overlay_rviz_plugin
{

class FfmpegDecoder;

/// @brief Turns received images into images of the overlay's size on a thread of its own, so that
/// decoding does not slow the rendering of RViz down.
class FrameWorker
{
public:
  /// @brief One packet of a video stream, e.g. of `ffmpeg_image_transport_msgs/msg/FFMPEGPacket`.
  struct Packet
  {
    /// Keeps `data` alive, e.g. the message that holds it.
    std::shared_ptr<const void> owner;
    const uint8_t * data{nullptr};
    std::size_t size{0};
    int64_t pts{0};
    bool is_key_frame{false};
    std::string encoding;
  };

  /// @brief Makes an image of the given width from a received image, e.g. by decoding a JPEG.
  using Conversion = std::function<std::optional<QImage>(int width)>;

  struct Status
  {
    /// Name of the video decoder in use, empty if none.
    std::string decoder;
    /// Why the latest image could not be made, empty if it could.
    std::string error;
    /// Whether the images are rectified, and why not if they should be.
    bool is_rectified{false};
    std::string rectification_error;
    /// Images made since the last call to takeStatus().
    std::size_t frame_count{0};
    /// Packets that were dropped since the last call to takeStatus(), because decoding did not
    /// keep up.
    std::size_t dropped_packet_count{0};
    /// Average time to decode a packet or to convert an image [ms].
    double average_processing_time{0.0};
  };

  FrameWorker();
  ~FrameWorker();

  FrameWorker(const FrameWorker &) = delete;
  FrameWorker & operator=(const FrameWorker &) = delete;

  /// @brief Width of the images that are made. It applies from the next image.
  void setWidth(int width);

  /// @brief Calibration with which the images are rectified, or std::nullopt to show them as they
  /// are.
  void setCameraModel(const std::optional<CameraModel> & model);

  /// @brief libavcodec decoder for the video packets, e.g. `av1_cuvid`. Empty chooses one by the
  /// encoding. The decoder is created again with the next packet.
  void setDecoderName(const std::string & name);

  /// @brief Queues a packet of a video stream. Every packet is decoded in order, because the
  /// packets depend on each other. If decoding falls behind, the queued packets are dropped and
  /// decoding resumes at the next key frame.
  void pushPacket(Packet packet);

  /// @brief Queues an image that does not depend on other images. Only the newest one is kept,
  /// because only the newest one is shown.
  void pushConversion(Conversion conversion);

  /// @brief Forgets the queued images and the state of the video decoder, e.g. when the topic
  /// changes.
  void reset();

  /// @brief Returns the latest image if it was made since the last call.
  std::optional<QImage> takeImage();

  /// @brief Returns the status and starts counting the frames and the dropped packets anew.
  Status takeStatus();

private:
  void run();
  /// @return The image, or std::nullopt if the packet completed none.
  std::optional<QImage> decode(const Packet & packet, int width);

  std::mutex mutex_;
  std::condition_variable condition_;
  bool is_stopping_{false};
  std::deque<Packet> packets_;
  std::optional<Conversion> conversion_;
  bool needs_reset_{false};
  // Counts the resets, so that an image that was being made during a reset is dropped.
  std::size_t generation_{0};
  int width_{480};
  std::string decoder_name_;
  bool is_decoder_name_changed_{false};
  std::optional<CameraModel> camera_model_;
  bool is_camera_model_changed_{false};
  std::optional<QImage> image_;
  Status status_;
  double total_processing_time_{0.0};
  std::size_t processed_count_{0};
  // After packets were dropped, the decoder waits for a key frame.
  bool is_waiting_for_key_frame_{false};
  std::size_t packets_without_key_frame_{0};

  // Only used by the worker thread.
  std::unique_ptr<FfmpegDecoder> decoder_;
  std::string decoder_encoding_;
  std::unique_ptr<Rectifier> rectifier_;

  std::thread thread_;
};

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // FRAME_WORKER_HPP_
