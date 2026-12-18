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

#include "ffmpeg_decoder.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/dict.h>
#include <libavutil/frame.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::image_overlay_rviz_plugin
{

namespace
{
// Decoding uses this many threads at most, so that it does not slow RViz down.
constexpr int max_decoder_threads = 4;

std::string toLower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](const unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return text;
}

bool endsWith(const std::string & text, const std::string & suffix)
{
  return text.size() >= suffix.size() &&
         text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

/// @brief Codec of the stream, from its codec or the encoder that made it.
std::string codecOf(const std::string & encoding)
{
  std::string name = toLower(encoding.substr(0, encoding.find(';')));
  // Encoders that are not named after their codec.
  if (name == "libx264" || name == "libx264rgb" || name == "libopenh264") {
    return "h264";
  }
  if (name == "libx265" || name == "libkvazaar") {
    return "hevc";
  }
  if (name == "libsvtav1" || name == "libaom-av1" || name == "librav1e") {
    return "av1";
  }
  // Hardware encoders, e.g. hevc_nvenc or av1_vaapi.
  for (const std::string suffix :
       {"_nvenc", "_vaapi", "_qsv", "_amf", "_v4l2m2m", "_videotoolbox"}) {
    if (endsWith(name, suffix)) {
      return name.substr(0, name.size() - suffix.size());
    }
  }
  return name;
}
}  // namespace

struct FfmpegDecoder::Impl
{
  std::string decoder_name;
  AVCodecContext * context{nullptr};
  AVPacket * packet{nullptr};
  AVFrame * frame{nullptr};
  // The latest completed frame. `frame` receives the next one.
  AVFrame * latest{nullptr};
  bool has_latest{false};
  SwsContext * scaler{nullptr};

  ~Impl()
  {
    sws_freeContext(scaler);
    av_frame_free(&latest);
    av_frame_free(&frame);
    av_packet_free(&packet);
    avcodec_free_context(&context);
  }
};

std::vector<std::string> FfmpegDecoder::decoderCandidates(const std::string & encoding)
{
  const std::string codec = codecOf(encoding);
  if (codec == "av1") {
    // The native av1 decoder of FFmpeg 4 only works with hardware acceleration.
    return {"libdav1d", "libaom-av1", "av1"};
  }
  return {codec};
}

FfmpegDecoder::FfmpegDecoder(const std::string & encoding, const std::string & decoder_name)
: impl_(std::make_unique<Impl>())
{
  const AVCodec * codec = nullptr;
  if (!decoder_name.empty()) {
    codec = avcodec_find_decoder_by_name(decoder_name.c_str());
    if (!codec) {
      throw std::runtime_error("the decoder '" + decoder_name + "' is not available");
    }
  } else {
    for (const auto & candidate : decoderCandidates(encoding)) {
      codec = avcodec_find_decoder_by_name(candidate.c_str());
      if (!codec) {
        // A codec name that is not also the name of a decoder, e.g. mpeg2video.
        const AVCodecDescriptor * descriptor = avcodec_descriptor_get_by_name(candidate.c_str());
        codec = descriptor ? avcodec_find_decoder(descriptor->id) : nullptr;
      }
      if (codec) {
        break;
      }
    }
    if (!codec) {
      throw std::runtime_error("no decoder is available for the encoding '" + encoding + "'");
    }
  }

  impl_->decoder_name = codec->name;
  impl_->context = avcodec_alloc_context3(codec);
  impl_->packet = av_packet_alloc();
  impl_->frame = av_frame_alloc();
  impl_->latest = av_frame_alloc();
  if (!impl_->context || !impl_->packet || !impl_->frame || !impl_->latest) {
    throw std::runtime_error("out of memory");
  }
  impl_->context->thread_count = max_decoder_threads;
  // Threads that decode several frames at once delay each frame by as many frames, which is too
  // late for a live view. Threads within a frame do not.
  impl_->context->thread_type = FF_THREAD_SLICE;
  impl_->context->flags |= AV_CODEC_FLAG_LOW_DELAY;
  // libdav1d decodes several frames at once on its own threads, whatever thread_type says. The
  // option is called framethreads in FFmpeg 4 and max_frame_delay from FFmpeg 5 on. A decoder
  // ignores the options that it does not know.
  AVDictionary * options = nullptr;
  av_dict_set(&options, "framethreads", "1", 0);
  av_dict_set(&options, "max_frame_delay", "1", 0);
  const int result = avcodec_open2(impl_->context, codec, &options);
  av_dict_free(&options);
  if (result < 0) {
    throw std::runtime_error("the decoder '" + impl_->decoder_name + "' cannot be opened");
  }
}

FfmpegDecoder::~FfmpegDecoder() = default;

const std::string & FfmpegDecoder::decoderName() const
{
  return impl_->decoder_name;
}

bool FfmpegDecoder::decode(const uint8_t * data, const std::size_t size, const int64_t pts)
{
  if (!data || size == 0) {
    return false;
  }
  // The packet refers to the data without copying it. It is used before this function returns.
  av_packet_unref(impl_->packet);
  impl_->packet->data = const_cast<uint8_t *>(data);
  impl_->packet->size = static_cast<int>(size);
  impl_->packet->pts = pts;
  if (avcodec_send_packet(impl_->context, impl_->packet) < 0) {
    return false;
  }

  bool has_new_frame = false;
  while (avcodec_receive_frame(impl_->context, impl_->frame) == 0) {
    // Only the latest frame is kept: it takes the place of the previous one.
    av_frame_unref(impl_->latest);
    av_frame_move_ref(impl_->latest, impl_->frame);
    impl_->has_latest = true;
    has_new_frame = true;
  }
  return has_new_frame;
}

QSize FfmpegDecoder::frameSize() const
{
  return impl_->has_latest ? QSize(impl_->latest->width, impl_->latest->height) : QSize();
}

std::optional<QImage> FfmpegDecoder::latestImage(const int width)
{
  if (!impl_->has_latest || width <= 0) {
    return std::nullopt;
  }
  const AVFrame * source = impl_->latest;
  if (source->width <= 0 || source->height <= 0) {
    return std::nullopt;
  }
  const int height = std::max(
    1, static_cast<int>(std::lround(
         static_cast<double>(width) * source->height / static_cast<double>(source->width))));

  // QImage::Format_ARGB32 is stored as B, G, R, A bytes on a little endian machine, which is what
  // AV_PIX_FMT_BGRA means.
  QImage image(width, height, QImage::Format_ARGB32);
  impl_->scaler = sws_getCachedContext(
    impl_->scaler, source->width, source->height, static_cast<AVPixelFormat>(source->format), width,
    height, AV_PIX_FMT_BGRA, SWS_BILINEAR, nullptr, nullptr, nullptr);
  if (!impl_->scaler) {
    return std::nullopt;
  }
  uint8_t * destination[] = {image.bits()};
  const int destination_stride[] = {static_cast<int>(image.bytesPerLine())};
  sws_scale(
    impl_->scaler, source->data, source->linesize, 0, source->height, destination,
    destination_stride);
  return image;
}

}  // namespace autoware::image_overlay_rviz_plugin
