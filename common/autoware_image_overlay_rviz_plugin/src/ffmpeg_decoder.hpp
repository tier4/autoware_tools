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

#ifndef FFMPEG_DECODER_HPP_
#define FFMPEG_DECODER_HPP_

#include <QImage>
#include <QSize>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::image_overlay_rviz_plugin
{

/// @brief Decodes the packets of a video stream, e.g. the payload of
/// `ffmpeg_image_transport_msgs/msg/FFMPEGPacket`, with libavcodec.
///
/// The packets of a stream depend on each other, so every packet has to be decoded in order. Only
/// the latest frame is kept, and it is converted to an image when it is asked for.
class FfmpegDecoder
{
public:
  /// @brief Decoders to try for an encoding, the preferred one first.
  ///
  /// The encoding is the codec, e.g. `av1`, `h264` or `hevc`, or the name of the encoder that made
  /// the stream, e.g. `libx264` or `hevc_nvenc`, optionally followed by `;` and options.
  static std::vector<std::string> decoderCandidates(const std::string & encoding);

  /// @param encoding Encoding of the stream, see decoderCandidates().
  /// @param decoder_name libavcodec decoder to use, e.g. `av1_cuvid`. Empty chooses one by the
  /// encoding.
  /// @throws std::runtime_error if no decoder is available.
  explicit FfmpegDecoder(const std::string & encoding, const std::string & decoder_name = "");
  ~FfmpegDecoder();

  FfmpegDecoder(const FfmpegDecoder &) = delete;
  FfmpegDecoder & operator=(const FfmpegDecoder &) = delete;

  /// @brief Name of the libavcodec decoder in use.
  const std::string & decoderName() const;

  /// @brief Feeds one packet to the decoder.
  /// @return true if it completed a new frame. A packet that cannot be decoded, e.g. one that
  /// depends on a key frame that was not received, completes none.
  bool decode(const uint8_t * data, std::size_t size, int64_t pts);

  /// @brief Size of the latest frame, empty before the first one.
  QSize frameSize() const;

  /// @brief Converts the latest frame to an image of the given width, with the aspect ratio of the
  /// frame. The conversion also scales, which is much cheaper than scaling the full image later.
  /// @return std::nullopt before the first frame.
  std::optional<QImage> latestImage(int width);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // FFMPEG_DECODER_HPP_
