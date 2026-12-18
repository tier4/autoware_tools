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

#ifndef IMAGE_CONVERSION_HPP_
#define IMAGE_CONVERSION_HPP_

#include <QImage>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace autoware::image_overlay_rviz_plugin
{

/// @brief Decodes a `sensor_msgs/msg/CompressedImage`, e.g. a JPEG or a PNG, and scales it to
/// `width` with its aspect ratio.
/// @return std::nullopt if the data cannot be decoded.
std::optional<QImage> decodeCompressedImage(const uint8_t * data, std::size_t size, int width);

/// @brief Converts a `sensor_msgs/msg/Image` and scales it to `width` with its aspect ratio.
///
/// The encodings `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8` and `mono16` are supported.
/// @return std::nullopt if the encoding is not supported or the data is too short.
std::optional<QImage> convertImage(
  const std::string & encoding, uint32_t image_width, uint32_t image_height, uint32_t step,
  const uint8_t * data, std::size_t size, int width);

/// @brief Scales `image` to `width` with its aspect ratio, as ARGB32 to be painted.
QImage scaleToWidth(const QImage & image, int width);

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // IMAGE_CONVERSION_HPP_
