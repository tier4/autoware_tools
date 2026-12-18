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

#include "image_conversion.hpp"

#include <algorithm>
#include <cstdint>
#include <string>

namespace autoware::image_overlay_rviz_plugin
{

QImage scaleToWidth(const QImage & image, const int width)
{
  if (image.isNull() || width <= 0) {
    return {};
  }
  const QImage scaled =
    image.width() == width ? image : image.scaledToWidth(width, Qt::SmoothTransformation);
  return scaled.convertToFormat(QImage::Format_ARGB32);
}

std::optional<QImage> decodeCompressedImage(
  const uint8_t * data, const std::size_t size, const int width)
{
  QImage image;
  // Qt detects the format, e.g. JPEG or PNG, from the data.
  if (!data || size == 0 || !image.loadFromData(data, static_cast<int>(size))) {
    return std::nullopt;
  }
  return scaleToWidth(image, width);
}

std::optional<QImage> convertImage(
  const std::string & encoding, const uint32_t image_width, const uint32_t image_height,
  const uint32_t step, const uint8_t * data, const std::size_t size, const int width)
{
  if (!data || image_width == 0 || image_height == 0 || step == 0) {
    return std::nullopt;
  }

  QImage::Format format = QImage::Format_Invalid;
  bool swap_red_blue = false;
  if (encoding == "rgb8") {
    format = QImage::Format_RGB888;
  } else if (encoding == "bgr8") {
    format = QImage::Format_RGB888;
    swap_red_blue = true;
  } else if (encoding == "rgba8") {
    format = QImage::Format_RGBA8888;
  } else if (encoding == "bgra8") {
    // Stored as B, G, R, A bytes on a little endian machine.
    format = QImage::Format_ARGB32;
  } else if (encoding == "mono8") {
    format = QImage::Format_Grayscale8;
  } else if (encoding == "mono16") {
    format = QImage::Format_Grayscale16;
  } else {
    return std::nullopt;
  }

  const std::size_t needed = static_cast<std::size_t>(step) * image_height;
  if (size < needed) {
    return std::nullopt;
  }
  // The image refers to the message data, so it is scaled, which copies it, before it is returned.
  QImage image(
    data, static_cast<int>(image_width), static_cast<int>(image_height), static_cast<int>(step),
    format);
  if (swap_red_blue) {
    image = image.rgbSwapped();
  }
  QImage scaled = scaleToWidth(image, width);
  if (scaled.constBits() == image.constBits()) {
    scaled = scaled.copy();
  }
  return scaled;
}

}  // namespace autoware::image_overlay_rviz_plugin
