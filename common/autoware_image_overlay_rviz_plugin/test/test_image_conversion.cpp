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

#include <QBuffer>
#include <QByteArray>

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

using autoware::image_overlay_rviz_plugin::convertImage;
using autoware::image_overlay_rviz_plugin::decodeCompressedImage;

TEST(ImageConversion, DecodesJpegAndPng)
{
  QImage source(64, 32, QImage::Format_RGB888);
  source.fill(QColor(200, 30, 30));
  for (const char * format : {"JPG", "PNG"}) {
    QByteArray bytes;
    QBuffer buffer(&bytes);
    buffer.open(QIODevice::WriteOnly);
    ASSERT_TRUE(source.save(&buffer, format));

    const auto image = decodeCompressedImage(
      reinterpret_cast<const uint8_t *>(bytes.constData()), static_cast<std::size_t>(bytes.size()),
      32);
    ASSERT_TRUE(image) << format;
    EXPECT_EQ(image->size(), QSize(32, 16)) << format;
    EXPECT_GT(qRed(image->pixel(16, 8)), 170) << format;
    EXPECT_LT(qBlue(image->pixel(16, 8)), 70) << format;
  }

  const std::vector<uint8_t> garbage(100, 7);
  EXPECT_FALSE(decodeCompressedImage(garbage.data(), garbage.size(), 32));
}

TEST(ImageConversion, ConvertsRawEncodings)
{
  // One pixel of each encoding: red.
  const std::vector<uint8_t> rgb = {255, 0, 0, 255, 0, 0};
  const std::vector<uint8_t> bgr = {0, 0, 255, 0, 0, 255};
  const auto from_rgb = convertImage("rgb8", 2, 1, 6, rgb.data(), rgb.size(), 2);
  const auto from_bgr = convertImage("bgr8", 2, 1, 6, bgr.data(), bgr.size(), 2);
  ASSERT_TRUE(from_rgb);
  ASSERT_TRUE(from_bgr);
  EXPECT_EQ(qRed(from_rgb->pixel(0, 0)), 255);
  EXPECT_EQ(qBlue(from_rgb->pixel(0, 0)), 0);
  EXPECT_EQ(qRed(from_bgr->pixel(0, 0)), 255);
  EXPECT_EQ(qBlue(from_bgr->pixel(0, 0)), 0);

  const std::vector<uint8_t> mono = {10, 200};
  const auto from_mono = convertImage("mono8", 2, 1, 2, mono.data(), mono.size(), 2);
  ASSERT_TRUE(from_mono);
  EXPECT_EQ(qGray(from_mono->pixel(1, 0)), 200);
}

TEST(ImageConversion, DoesNotReferToMessageData)
{
  std::vector<uint8_t> rgb = {255, 0, 0, 255, 0, 0};
  const auto image = convertImage("rgb8", 2, 1, 6, rgb.data(), rgb.size(), 2);
  ASSERT_TRUE(image);
  // The message may be gone when the image is painted.
  rgb.assign(rgb.size(), 0);
  EXPECT_EQ(qRed(image->pixel(0, 0)), 255);
}

TEST(ImageConversion, RejectsUnsupportedOrShortImages)
{
  const std::vector<uint8_t> data(6, 0);
  EXPECT_FALSE(convertImage("yuv422", 2, 1, 6, data.data(), data.size(), 2));
  EXPECT_FALSE(convertImage("rgb8", 2, 2, 6, data.data(), data.size(), 2));
  EXPECT_FALSE(convertImage("rgb8", 0, 1, 6, data.data(), data.size(), 2));
}
