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
#include "test_stream.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using autoware::image_overlay_rviz_plugin::FrameWorker;
using autoware::image_overlay_rviz_plugin::test::encodeTestStream;

/// @brief Waits for the worker to make an image.
std::optional<QImage> waitForImage(FrameWorker & worker)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto image = worker.takeImage()) {
      return image;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return std::nullopt;
}

QImage solidImage(const QColor & color, const int width)
{
  QImage image(width, width / 2, QImage::Format_ARGB32);
  image.fill(color);
  return image;
}
}  // namespace

TEST(FrameWorker, MakesImageOfWidth)
{
  FrameWorker worker;
  worker.setWidth(40);
  worker.pushConversion([](const int width) { return solidImage(Qt::red, width); });

  const auto image = waitForImage(worker);
  ASSERT_TRUE(image);
  EXPECT_EQ(image->width(), 40);
  // An image is taken once.
  EXPECT_FALSE(worker.takeImage());
}

TEST(FrameWorker, KeepsOnlyNewestConversion)
{
  FrameWorker worker;
  // The first conversion blocks the worker until the others are queued.
  std::promise<void> release;
  auto released = release.get_future().share();
  worker.pushConversion([released](const int width) {
    released.wait();
    return solidImage(Qt::red, width);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  int conversion_count = 0;
  for (const QColor color : {Qt::green, Qt::blue}) {
    worker.pushConversion([&conversion_count, color](const int width) {
      ++conversion_count;
      return solidImage(color, width);
    });
  }
  release.set_value();

  std::optional<QImage> image;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto taken = worker.takeImage()) {
      image = taken;
      if (qBlue(image->pixel(0, 0)) > 200) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(image);
  EXPECT_GT(qBlue(image->pixel(0, 0)), 200);
  // The green image was replaced by the blue one before it was made.
  EXPECT_EQ(conversion_count, 1);
}

TEST(FrameWorker, DecodesPacketsInOrder)
{
  const auto packets = encodeTestStream("libx264", 10, 5);
  if (packets.empty()) {
    GTEST_SKIP() << "libx264 is not available";
  }
  FrameWorker worker;
  worker.setWidth(32);
  auto stream =
    std::make_shared<std::vector<autoware::image_overlay_rviz_plugin::test::EncodedPacket>>(
      packets);
  for (const auto & encoded : *stream) {
    FrameWorker::Packet packet;
    packet.owner = stream;
    packet.data = encoded.data.data();
    packet.size = encoded.data.size();
    packet.pts = encoded.pts;
    packet.is_key_frame = encoded.is_key_frame;
    packet.encoding = "h264";
    worker.pushPacket(std::move(packet));
  }

  // The newest frame of the stream is blue.
  std::optional<QImage> image;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto taken = worker.takeImage()) {
      image = taken;
      if (qBlue(image->pixel(16, 12)) > 180) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(image);
  EXPECT_GT(qBlue(image->pixel(16, 12)), 180);
  const auto status = worker.takeStatus();
  EXPECT_EQ(status.decoder, "h264");
  EXPECT_TRUE(status.error.empty());
}

TEST(FrameWorker, ReportsUnknownEncoding)
{
  FrameWorker worker;
  auto data = std::make_shared<std::vector<uint8_t>>(10, 0);
  FrameWorker::Packet packet;
  packet.owner = data;
  packet.data = data->data();
  packet.size = data->size();
  packet.encoding = "not_a_codec";
  worker.pushPacket(std::move(packet));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  FrameWorker::Status status;
  while (std::chrono::steady_clock::now() < deadline && status.error.empty()) {
    status = worker.takeStatus();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_NE(status.error.find("not_a_codec"), std::string::npos) << status.error;
}

TEST(FrameWorker, ForgetsQueuedImagesOnReset)
{
  FrameWorker worker;
  worker.pushConversion([](const int width) { return solidImage(Qt::red, width); });
  ASSERT_TRUE(waitForImage(worker));

  worker.pushConversion([](const int width) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return solidImage(Qt::green, width);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  // The image that is being made belongs to the topic before the reset.
  worker.reset();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_FALSE(worker.takeImage());
}
