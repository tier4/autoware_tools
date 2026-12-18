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
#include "camera_info_topic.hpp"
#include "rectifier.hpp"

#include <QImage>

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace
{
using autoware::image_overlay_rviz_plugin::cameraInfoTopicFor;
using autoware::image_overlay_rviz_plugin::CameraModel;
using autoware::image_overlay_rviz_plugin::Rectifier;

constexpr int width = 400;
constexpr int height = 300;
constexpr double fx = 300.0;
constexpr double fy = 300.0;
constexpr double cx = 200.0;
constexpr double cy = 150.0;
// The rectified image has a smaller focal length, so that it shows all of the distorted image.
constexpr double rectified_fx = 250.0;
constexpr double rectified_fy = 250.0;
constexpr double k1 = -0.2;

CameraModel plumbBob(const double distortion)
{
  CameraModel model;
  model.width = width;
  model.height = height;
  model.distortion_model = "plumb_bob";
  model.d = {distortion, 0.0, 0.0, 0.0, 0.0};
  model.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
  model.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  model.p = {rectified_fx, 0, cx, 0, 0, rectified_fy, cy, 0, 0, 0, 1, 0};
  return model;
}

/// @brief Where the camera images the point that the rectified image shows at (u, v).
std::pair<double, double> distort(const double u, const double v)
{
  const double x = (u - cx) / rectified_fx;
  const double y = (v - cy) / rectified_fy;
  const double radial = 1.0 + k1 * (x * x + y * y);
  return {fx * x * radial + cx, fy * y * radial + cy};
}

/// @brief An image of the given size with a white dot at (u, v) on black.
QImage dotImage(const int image_width, const int image_height, const double u, const double v)
{
  QImage image(image_width, image_height, QImage::Format_ARGB32);
  image.fill(Qt::black);
  for (int dy = -2; dy <= 2; ++dy) {
    for (int dx = -2; dx <= 2; ++dx) {
      image.setPixel(
        static_cast<int>(std::lround(u)) + dx, static_cast<int>(std::lround(v)) + dy, 0xffffffff);
    }
  }
  return image;
}

/// @brief Center of the bright pixels.
std::pair<double, double> brightCenter(const QImage & image)
{
  double sum = 0.0;
  double sum_x = 0.0;
  double sum_y = 0.0;
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const double weight = qGray(image.pixel(x, y)) > 100 ? qGray(image.pixel(x, y)) : 0.0;
      sum += weight;
      sum_x += weight * x;
      sum_y += weight * y;
    }
  }
  return sum > 0.0 ? std::make_pair(sum_x / sum, sum_y / sum) : std::make_pair(-1.0, -1.0);
}
}  // namespace

TEST(Rectifier, KeepsImageWithoutDistortion)
{
  CameraModel model = plumbBob(0.0);
  model.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
  Rectifier rectifier(model);
  const QImage image = dotImage(width, height, 120.0, 80.0);

  const auto [u, v] = brightCenter(rectifier.rectify(image));
  EXPECT_NEAR(u, 120.0, 0.5);
  EXPECT_NEAR(v, 80.0, 0.5);
}

TEST(Rectifier, RemovesRadialDistortion)
{
  Rectifier rectifier(plumbBob(k1));
  // A point near a corner, where the distortion is large.
  const double u = 60.0;
  const double v = 50.0;
  const auto [distorted_u, distorted_v] = distort(u, v);
  ASSERT_GT(std::hypot(distorted_u - u, distorted_v - v), 10.0);

  const auto [rectified_u, rectified_v] =
    brightCenter(rectifier.rectify(dotImage(width, height, distorted_u, distorted_v)));
  EXPECT_NEAR(rectified_u, u, 1.5);
  EXPECT_NEAR(rectified_v, v, 1.5);
}

TEST(Rectifier, ScalesCalibrationToSmallerImage)
{
  // Like an image that is scaled down to be shown: half the size of the calibration.
  Rectifier rectifier(plumbBob(k1));
  const double u = 60.0;
  const double v = 50.0;
  const auto [distorted_u, distorted_v] = distort(u, v);

  const auto [rectified_u, rectified_v] = brightCenter(
    rectifier.rectify(dotImage(width / 2, height / 2, distorted_u / 2.0, distorted_v / 2.0)));
  EXPECT_NEAR(rectified_u, u / 2.0, 1.0);
  EXPECT_NEAR(rectified_v, v / 2.0, 1.0);
}

TEST(Rectifier, MakesUnseenPixelsTransparent)
{
  // With a focal length that is larger in the rectified image than in the camera, the rectified
  // image would show more than the camera sees at its edges, with the distortion that bulges them.
  CameraModel model = plumbBob(0.3);
  Rectifier rectifier(model);
  QImage image(width, height, QImage::Format_ARGB32);
  image.fill(Qt::white);

  const QImage rectified = rectifier.rectify(image);
  EXPECT_EQ(qAlpha(rectified.pixel(0, 0)), 0);
  EXPECT_EQ(qAlpha(rectified.pixel(width / 2, height / 2)), 255);
}

TEST(Rectifier, RejectsUnsupportedCalibration)
{
  CameraModel model = plumbBob(k1);
  model.distortion_model = "unknown_model";
  EXPECT_THROW(Rectifier{model}, std::invalid_argument);

  model = plumbBob(k1);
  model.k = {};
  EXPECT_THROW(Rectifier{model}, std::invalid_argument);

  model = plumbBob(k1);
  model.width = 0;
  EXPECT_THROW(Rectifier{model}, std::invalid_argument);
}

TEST(Rectifier, RejectsImageOfOtherAspectRatio)
{
  Rectifier rectifier(plumbBob(k1));
  QImage image(width, width, QImage::Format_ARGB32);
  image.fill(Qt::black);
  EXPECT_THROW(rectifier.rectify(image), std::invalid_argument);
}

TEST(Rectifier, SupportsFisheyeModel)
{
  CameraModel model = plumbBob(0.0);
  model.distortion_model = "equidistant";
  model.d = {0.0, 0.0, 0.0, 0.0};
  model.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
  Rectifier rectifier(model);
  // Without distortion coefficients the equidistant model still bends: a point on the optical
  // axis stays where it is.
  const auto [u, v] = brightCenter(rectifier.rectify(dotImage(width, height, cx, cy)));
  EXPECT_NEAR(u, cx, 0.5);
  EXPECT_NEAR(v, cy, 0.5);

  model.d = {0.0};
  EXPECT_THROW(Rectifier{model}, std::invalid_argument);
}

TEST(CameraInfoTopic, IsNextToImage)
{
  EXPECT_EQ(
    cameraInfoTopicFor("/sensing/camera/camera0/image_raw/compressed"),
    "/sensing/camera/camera0/camera_info");
  EXPECT_EQ(cameraInfoTopicFor("/camera/image_raw/ffmpeg"), "/camera/camera_info");
  EXPECT_EQ(cameraInfoTopicFor("/camera/image_raw"), "/camera/camera_info");
  EXPECT_EQ(cameraInfoTopicFor("/image_raw"), "/camera_info");
  // An image topic that is called like a transport is not a transport.
  EXPECT_EQ(cameraInfoTopicFor("/compressed"), "/camera_info");
}
