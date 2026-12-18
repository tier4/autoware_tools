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

#ifndef RECTIFIER_HPP_
#define RECTIFIER_HPP_

#include <QImage>
#include <QSize>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace autoware::image_overlay_rviz_plugin
{

/// @brief Calibration of a camera, as in `sensor_msgs/msg/CameraInfo`.
struct CameraModel
{
  /// Size of the image that the calibration is for.
  int width{0};
  int height{0};
  /// `plumb_bob`, `rational_polynomial` or `equidistant`.
  std::string distortion_model;
  std::vector<double> d;
  std::array<double, 9> k{};
  std::array<double, 9> r{};
  std::array<double, 12> p{};

  bool operator==(const CameraModel & other) const
  {
    return width == other.width && height == other.height &&
           distortion_model == other.distortion_model && d == other.d && k == other.k &&
           r == other.r && p == other.p;
  }
  bool operator!=(const CameraModel & other) const { return !(*this == other); }
};

/// @brief Removes the lens distortion of images, like image_proc, as the projection matrix P of
/// the calibration describes.
///
/// The images may be smaller than the calibration, e.g. scaled down to be shown, as long as they
/// have the same aspect ratio. The calibration is scaled to them, so that only as many pixels are
/// remapped as are shown.
class Rectifier
{
public:
  /// @throws std::invalid_argument if the distortion model is not supported or the calibration is
  /// incomplete.
  explicit Rectifier(const CameraModel & model);
  ~Rectifier();

  Rectifier(const Rectifier &) = delete;
  Rectifier & operator=(const Rectifier &) = delete;

  const CameraModel & model() const { return model_; }

  /// @brief Returns the rectified image, of the same size as `image`.
  /// @throws std::invalid_argument if the aspect ratio of `image` differs from the calibration's.
  QImage rectify(const QImage & image);

private:
  struct Maps;

  CameraModel model_;
  std::unique_ptr<Maps> maps_;
};

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // RECTIFIER_HPP_
