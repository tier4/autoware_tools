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

#include "rectifier.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::image_overlay_rviz_plugin
{

namespace
{
// Aspect ratios that differ by less than this are taken to be the same, e.g. after rounding.
constexpr double aspect_tolerance = 0.01;
}  // namespace

struct Rectifier::Maps
{
  QSize size;
  cv::Mat map_x;
  cv::Mat map_y;
};

Rectifier::Rectifier(const CameraModel & model) : model_(model)
{
  if (model.width <= 0 || model.height <= 0) {
    throw std::invalid_argument("the calibration has no image size");
  }
  if (model.k[0] == 0.0 || model.k[4] == 0.0 || model.p[0] == 0.0 || model.p[5] == 0.0) {
    throw std::invalid_argument("the calibration has no camera matrix");
  }
  if (model.distortion_model == "equidistant") {
    if (model.d.size() < 4) {
      throw std::invalid_argument("equidistant needs 4 distortion coefficients");
    }
  } else if (
    model.distortion_model != "plumb_bob" && model.distortion_model != "rational_polynomial") {
    throw std::invalid_argument(
      "the distortion model '" + model.distortion_model + "' is not supported");
  }
}

Rectifier::~Rectifier() = default;

QImage Rectifier::rectify(const QImage & image)
{
  if (image.isNull()) {
    return image;
  }
  const double model_aspect = static_cast<double>(model_.width) / model_.height;
  const double image_aspect = static_cast<double>(image.width()) / image.height();
  if (std::abs(image_aspect / model_aspect - 1.0) > aspect_tolerance) {
    throw std::invalid_argument(
      "the image is " + std::to_string(image.width()) + " x " + std::to_string(image.height()) +
      ", but the calibration is for " + std::to_string(model_.width) + " x " +
      std::to_string(model_.height));
  }

  if (!maps_ || maps_->size != image.size()) {
    // The calibration is scaled to the image: the rows of K and P that make pixels.
    const double scale_x = static_cast<double>(image.width()) / model_.width;
    const double scale_y = static_cast<double>(image.height()) / model_.height;
    cv::Matx33d k(model_.k.data());
    cv::Matx33d r(model_.r.data());
    cv::Matx33d p(
      model_.p[0], model_.p[1], model_.p[2], model_.p[4], model_.p[5], model_.p[6], model_.p[8],
      model_.p[9], model_.p[10]);
    for (int column = 0; column < 3; ++column) {
      k(0, column) *= scale_x;
      k(1, column) *= scale_y;
      p(0, column) *= scale_x;
      p(1, column) *= scale_y;
    }
    // A calibration without a rotation, e.g. of a monocular camera, may leave R zero.
    if (cv::norm(r) == 0.0) {
      r = cv::Matx33d::eye();
    }

    auto maps = std::make_unique<Maps>();
    maps->size = image.size();
    const cv::Size size(image.width(), image.height());
    const cv::Mat d(model_.d, true);
    if (model_.distortion_model == "equidistant") {
      cv::fisheye::initUndistortRectifyMap(
        k, d.rowRange(0, 4), r, p, size, CV_32FC1, maps->map_x, maps->map_y);
    } else {
      cv::initUndistortRectifyMap(k, d, r, p, size, CV_32FC1, maps->map_x, maps->map_y);
    }
    maps_ = std::move(maps);
  }

  // The image is shared with OpenCV without copying it.
  const QImage source = image.convertToFormat(QImage::Format_ARGB32);
  const cv::Mat source_mat(
    source.height(), source.width(), CV_8UC4, const_cast<uchar *>(source.constBits()),
    static_cast<std::size_t>(source.bytesPerLine()));
  QImage result(source.size(), QImage::Format_ARGB32);
  cv::Mat result_mat(
    result.height(), result.width(), CV_8UC4, result.bits(),
    static_cast<std::size_t>(result.bytesPerLine()));
  // The pixels that the camera does not see are transparent, so that the scene shows through.
  cv::remap(
    source_mat, result_mat, maps_->map_x, maps_->map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
    cv::Scalar(0, 0, 0, 0));
  return result;
}

}  // namespace autoware::image_overlay_rviz_plugin
