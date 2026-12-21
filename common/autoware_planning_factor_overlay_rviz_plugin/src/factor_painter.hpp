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

#ifndef FACTOR_PAINTER_HPP_
#define FACTOR_PAINTER_HPP_

#include "planning_factor.hpp"

#include <QColor>
#include <QPainter>
#include <QRectF>
#include <QSize>
#include <QString>

#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

/// @brief Colors of the factors. They stay visible on the dark backdrop.
namespace factor_colors
{
/// A point at which the vehicle stops.
const QColor stop(239, 83, 80);
/// A point at which the vehicle slows down.
const QColor slow_down(255, 213, 79);
/// A section along which the vehicle shifts or turns.
const QColor steering(79, 195, 247);
}  // namespace factor_colors

struct FactorOverlayStyle
{
  /// Width of the overlay in pixels. The strip spans it.
  int width{360};
  /// Size of the text in pixels. The strip and the rows follow it.
  int font_size{11};
  /// Opacity of the dark backdrop; 0 draws only the strip and the list.
  double background_alpha{0.5};
  /// Distance ahead of the vehicle that the strip shows [m].
  double range{100.0};
  /// Rows of the list. The overlay has room for them whether there are factors or not, so that
  /// it keeps its size. 0 draws only the strip.
  int rows{4};
  /// Factors are not known, e.g. before the first message, which is said instead of "no factors".
  bool has_data{true};
};

/// @brief Size in pixels that drawFactorOverlay() needs. It does not depend on the factors, so
/// the overlay keeps its size while they change.
QSize measureFactorOverlay(const FactorOverlayStyle & style);

/// @brief Draws a strip of the road ahead, with the vehicle at its left end and the factors at
/// their distances, and below it a list of the nearest factors, from the top left corner of the
/// painter's device.
/// @param factors Factors, the nearest first, as mergeFactors() returns them.
void drawFactorOverlay(
  QPainter & painter, const std::vector<Factor> & factors, const FactorOverlayStyle & style);

/// @brief Rectangle of the strip in the coordinates in which drawFactorOverlay() draws. Its left
/// end is the vehicle and its right end is FactorOverlayStyle::range ahead.
QRectF stripRect(const FactorOverlayStyle & style);

/// @brief Text of the distance of a factor, e.g. "18.2 m", or "75 - 90 m" for a section.
QString distanceText(const Factor & factor);

/// @brief Color in which a factor is drawn.
QColor factorColor(const Factor & factor);

}  // namespace autoware::planning_factor_overlay_rviz_plugin

#endif  // FACTOR_PAINTER_HPP_
