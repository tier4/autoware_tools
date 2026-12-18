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

#ifndef STATE_LIST_PAINTER_HPP_
#define STATE_LIST_PAINTER_HPP_

#include "state_indicator.hpp"

#include <QPainter>
#include <QPointF>
#include <QRectF>
#include <QSize>
#include <QString>
#include <QStringList>

#include <cstddef>
#include <optional>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Symbol drawn in front of a row, in the color of its value.
enum class Icon {
  STEERING_WHEEL,
  CAR,
  LANES,
  FLAG,
  CROSSHAIR,
  GAUGE,
  WARNING,
};

/// @brief One row of the list: the name of a state, its options and which of them is lit.
struct StateRow
{
  Icon icon;
  QString label;
  QStringList options;
  Indicator indicator;
  /// Whether each option can be clicked, by index. Missing entries are not clickable.
  std::vector<bool> clickable{};
};

/// @brief An option of a row of the list.
struct OptionIndex
{
  std::size_t row;
  int option;

  bool operator==(const OptionIndex & other) const
  {
    return row == other.row && option == other.option;
  }
  bool operator!=(const OptionIndex & other) const { return !(*this == other); }
};

struct StateListStyle
{
  /// Size of the text in pixels. The icons and the options follow it.
  int font_size{11};
  /// Opacity of the dark backdrop; 0 draws only the rows.
  double background_alpha{0.5};
  bool show_icons{true};
  /// Without the labels the icons tell the rows apart, which makes the list narrower.
  bool show_labels{true};
  /// Option under the mouse pointer. It is highlighted if it is clickable.
  std::optional<OptionIndex> hovered{};
};

/// @brief Size in pixels that drawStateList() needs for `rows`, so that the overlay is no larger
/// than its content.
///
/// It depends on the labels and the options, not on which options are lit, so it stays the same
/// while the states change.
QSize measureStateList(const std::vector<StateRow> & rows, const StateListStyle & style);

/// @brief Draws the rows as a list with an icon, the label and the options, of which the active
/// one is lit, from the top left corner of the painter's device. The options of each row are
/// stretched to the width of the widest row.
void drawStateList(
  QPainter & painter, const std::vector<StateRow> & rows, const StateListStyle & style);

/// @brief Returns the option at `point`, in the coordinates in which drawStateList() draws, or
/// std::nullopt if there is none.
std::optional<OptionIndex> hitTestStateList(
  const std::vector<StateRow> & rows, const StateListStyle & style, const QPointF & point);

/// @brief Draws `icon` as a line drawing in `color` that fills `box`, which should be square.
void drawIcon(QPainter & painter, Icon icon, const QRectF & box, const QColor & color);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // STATE_LIST_PAINTER_HPP_
