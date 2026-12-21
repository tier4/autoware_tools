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
  STOP_SIGN,
  /// Arrow from the row above, for a row that belongs to it.
  ARROW,
};

/// @brief One row of the list: the name of a state, its options and which of them is lit.
///
/// The options show the state, and they are not clicked. What is done to the state is a button,
/// which looks unlike the options, so that showing and doing are told apart: either a single
/// button at the right end of the row, e.g. to clear the route, or a row of buttons of its own
/// below the row of the state, e.g. to change the operation mode.
struct StateRow
{
  Icon icon;
  QString label;
  QStringList options;
  Indicator indicator;
  /// The options of the row are buttons instead of states. Nothing is lit in such a row.
  bool is_button_row{false};
  /// Whether each button of a button row is enabled, by index. Missing entries are not enabled.
  /// A button that is not enabled is dimmed, and it is not highlighted.
  std::vector<bool> enabled{};
  /// Text of the action button of the row, e.g. "CLEAR". Empty for a row without a button.
  QString action{};
  /// Like `enabled`, for the action button.
  bool is_action_enabled{true};
  /// The action button is not drawn while it is not enabled, for an action that is rarely needed.
  /// Its room is kept, so that the list keeps its size.
  bool hides_disabled_action{false};
};

/// @brief Value of OptionIndex::option that stands for the action button of the row.
constexpr int action_option = -1;

/// @brief An option or a button of a row of the list, or its action button.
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
  /// Width of the list in pixels, or 0 to fit it to its content. It is the width of the box, as
  /// in CSS: the size of the text only follows from `font_size`. In a wider list the options are
  /// stretched, and the list is not narrower than its content.
  int width{0};
  /// Opacity of the dark backdrop; 0 draws only the rows.
  double background_alpha{0.5};
  bool show_icons{true};
  /// Without the labels the icons tell the rows apart, which makes the list narrower.
  bool show_labels{true};
  /// What is under the mouse pointer. It is highlighted if it is an enabled button.
  std::optional<OptionIndex> hovered{};
};

/// @brief Size in pixels that drawStateList() needs for `rows`, so that the overlay is no larger
/// than its content. It is wider than StateListStyle::width if the content needs that.
///
/// It depends on the labels, the options and the action buttons, not on which options are lit or
/// which buttons are enabled, so it stays the same while the states change.
QSize measureStateList(const std::vector<StateRow> & rows, const StateListStyle & style);

/// @brief Draws the rows as a list with an icon, the label and the options, of which the active
/// one is lit, from the top left corner of the painter's device. The options of each row are
/// stretched to the width of the widest row, so the buttons of a button row are below the options
/// of the same name of the row above. The action buttons form a column at the right end.
void drawStateList(
  QPainter & painter, const std::vector<StateRow> & rows, const StateListStyle & style);

/// @brief Returns the option or the action button at `point`, in the coordinates in which
/// drawStateList() draws, or std::nullopt if there is none. A button is returned whether it is
/// enabled or not.
std::optional<OptionIndex> hitTestStateList(
  const std::vector<StateRow> & rows, const StateListStyle & style, const QPointF & point);

/// @brief Draws `icon` as a line drawing in `color` that fills `box`, which should be square.
void drawIcon(QPainter & painter, Icon icon, const QRectF & box, const QColor & color);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // STATE_LIST_PAINTER_HPP_
