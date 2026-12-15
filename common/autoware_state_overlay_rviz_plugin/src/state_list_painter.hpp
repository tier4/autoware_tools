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

#include "state_text.hpp"

#include <QPainter>
#include <QSize>
#include <QString>

#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief One row of the list: the name of a state and its value.
struct StateRow
{
  QString label;
  StateText value;
};

struct StateListStyle
{
  /// Size of the text in pixels.
  int font_size{11};
  /// Opacity of the dark backdrop; 0 draws only the text.
  double background_alpha{0.5};
};

/// @brief Size in pixels that drawStateList() needs for `rows`, so that the overlay is no larger
/// than its text.
QSize measureStateList(const std::vector<StateRow> & rows, const StateListStyle & style);

/// @brief Draws the rows as a list with the labels in one column and the values in another one,
/// from the top left corner of the painter's device.
void drawStateList(
  QPainter & painter, const std::vector<StateRow> & rows, const StateListStyle & style);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // STATE_LIST_PAINTER_HPP_
