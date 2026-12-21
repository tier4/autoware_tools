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

#ifndef EVENT_LOG_PAINTER_HPP_
#define EVENT_LOG_PAINTER_HPP_

#include "event_log.hpp"

#include <QColor>
#include <QPainter>
#include <QSize>
#include <QString>

#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

struct EventLogStyle
{
  /// Width of the overlay in pixels.
  int width{360};
  /// Rows of the log. The overlay has room for them whether there are events or not, so that it
  /// keeps its size.
  int rows{6};
  /// Size of the text in pixels. The rows follow it.
  int font_size{11};
  /// Opacity of the dark backdrop; 0 draws only the log.
  double background_alpha{0.5};
  /// Current time in seconds since the epoch, in the time of the events.
  double now{0.0};
  /// Events that are older than this are drawn fainter [s], so that the recent ones stand out.
  /// 0 or less draws every event in full.
  double fade_after{10.0};
  /// Time of the events is shown in UTC instead of the local time, which the tests use.
  bool use_utc{false};
};

/// @brief Size in pixels that drawEventLog() needs. It does not depend on the events, so the
/// overlay keeps its size while they are added.
QSize measureEventLog(const EventLogStyle & style);

/// @brief Draws the events as a table with their number, time, type and detail, from the top left
/// corner of the painter's device.
/// @param events Events, the latest first, as EventLog::latest() returns them. Those that do not
/// fit into the rows are left out.
void drawEventLog(
  QPainter & painter, const std::vector<Event> & events, const EventLogStyle & style);

/// @brief Color of the badge with the number of an event, by its type: an override, an MRM and
/// the beginning of autonomous driving stand out, and the others are neutral.
QColor eventColor(EventType type);

/// @brief Time of day of a stamp with tenths of a second, e.g. `14:26:01.7`.
QString timeText(double stamp, bool use_utc = false);

}  // namespace autoware::event_log_overlay_rviz_plugin

#endif  // EVENT_LOG_PAINTER_HPP_
