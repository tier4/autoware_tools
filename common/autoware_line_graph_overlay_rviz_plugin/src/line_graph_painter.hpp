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

#ifndef LINE_GRAPH_PAINTER_HPP_
#define LINE_GRAPH_PAINTER_HPP_

#include <QColor>
#include <QPainter>
#include <QPointF>
#include <QRectF>
#include <QString>

#include <optional>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief Value axis that a line is plotted against. The right axis has a scale of its own, for
/// values of another unit or magnitude. It is only drawn if something is plotted against it.
enum class Axis { LEFT, RIGHT };

/// @brief What the horizontal axis shows.
enum class XAxis {
  /// The past, for a scrolling graph: x is from minus the length of the axis at the left end to 0
  /// at the right end, which is "now".
  PAST,
  /// What lies ahead, for a profile such as the velocity along a trajectory: x is from 0 at the
  /// left end to the length of the axis at the right end.
  AHEAD,
};

struct GraphSeries
{
  QString label;
  QColor color;
  /// x: seconds relative to "now" (negative is the past), or with XAxis::AHEAD how far ahead,
  /// y: value. Points must be ordered by x. A non-finite y breaks the line at that point.
  std::vector<QPointF> points;
  Axis axis{Axis::LEFT};
};

/// @brief Horizontal line that marks a value, e.g. a limit that the plotted values should respect.
struct ReferenceLine
{
  double value{0.0};
  /// Text drawn next to the line. It may be empty.
  QString label;
  QColor color;
  /// Axis that `value` refers to.
  Axis axis{Axis::LEFT};
};

/// @brief Corner of the plot in which the legend is drawn.
enum class LegendPosition { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

struct GraphStyle
{
  /// Text shown above the plot. No row is taken for it if it is empty.
  QString title;
  XAxis x_axis{XAxis::PAST};
  /// Length of the horizontal axis, in seconds for a time axis.
  double time_window{10.0};
  /// Unit in the labels of the horizontal axis, e.g. `m` for an axis of distance.
  QString x_unit{QStringLiteral("s")};
  /// Label of the tick at x = 0.
  QString x_origin_label{QStringLiteral("now")};
  /// Opacity of the dark backdrop; 0 draws only the lines, axes and labels.
  double background_alpha{0.3};
  double line_width{2.0};
  /// Size of the title and of the axis labels in pixels.
  int font_size{12};
  /// The legend lists the label and the latest value of each series, or with XAxis::AHEAD its
  /// first value, which is the nearest one. It is drawn inside the plot, so it takes no room
  /// from it.
  bool show_legend{true};
  /// Size of the legend and of the labels of the reference lines in pixels.
  int legend_font_size{10};
  LegendPosition legend_position{LegendPosition::TOP_LEFT};
  /// Ends of the left value axis. An end that is not set follows the visible data and the
  /// reference lines, so one end can be fixed while the other one adapts.
  std::optional<double> y_min;
  std::optional<double> y_max;
  /// Ends of the right value axis, likewise.
  std::optional<double> right_y_min;
  std::optional<double> right_y_max;
  std::vector<ReferenceLine> reference_lines;
};

/// @brief Text of a value of the graph with the given number of decimals, e.g. for the legend.
/// A value that the decimals round to zero is `0`, and a very large value is in scientific
/// notation.
QString formatValue(double value, int decimals);

/// @brief Draws a line graph into `rect`: a scrolling one, or a profile with XAxis::AHEAD.
///
/// This only depends on QPainter, so the same graph can be drawn on an RViz overlay texture or in
/// the paintEvent of a QWidget.
void drawLineGraph(
  QPainter & painter, const QRectF & rect, const std::vector<GraphSeries> & series,
  const GraphStyle & style);

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // LINE_GRAPH_PAINTER_HPP_
