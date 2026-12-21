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

#include "line_graph_painter.hpp"

#include <QFont>
#include <QFontMetricsF>
#include <QPen>
#include <QPolygonF>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
// Number of points of a line that are stroked in one go.
constexpr int max_stroke_point_count = 33;

struct ValueRange
{
  double min;
  double max;
};

struct Ticks
{
  std::vector<double> values;
  int decimals{0};
};

/// @brief Range of the value axis.
///
/// An end that is not fixed follows the finite values between `x_min` and `x_max` and the
/// reference lines, with some headroom.
ValueRange computeRange(
  const std::vector<GraphSeries> & series, const std::vector<ReferenceLine> & reference_lines,
  const Axis axis, const double x_min, const double x_max, const std::optional<double> & fixed_min,
  const std::optional<double> & fixed_max)
{
  double min = std::numeric_limits<double>::infinity();
  double max = -std::numeric_limits<double>::infinity();
  for (const auto & s : series) {
    if (s.axis != axis) {
      continue;
    }
    for (const auto & point : s.points) {
      if (point.x() < x_min || point.x() > x_max || !std::isfinite(point.y())) {
        continue;
      }
      min = std::min(min, point.y());
      max = std::max(max, point.y());
    }
  }
  for (const auto & line : reference_lines) {
    if (line.axis == axis && std::isfinite(line.value)) {
      min = std::min(min, line.value);
      max = std::max(max, line.value);
    }
  }

  ValueRange range{0.0, 1.0};
  if (min <= max) {
    const bool is_flat = max - min <= 1e-9 * std::max(1.0, std::abs(max));
    const double margin = is_flat ? std::max(std::abs(max) * 0.1, 0.5) : (max - min) * 0.08;
    range = {min - margin, max + margin};
  }
  range.min = fixed_min.value_or(range.min);
  range.max = fixed_max.value_or(range.max);

  if (std::isfinite(range.min) && std::isfinite(range.max) && range.max > range.min) {
    return range;
  }
  // All the data lies beyond the fixed end, so the free end is placed next to the fixed one.
  if (fixed_min && !fixed_max && std::isfinite(*fixed_min)) {
    return {*fixed_min, *fixed_min + 1.0};
  }
  if (fixed_max && !fixed_min && std::isfinite(*fixed_max)) {
    return {*fixed_max - 1.0, *fixed_max};
  }
  return {0.0, 1.0};
}

/// @brief Rounds a step up to 1, 2 or 5 times a power of ten.
double niceStep(const double rough_step)
{
  const double magnitude = std::pow(10.0, std::floor(std::log10(rough_step)));
  const double fraction = rough_step / magnitude;
  if (fraction <= 1.0) {
    return magnitude;
  }
  if (fraction <= 2.0) {
    return 2.0 * magnitude;
  }
  if (fraction <= 5.0) {
    return 5.0 * magnitude;
  }
  return 10.0 * magnitude;
}

Ticks computeTicks(const ValueRange & range, const int target_count)
{
  Ticks ticks;
  const double step = niceStep((range.max - range.min) / std::max(target_count, 1));
  if (!std::isfinite(step) || step <= 0.0) {
    return ticks;
  }

  ticks.decimals = std::clamp(static_cast<int>(std::ceil(-std::log10(step) - 1e-9)), 0, 6);
  const double first_index = std::ceil(range.min / step - 1e-9);
  for (int i = 0; i < 20; ++i) {
    const double value = (first_index + i) * step;
    if (value > range.max + step * 1e-9) {
      break;
    }
    ticks.values.push_back(value);
  }
  return ticks;
}

/// @brief Label of a tick of the horizontal axis, e.g. `-15s` in the past and `+15s` ahead.
QString formatTimeLabel(
  const double time, const int decimals, const QString & unit = QStringLiteral("s"))
{
  return (time > 0.0 ? QStringLiteral("+") : QStringLiteral("-")) +
         QString::number(std::abs(time), 'f', decimals) + unit;
}

/// @brief Draws text with a dark offset copy behind it so that it stays readable on any scene.
void drawShadowedText(
  QPainter & painter, const QRectF & rect, const int flags, const QString & text,
  const QColor & color)
{
  painter.setPen(QColor(0, 0, 0, 180));
  painter.drawText(rect.translated(1.0, 1.0), flags, text);
  painter.setPen(color);
  painter.drawText(rect, flags, text);
}

/// @brief Thins out a line before it is drawn, without changing how it looks.
///
/// Far more samples than pixel columns fall into the time window of a high rate topic, and the cost
/// of stroking a line grows with its number of points. Of the points that fall into one pixel
/// column only the first, the lowest, the highest and the last are kept, so peaks stay visible.
class ColumnDecimator
{
public:
  explicit ColumnDecimator(QPolygonF & output) : output_(output) {}

  /// @param point Point in pixel coordinates. Points must be added in order of x.
  void add(const QPointF & point)
  {
    const double column = std::floor(point.x());
    if (count_ > 0 && column == column_) {
      if (point.y() < lowest_.y()) {
        lowest_ = point;
      }
      if (point.y() > highest_.y()) {
        highest_ = point;
      }
      last_ = point;
      ++count_;
      return;
    }
    flush();
    column_ = column;
    first_ = lowest_ = highest_ = last_ = point;
    count_ = 1;
  }

  /// @brief Writes the points of the current column to the output.
  void flush()
  {
    if (count_ == 0) {
      return;
    }
    output_ << first_;
    if (count_ > 2) {
      const bool is_lowest_earlier = lowest_.x() <= highest_.x();
      append(is_lowest_earlier ? lowest_ : highest_);
      append(is_lowest_earlier ? highest_ : lowest_);
    }
    if (count_ > 1) {
      append(last_);
    }
    count_ = 0;
  }

private:
  void append(const QPointF & point)
  {
    if (output_.back() != point) {
      output_ << point;
    }
  }

  QPolygonF & output_;
  double column_{0.0};
  QPointF first_;
  QPointF lowest_;
  QPointF highest_;
  QPointF last_;
  std::size_t count_{0};
};

/// @brief Scale of a value axis and how it is labeled.
struct ValueAxis
{
  ValueRange range{0.0, 1.0};
  Ticks ticks;
  QColor label_color;
  /// Width of the widest tick label.
  double label_width{0.0};
};
}  // namespace

QString formatValue(const double value, const int decimals)
{
  if (!std::isfinite(value)) {
    return QStringLiteral("--");
  }
  const double magnitude = std::abs(value);
  // A value that the decimals round to zero is shown as zero, without a sign, e.g. the noise of a
  // signal that stands still, instead of 1.2e-17 or -0.00.
  if (magnitude < 0.5 * std::pow(10.0, -decimals)) {
    return QString::number(0.0, 'f', decimals);
  }
  if (magnitude >= 1e6) {
    return QString::number(value, 'g', 3);
  }
  return QString::number(value, 'f', decimals);
}

void drawLineGraph(
  QPainter & painter, const QRectF & rect, const std::vector<GraphSeries> & series,
  const GraphStyle & style)
{
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);

  const double background_alpha = std::clamp(style.background_alpha, 0.0, 1.0);
  if (background_alpha > 0.0) {
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, static_cast<int>(std::lround(background_alpha * 255.0))));
    painter.drawRoundedRect(rect, 6.0, 6.0);
  }

  QFont font = painter.font();
  font.setPixelSize(std::max(style.font_size, 1));
  painter.setFont(font);
  const QFontMetricsF metrics(font);

  const double time_window = std::max(style.time_window, 1e-3);
  const bool is_ahead = style.x_axis == XAxis::AHEAD;
  const double x_min = is_ahead ? 0.0 : -time_window;
  const double x_max = is_ahead ? time_window : 0.0;
  const double padding = std::max(4.0, metrics.height() * 0.4);
  const double label_gap = 4.0;

  // The title is bold to set it apart from the labels.
  QFont title_font = font;
  title_font.setBold(true);
  const QFontMetricsF title_metrics(title_font);
  QFont legend_font = font;
  legend_font.setPixelSize(std::max(style.legend_font_size, 1));
  const QFontMetricsF legend_metrics(legend_font);
  const bool has_title = !style.title.isEmpty();

  // Vertical layout: title, plot, time labels. The legend is drawn inside the plot. Without a
  // title the plot reaches the top, apart from the room that the label of a tick at the very top
  // of the plot needs.
  const double title_top = rect.top() + padding;
  const double plot_top = has_title ? title_top + title_metrics.height() + label_gap
                                    : rect.top() + std::max(padding, metrics.height() / 2.0 + 1.0);
  const double plot_bottom = rect.bottom() - padding - metrics.height();
  const double plot_height = plot_bottom - plot_top;
  if (plot_height < 10.0) {
    painter.restore();
    return;
  }

  // Grid and text colors.
  const QColor grid_color(255, 255, 255, 45);
  const QColor axis_color(255, 255, 255, 120);
  const QColor text_color(255, 255, 255, 215);

  // The right axis is only drawn if something is plotted against it.
  const auto uses_right_axis = [](const auto & item) { return item.axis == Axis::RIGHT; };
  const bool has_right_axis =
    std::any_of(series.begin(), series.end(), uses_right_axis) ||
    std::any_of(style.reference_lines.begin(), style.reference_lines.end(), uses_right_axis);

  const int tick_count = std::clamp(static_cast<int>(plot_height / (metrics.height() * 1.8)), 2, 6);
  const auto make_axis = [&](
                           const Axis axis, const std::optional<double> & fixed_min,
                           const std::optional<double> & fixed_max) {
    ValueAxis value_axis;
    value_axis.range =
      computeRange(series, style.reference_lines, axis, x_min, x_max, fixed_min, fixed_max);
    value_axis.ticks = computeTicks(value_axis.range, tick_count);
    for (const double value : value_axis.ticks.values) {
      value_axis.label_width = std::max(
        value_axis.label_width,
        metrics.horizontalAdvance(formatValue(value, value_axis.ticks.decimals)));
    }
    // With two axes, the labels of an axis that has a single line are drawn in the color of that
    // line to show which axis the line belongs to.
    value_axis.label_color = text_color;
    const auto is_on_axis = [axis](const GraphSeries & s) { return s.axis == axis; };
    if (has_right_axis && std::count_if(series.begin(), series.end(), is_on_axis) == 1) {
      value_axis.label_color = std::find_if(series.begin(), series.end(), is_on_axis)->color;
    }
    return value_axis;
  };
  const ValueAxis left_axis = make_axis(Axis::LEFT, style.y_min, style.y_max);
  const ValueAxis right_axis = make_axis(Axis::RIGHT, style.right_y_min, style.right_y_max);
  const auto axis_of = [&](const Axis axis) -> const ValueAxis & {
    return axis == Axis::RIGHT ? right_axis : left_axis;
  };

  // Horizontal layout: labels of the left axis, plot, labels of the right axis.
  const double plot_left = rect.left() + padding + left_axis.label_width + label_gap;
  const double plot_right =
    rect.right() - padding - (has_right_axis ? right_axis.label_width + label_gap : 0.0);
  const double plot_width = plot_right - plot_left;
  if (plot_width < 20.0) {
    painter.restore();
    return;
  }
  const QRectF plot(plot_left, plot_top, plot_width, plot_height);

  const auto to_pixel_x = [&](const double time) {
    const double x = (is_ahead ? plot.left() : plot.right()) + time / time_window * plot.width();
    return std::min(x, plot.right() + plot.width());
  };
  const auto to_pixel_y = [&](const double value, const Axis axis) {
    const ValueRange & range = axis_of(axis).range;
    const double y = plot.bottom() - (value - range.min) / (range.max - range.min) * plot.height();
    // Far outliers are clamped so that the rasterizer never sees extreme coordinates.
    return std::clamp(y, plot.center().y() - 20000.0, plot.center().y() + 20000.0);
  };

  // Value grid and labels. The grid belongs to the left axis, and the right axis has tick marks.
  for (const double value : left_axis.ticks.values) {
    const double y = to_pixel_y(value, Axis::LEFT);
    painter.setPen(QPen(grid_color, 1.0));
    painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    const QRectF label_rect(
      rect.left() + padding, y - metrics.height() / 2.0, left_axis.label_width, metrics.height());
    drawShadowedText(
      painter, label_rect, Qt::AlignRight | Qt::AlignVCenter,
      formatValue(value, left_axis.ticks.decimals), left_axis.label_color);
  }
  if (has_right_axis) {
    for (const double value : right_axis.ticks.values) {
      const double y = to_pixel_y(value, Axis::RIGHT);
      painter.setPen(QPen(axis_color, 1.0));
      painter.drawLine(QPointF(plot.right() - 3.0, y), QPointF(plot.right(), y));
      const QRectF label_rect(
        plot.right() + label_gap, y - metrics.height() / 2.0, right_axis.label_width + 1.0,
        metrics.height());
      drawShadowedText(
        painter, label_rect, Qt::AlignLeft | Qt::AlignVCenter,
        formatValue(value, right_axis.ticks.decimals), right_axis.label_color);
    }
  }

  // Time grid and labels. The labels are placed from "now" to the left, or to the right if the
  // axis is of what lies ahead, and a label that would touch its neighbor is left out.
  const double widest_time_label_width =
    metrics.horizontalAdvance(formatTimeLabel(-time_window, 0, style.x_unit));
  const int time_tick_count =
    std::clamp(static_cast<int>(plot.width() / (widest_time_label_width * 2.5)), 1, 10);
  const double time_step = niceStep(time_window / time_tick_count);
  const int time_decimals =
    std::clamp(static_cast<int>(std::ceil(-std::log10(time_step) - 1e-9)), 0, 3);
  const double time_label_gap = metrics.horizontalAdvance(QLatin1Char('0'));
  double free_right = rect.right();
  double free_left = rect.left();
  for (int i = 0; i <= 2 * time_tick_count; ++i) {
    const double time = (is_ahead ? i : -i) * time_step;
    if (std::abs(time) > time_window * (1.0 + 1e-9)) {
      break;
    }
    const double x = to_pixel_x(time);
    if (i > 0) {
      painter.setPen(QPen(grid_color, 1.0));
      painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
    }

    const QString text =
      i == 0 ? style.x_origin_label : formatTimeLabel(time, time_decimals, style.x_unit);
    const double width = metrics.horizontalAdvance(text);
    double left = x - width / 2.0;
    if (is_ahead) {
      // The label of the origin begins at the left edge of the plot, the label of a tick at the
      // end of the axis ends at the right edge, and the other labels are centered on their tick.
      if (i == 0) {
        left = plot.left();
      } else if (x > plot.right() - 0.5) {
        left = plot.right() - width;
      }
      if (left < free_left || left + width > rect.right() - 1.0) {
        continue;
      }
      free_left = left + width + time_label_gap;
    } else {
      // "now" ends at the right edge of the plot and the other labels are centered on their tick.
      if (i == 0) {
        left = plot.right() - width;
      }
      if (left < rect.left() + 1.0 || left + width > free_right) {
        continue;
      }
      free_right = left - time_label_gap;
    }
    const QRectF label_rect(left, plot.bottom(), width + 1.0, metrics.height());
    drawShadowedText(painter, label_rect, Qt::AlignLeft | Qt::AlignTop, text, text_color);
  }
  painter.setPen(QPen(axis_color, 1.0));
  painter.drawLine(plot.bottomLeft(), plot.bottomRight());
  painter.drawLine(plot.topLeft(), plot.bottomLeft());
  if (has_right_axis) {
    painter.drawLine(plot.topRight(), plot.bottomRight());
  }

  // Reference lines. They are drawn below the lines of the series, and a line outside of a fixed
  // value axis is left out.
  const auto is_visible = [&](const ReferenceLine & line) {
    const ValueRange & range = axis_of(line.axis).range;
    return std::isfinite(line.value) && line.value >= range.min && line.value <= range.max;
  };
  for (const auto & line : style.reference_lines) {
    if (is_visible(line)) {
      // The line is centered on a row of pixels, otherwise it would be blurred over two rows.
      const double y = std::floor(to_pixel_y(line.value, line.axis)) + 0.5;
      painter.setPen(QPen(line.color, 1.0));
      painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    }
  }

  // Lines.
  painter.save();
  painter.setClipRect(plot);
  for (const auto & s : series) {
    // Bevel joins are several times cheaper to stroke than round ones and look the same at the
    // line widths used here.
    const QPen pen(s.color, style.line_width, Qt::SolidLine, Qt::RoundCap, Qt::BevelJoin);
    QPolygonF segment;
    ColumnDecimator decimator(segment);
    const auto flush = [&]() {
      decimator.flush();
      if (segment.size() == 1) {
        const double radius = std::max(style.line_width, 1.5);
        painter.setPen(Qt::NoPen);
        painter.setBrush(s.color);
        painter.drawEllipse(segment.front(), radius, radius);
      } else if (segment.size() > 1) {
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        // Stroking one long line costs much more than stroking its pieces. The pieces share their
        // end points, and the round caps of the opaque pen hide the seams.
        for (int i = 0; i + 1 < segment.size(); i += max_stroke_point_count - 1) {
          painter.drawPolyline(
            segment.constData() + i, std::min(max_stroke_point_count, segment.size() - i));
        }
      }
      segment.clear();
    };

    // Last finite point that is before the left end of the axis, used to reach the left edge.
    std::optional<QPointF> before_window;
    for (const auto & point : s.points) {
      if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
        flush();
        before_window.reset();
        continue;
      }
      if (point.x() < x_min) {
        before_window = point;
        continue;
      }
      if (before_window) {
        const double ratio = (x_min - before_window->x()) / (point.x() - before_window->x());
        const double edge_value = before_window->y() + ratio * (point.y() - before_window->y());
        decimator.add(QPointF(to_pixel_x(x_min), to_pixel_y(edge_value, s.axis)));
        before_window.reset();
      }
      decimator.add(QPointF(to_pixel_x(point.x()), to_pixel_y(point.y(), s.axis)));
    }
    flush();
  }
  painter.restore();

  const double inset = 4.0;
  const bool is_legend_right = style.legend_position == LegendPosition::TOP_RIGHT ||
                               style.legend_position == LegendPosition::BOTTOM_RIGHT;
  const bool is_legend_bottom = style.legend_position == LegendPosition::BOTTOM_LEFT ||
                                style.legend_position == LegendPosition::BOTTOM_RIGHT;

  // Labels of the reference lines, at the end of their line that is away from the legend. The
  // label is above the line unless the line is too close to the top of the plot.
  painter.setFont(legend_font);
  for (const auto & line : style.reference_lines) {
    if (!is_visible(line) || line.label.isEmpty()) {
      continue;
    }
    const double y = to_pixel_y(line.value, line.axis);
    const double height = legend_metrics.height();
    const double top = y - height - 1.0 >= plot.top() ? y - height - 1.0 : y + 1.0;
    const QRectF label_rect(plot.left() + inset, top, plot.width() - 2.0 * inset, height);
    drawShadowedText(
      painter, label_rect, (is_legend_right ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter,
      legend_metrics.elidedText(line.label, Qt::ElideRight, label_rect.width()), line.color);
  }

  // Legend inside the plot: one row per series with a piece of its line, its label and its latest
  // value, which is the first one if the axis is of what lies ahead. A line that is plotted
  // against the right axis is marked. Only the rows that fit into the plot are drawn.
  const double row_height = legend_metrics.height();
  const double swatch_width = row_height * 1.2;
  const double swatch_gap = row_height * 0.4;
  const double max_text_width = plot.width() - 2.0 * inset - swatch_width - swatch_gap;
  const int row_count = std::min(
    static_cast<int>(series.size()),
    static_cast<int>(std::floor((plot.height() - 2.0 * inset) / row_height)));
  if (style.show_legend && row_count > 0 && max_text_width > 0.0) {
    std::vector<QString> texts;
    double text_width = 0.0;
    for (int i = 0; i < row_count; ++i) {
      const auto & points = series[i].points;
      const double latest = points.empty() ? std::numeric_limits<double>::quiet_NaN()
                                           : (is_ahead ? points.front() : points.back()).y();
      const int decimals = std::clamp(axis_of(series[i].axis).ticks.decimals + 1, 2, 6);
      // The value is kept in full, and the label is shortened if the row is too long.
      const QString value_text =
        (series[i].axis == Axis::RIGHT ? QStringLiteral(" (R) ") : QStringLiteral(" ")) +
        formatValue(latest, decimals);
      const double label_width = max_text_width - legend_metrics.horizontalAdvance(value_text);
      texts.push_back(
        legend_metrics.elidedText(series[i].label, Qt::ElideRight, std::max(label_width, 0.0)) +
        value_text);
      text_width = std::max(text_width, legend_metrics.horizontalAdvance(texts.back()));
    }

    const double legend_width = swatch_width + swatch_gap + text_width;
    const double legend_left =
      is_legend_right ? plot.right() - inset - legend_width : plot.left() + inset;
    const double legend_top =
      is_legend_bottom ? plot.bottom() - inset - row_count * row_height : plot.top() + inset;

    // A dark backdrop keeps the legend readable where it covers the lines.
    const double backdrop_margin = 2.0;
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 130));
    painter.drawRoundedRect(
      QRectF(legend_left, legend_top, legend_width, row_count * row_height)
        .adjusted(-backdrop_margin, -backdrop_margin, backdrop_margin, backdrop_margin),
      3.0, 3.0);

    const double swatch_line_width = std::clamp(style.line_width, 1.0, row_height * 0.3);
    for (int i = 0; i < row_count; ++i) {
      const double row_top = legend_top + i * row_height;
      const double row_center = row_top + row_height / 2.0;
      painter.setPen(
        QPen(series[i].color, swatch_line_width, Qt::SolidLine, Qt::RoundCap, Qt::BevelJoin));
      painter.drawLine(
        QPointF(legend_left, row_center), QPointF(legend_left + swatch_width, row_center));
      const QRectF text_rect(
        legend_left + swatch_width + swatch_gap, row_top, text_width + 2.0, row_height);
      drawShadowedText(painter, text_rect, Qt::AlignLeft | Qt::AlignVCenter, texts[i], text_color);
    }
  }

  if (has_title) {
    const QRectF title_rect(plot.left(), title_top, plot.width(), title_metrics.height());
    painter.setFont(title_font);
    drawShadowedText(
      painter, title_rect, Qt::AlignLeft | Qt::AlignVCenter,
      title_metrics.elidedText(style.title, Qt::ElideRight, title_rect.width()), text_color);
  }

  painter.restore();
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
