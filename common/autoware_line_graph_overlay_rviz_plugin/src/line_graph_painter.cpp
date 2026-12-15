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

/// @brief Range of the finite values inside the time window, with some headroom.
ValueRange computeAutoRange(const std::vector<GraphSeries> & series, const double time_window)
{
  double min = std::numeric_limits<double>::infinity();
  double max = -std::numeric_limits<double>::infinity();
  for (const auto & s : series) {
    for (const auto & point : s.points) {
      if (point.x() < -time_window || point.x() > 0.0 || !std::isfinite(point.y())) {
        continue;
      }
      min = std::min(min, point.y());
      max = std::max(max, point.y());
    }
  }

  if (min > max) {
    return {0.0, 1.0};
  }
  if (max - min <= 1e-9 * std::max(1.0, std::abs(max))) {
    const double margin = std::max(std::abs(max) * 0.1, 0.5);
    return {min - margin, max + margin};
  }
  const double margin = (max - min) * 0.08;
  return {min - margin, max + margin};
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

QString formatValue(const double value, const int decimals)
{
  if (!std::isfinite(value)) {
    return QStringLiteral("--");
  }
  const double magnitude = std::abs(value);
  if (magnitude >= 1e6 || (magnitude > 0.0 && magnitude < 1e-4)) {
    return QString::number(value, 'g', 3);
  }
  return QString::number(value, 'f', decimals);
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
}  // namespace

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
  const double padding = std::max(4.0, metrics.height() * 0.4);
  const double label_gap = 4.0;

  // Vertical layout: legend, plot, time labels.
  const double plot_top = rect.top() + padding + metrics.height() + label_gap;
  const double plot_bottom = rect.bottom() - padding - metrics.height();
  const double plot_height = plot_bottom - plot_top;
  if (plot_height < 10.0) {
    painter.restore();
    return;
  }

  ValueRange range = style.auto_y_range ? computeAutoRange(series, time_window)
                                        : ValueRange{style.y_min, style.y_max};
  if (!std::isfinite(range.min) || !std::isfinite(range.max) || range.max <= range.min) {
    range = {0.0, 1.0};
  }

  const int tick_count = std::clamp(static_cast<int>(plot_height / (metrics.height() * 1.8)), 2, 6);
  const Ticks ticks = computeTicks(range, tick_count);

  // Horizontal layout: value labels, plot.
  double value_label_width = 0.0;
  for (const double value : ticks.values) {
    value_label_width =
      std::max(value_label_width, metrics.horizontalAdvance(formatValue(value, ticks.decimals)));
  }
  const double plot_left = rect.left() + padding + value_label_width + label_gap;
  const double plot_right = rect.right() - padding;
  const double plot_width = plot_right - plot_left;
  if (plot_width < 20.0) {
    painter.restore();
    return;
  }
  const QRectF plot(plot_left, plot_top, plot_width, plot_height);

  const auto to_pixel_x = [&](const double time) {
    const double x = plot.right() + time / time_window * plot.width();
    return std::min(x, plot.right() + plot.width());
  };
  const auto to_pixel_y = [&](const double value) {
    const double y = plot.bottom() - (value - range.min) / (range.max - range.min) * plot.height();
    // Far outliers are clamped so that the rasterizer never sees extreme coordinates.
    return std::clamp(y, plot.center().y() - 20000.0, plot.center().y() + 20000.0);
  };

  // Grid and value labels.
  const QColor grid_color(255, 255, 255, 45);
  const QColor axis_color(255, 255, 255, 120);
  const QColor text_color(255, 255, 255, 215);
  for (const double value : ticks.values) {
    const double y = to_pixel_y(value);
    painter.setPen(QPen(grid_color, 1.0));
    painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    const QRectF label_rect(
      rect.left() + padding, y - metrics.height() / 2.0, value_label_width, metrics.height());
    drawShadowedText(
      painter, label_rect, Qt::AlignRight | Qt::AlignVCenter, formatValue(value, ticks.decimals),
      text_color);
  }
  painter.setPen(QPen(axis_color, 1.0));
  painter.drawLine(plot.bottomLeft(), plot.bottomRight());
  painter.drawLine(plot.topLeft(), plot.bottomLeft());

  // Time labels.
  const QRectF time_label_rect(plot.left(), plot.bottom(), plot.width(), metrics.height());
  const bool is_whole_seconds = std::abs(time_window - std::round(time_window)) < 1e-6;
  const QString window_text = QStringLiteral("-") +
                              QString::number(time_window, 'f', is_whole_seconds ? 0 : 1) +
                              QStringLiteral(" s");
  drawShadowedText(painter, time_label_rect, Qt::AlignLeft | Qt::AlignTop, window_text, text_color);
  drawShadowedText(
    painter, time_label_rect, Qt::AlignRight | Qt::AlignTop, QStringLiteral("now"), text_color);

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

    // Last finite point that is older than the time window, used to reach the left edge.
    std::optional<QPointF> before_window;
    for (const auto & point : s.points) {
      if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
        flush();
        before_window.reset();
        continue;
      }
      if (point.x() < -time_window) {
        before_window = point;
        continue;
      }
      if (before_window) {
        const double ratio = (-time_window - before_window->x()) / (point.x() - before_window->x());
        const double edge_value = before_window->y() + ratio * (point.y() - before_window->y());
        decimator.add(QPointF(to_pixel_x(-time_window), to_pixel_y(edge_value)));
        before_window.reset();
      }
      decimator.add(QPointF(to_pixel_x(point.x()), to_pixel_y(point.y())));
    }
    flush();
  }
  painter.restore();

  // Legend with the latest value of each series.
  const int legend_decimals = std::clamp(ticks.decimals + 1, 2, 6);
  const double legend_right = rect.right() - padding;
  double legend_x = plot.left();
  for (const auto & s : series) {
    const double latest =
      s.points.empty() ? std::numeric_limits<double>::quiet_NaN() : s.points.back().y();
    const QString text = s.label + QStringLiteral(" ") + formatValue(latest, legend_decimals);
    const double width = metrics.horizontalAdvance(text);
    if (legend_x + width > legend_right && legend_x > plot.left()) {
      break;
    }
    const QRectF legend_rect(
      legend_x, rect.top() + padding, std::min(width + 2.0, legend_right - legend_x),
      metrics.height());
    drawShadowedText(painter, legend_rect, Qt::AlignLeft | Qt::AlignVCenter, text, s.color);
    legend_x += width + metrics.height();
  }

  painter.restore();
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
