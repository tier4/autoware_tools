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

#include "factor_painter.hpp"

#include <QFont>
#include <QFontMetricsF>
#include <QPen>
#include <QPointF>
#include <QPolygonF>

#include <algorithm>
#include <cmath>
#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

namespace
{
/// @brief Fonts and the layout that follows from them and from the style, not from the factors.
struct Layout
{
  QFont label_font;
  QFont small_font;
  QFont bold_font;
  double padding{0.0};
  double gap{0.0};
  double text_height{0.0};
  double small_text_height{0.0};
  double icon_size{0.0};
  double row_height{0.0};
  /// Lane of the strip, in which the factors are drawn at their distances.
  QRectF strip;
  /// Height of the road at the bottom of the lane. The markers of the factors are above it.
  double road_height{6.0};
  double list_top{0.0};
  int width{0};
  int rows{0};

  explicit Layout(const FactorOverlayStyle & style)
  : width(std::max(style.width, 1)), rows(std::max(style.rows, 0))
  {
    label_font.setPixelSize(std::max(style.font_size, 1));
    bold_font = label_font;
    bold_font.setBold(true);
    small_font.setPixelSize(std::max(static_cast<int>(std::lround(style.font_size * 0.85)), 1));
    text_height = QFontMetricsF(label_font).height();
    small_text_height = QFontMetricsF(small_font).height();

    padding = std::max(4.0, text_height * 0.45);
    gap = text_height * 0.45;
    icon_size = std::round(text_height * 0.85);
    row_height = std::round(text_height * 1.25);
    // The vehicle is drawn left of the strip, and the label of the last tick ends right of it.
    const double vehicle_width = std::round(text_height * 0.8);
    const double left = padding + vehicle_width + 2.0;
    const double right = width - padding - std::round(text_height * 0.6);
    strip = QRectF(left, padding, std::max(right - left, 1.0), std::round(text_height * 1.7));
    list_top = strip.bottom() + 4.0 + small_text_height + gap * 0.6;
  }

  double roadCenter() const { return strip.bottom() - road_height / 2.0; }

  QSize size() const
  {
    const double height = rows > 0 ? list_top + rows * row_height + padding
                                   : strip.bottom() + 4.0 + small_text_height + padding;
    return {width, static_cast<int>(std::ceil(height))};
  }
};

/// @brief Position of a distance on the strip. Distances outside of the range are at its ends.
double stripX(const double distance, const double range, const QRectF & strip)
{
  const double ratio = range > 0.0 ? std::clamp(distance / range, 0.0, 1.0) : 0.0;
  return strip.left() + ratio * strip.width();
}

void drawArrow(
  QPainter & painter, const QRectF & box, const Factor::Direction direction, const QColor & color)
{
  painter.save();
  painter.setPen(QPen(color, std::max(1.5, box.width() * 0.16), Qt::SolidLine, Qt::RoundCap));
  painter.setBrush(Qt::NoBrush);
  const QPointF center = box.center();
  const double half = box.width() * 0.4;
  const double head = box.width() * 0.3;
  switch (direction) {
    case Factor::Direction::LEFT:
    case Factor::Direction::RIGHT: {
      // The arrow points away from the center line of the vehicle.
      const double sign = direction == Factor::Direction::LEFT ? -1.0 : 1.0;
      const QPointF tip(center.x() + sign * half, center.y());
      painter.drawLine(QPointF(center.x() - sign * half, center.y()), tip);
      painter.drawLine(tip, QPointF(tip.x() - sign * head, tip.y() - head));
      painter.drawLine(tip, QPointF(tip.x() - sign * head, tip.y() + head));
      break;
    }
    case Factor::Direction::NONE:
    default:
      painter.setBrush(color);
      painter.drawEllipse(center, box.width() * 0.15, box.width() * 0.15);
      break;
  }
  painter.restore();
}

/// @brief Draws the symbol of a factor into `box`: a square for a stop, a triangle that points
/// down for a slow down, and an arrow for a steering factor.
void drawSymbol(QPainter & painter, const QRectF & box, const Factor & factor, const QColor & color)
{
  if (factor.kind == Factor::Kind::STEERING) {
    drawArrow(painter, box, factor.direction, color);
    return;
  }
  painter.save();
  painter.setPen(Qt::NoPen);
  painter.setBrush(color);
  const QRectF shape = box.adjusted(
    box.width() * 0.12, box.height() * 0.12, -box.width() * 0.12, -box.height() * 0.12);
  if (factor.is_active) {
    painter.drawRoundedRect(shape, 2.0, 2.0);
  } else {
    QPolygonF triangle;
    triangle << shape.topLeft() << shape.topRight() << QPointF(shape.center().x(), shape.bottom());
    painter.drawPolygon(triangle);
  }
  painter.restore();
}

QString tickText(const double distance)
{
  return QString::number(distance, 'g', 3);
}

void drawStrip(
  QPainter & painter, const std::vector<Factor> & factors, const FactorOverlayStyle & style,
  const Layout & layout)
{
  const QRectF & strip = layout.strip;
  const double center = layout.roadCenter();
  const double road_top = center - layout.road_height / 2.0;

  // The road, with the vehicle at its left end.
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(255, 255, 255, 45));
  painter.drawRoundedRect(QRectF(strip.left(), road_top, strip.width(), layout.road_height), 3, 3);
  const double vehicle_width = strip.left() - 2.0 - layout.padding;
  QPolygonF vehicle;
  vehicle << QPointF(strip.left() - 2.0 - vehicle_width, center - vehicle_width / 2.0)
          << QPointF(strip.left() - 2.0, center)
          << QPointF(strip.left() - 2.0 - vehicle_width, center + vehicle_width / 2.0);
  painter.setBrush(QColor(255, 255, 255, 220));
  painter.drawPolygon(vehicle);

  // Ticks and their distances.
  painter.setFont(layout.small_font);
  constexpr int tick_count = 4;
  for (int i = 0; i <= tick_count; ++i) {
    const double distance = style.range * i / tick_count;
    const double x = stripX(distance, style.range, strip);
    painter.setPen(QPen(QColor(255, 255, 255, 90), 1.0));
    painter.drawLine(QPointF(x, strip.bottom() + 1.0), QPointF(x, strip.bottom() + 4.0));
    painter.setPen(QColor(255, 255, 255, 140));
    const QString text = i == tick_count ? tickText(distance) + " m" : tickText(distance);
    const double text_top = strip.bottom() + 4.0;
    if (i == tick_count) {
      // The last label ends at the right end of the overlay, where it has no room around it.
      painter.drawText(
        QRectF(0.0, text_top, layout.width - layout.padding, layout.small_text_height),
        Qt::AlignRight | Qt::AlignVCenter, text);
    } else {
      painter.drawText(
        QRectF(x - 40.0, text_top, 80.0, layout.small_text_height),
        Qt::AlignHCenter | Qt::AlignVCenter, text);
    }
  }

  // The farthest factor is drawn first, so that the nearest one is on top.
  const double head = layout.icon_size;
  for (auto it = factors.rbegin(); it != factors.rend(); ++it) {
    const Factor & factor = *it;
    if (!std::isfinite(factor.distance)) {
      continue;
    }
    QColor color = factorColor(factor);
    // A factor beyond the range is drawn at the end of the strip, fainter.
    const bool is_beyond = factor.distance > style.range;
    color.setAlpha(is_beyond ? 110 : 255);
    const double x = stripX(factor.distance, style.range, strip);

    if (factor.kind == Factor::Kind::STEERING) {
      // The section on the road, with the direction above where it begins.
      const double end = std::isfinite(factor.end_distance) ? factor.end_distance : factor.distance;
      const double x_end = std::max(stripX(end, style.range, strip), x);
      QColor fill = color;
      fill.setAlpha(std::min(color.alpha(), factor.is_active ? 255 : 150));
      painter.setPen(Qt::NoPen);
      painter.setBrush(fill);
      const double left = std::min(x, strip.right() - 4.0);
      painter.drawRoundedRect(
        QRectF(left, road_top - 1.0, std::max(x_end - left, 4.0), layout.road_height + 2.0), 3, 3);
      const double box_left = std::clamp(x - head / 2.0, strip.left(), strip.right() - head);
      drawSymbol(painter, QRectF(box_left, strip.top(), head, head), factor, color);
    } else {
      // A pin on the road with the symbol at its head.
      painter.setPen(QPen(color, 2.0));
      painter.drawLine(QPointF(x, strip.top() + head - 1.0), QPointF(x, road_top + 1.0));
      painter.setPen(QPen(color, 2.0));
      painter.drawLine(QPointF(x, road_top - 1.0), QPointF(x, road_top + layout.road_height + 1.0));
      drawSymbol(painter, QRectF(x - head / 2.0, strip.top(), head, head), factor, color);
    }
  }
}

void drawList(
  QPainter & painter, const std::vector<Factor> & factors, const FactorOverlayStyle & style,
  const Layout & layout)
{
  const QColor dim(255, 255, 255, 120);
  const auto row_rect = [&layout](const int row) {
    return QRectF(
      layout.padding, layout.list_top + row * layout.row_height,
      layout.width - 2.0 * layout.padding, layout.row_height);
  };

  if (factors.empty()) {
    painter.setFont(layout.label_font);
    painter.setPen(dim);
    painter.drawText(
      row_rect(0), Qt::AlignLeft | Qt::AlignVCenter,
      style.has_data ? QStringLiteral("no factors") : QStringLiteral("no data"));
    return;
  }

  const int count = static_cast<int>(factors.size());
  // If the factors do not fit, the last row says how many are left out.
  const int shown = count > layout.rows ? layout.rows - 1 : count;
  for (int row = 0; row < shown; ++row) {
    const Factor & factor = factors[row];
    const QRectF rect = row_rect(row);
    const QColor color = factorColor(factor);
    const QRectF icon(
      rect.left(), rect.top() + (rect.height() - layout.icon_size) / 2.0, layout.icon_size,
      layout.icon_size);
    drawSymbol(painter, icon, factor, color);

    // From the right: the distance and the action. The module is in the room that is left, and
    // its detail in what the module leaves.
    painter.setFont(layout.bold_font);
    const QString distance = distanceText(factor);
    const double distance_width = QFontMetricsF(layout.bold_font).horizontalAdvance(distance);
    painter.setPen(color);
    painter.drawText(rect, Qt::AlignRight | Qt::AlignVCenter, distance);

    painter.setFont(layout.small_font);
    const QString status = QString::fromStdString(factor.action);
    const double status_width = QFontMetricsF(layout.small_font).horizontalAdvance(status);
    const double status_right = rect.right() - distance_width - layout.gap;
    painter.setPen(dim);
    painter.drawText(
      QRectF(rect.left(), rect.top(), status_right - rect.left(), rect.height()),
      Qt::AlignRight | Qt::AlignVCenter, status);

    painter.setFont(layout.label_font);
    const double text_left = icon.right() + layout.gap;
    const double text_width = status_right - status_width - layout.gap - text_left;
    if (text_width > 0.0) {
      QString module =
        factor.module.empty() ? QStringLiteral("unknown") : QString::fromStdString(factor.module);
      if (factor.count > 1) {
        module += QStringLiteral(" ×%1").arg(factor.count);
      }
      const QFontMetricsF label_metrics(layout.label_font);
      painter.setPen(QColor(255, 255, 255, 230));
      painter.drawText(
        QRectF(text_left, rect.top(), text_width, rect.height()), Qt::AlignLeft | Qt::AlignVCenter,
        label_metrics.elidedText(module, Qt::ElideRight, text_width));

      const double detail_left = text_left + label_metrics.horizontalAdvance(module) + layout.gap;
      const double detail_width = text_left + text_width - detail_left;
      const QFontMetricsF small_metrics(layout.small_font);
      // A detail of which only the ellipsis fits says nothing.
      if (!factor.detail.empty() && detail_width > small_metrics.horizontalAdvance("abc…")) {
        painter.setFont(layout.small_font);
        painter.setPen(dim);
        painter.drawText(
          QRectF(detail_left, rect.top(), detail_width, rect.height()),
          Qt::AlignLeft | Qt::AlignVCenter,
          small_metrics.elidedText(
            QString::fromStdString(factor.detail), Qt::ElideRight, detail_width));
      }
    }
  }
  if (shown < count && layout.rows > 0) {
    painter.setFont(layout.label_font);
    painter.setPen(dim);
    painter.drawText(
      row_rect(layout.rows - 1), Qt::AlignLeft | Qt::AlignVCenter,
      QStringLiteral("+%1 more").arg(count - shown));
  }
}
}  // namespace

QColor factorColor(const Factor & factor)
{
  if (factor.kind == Factor::Kind::STEERING) {
    return factor_colors::steering;
  }
  return factor.is_active ? factor_colors::stop : factor_colors::slow_down;
}

QString distanceText(const Factor & factor)
{
  if (!std::isfinite(factor.distance)) {
    return QStringLiteral("-");
  }
  if (factor.kind == Factor::Kind::STEERING && std::isfinite(factor.end_distance)) {
    // Within the section its beginning is behind the vehicle, which is shown as 0.
    return QStringLiteral("%1 \u2013 %2 m")
      .arg(std::max(factor.distance, 0.0), 0, 'f', 0)
      .arg(std::max(factor.end_distance, 0.0), 0, 'f', 0);
  }
  return QStringLiteral("%1 m").arg(factor.distance, 0, 'f', 1);
}

QSize measureFactorOverlay(const FactorOverlayStyle & style)
{
  return Layout(style).size();
}

QRectF stripRect(const FactorOverlayStyle & style)
{
  return Layout(style).strip;
}

void drawFactorOverlay(
  QPainter & painter, const std::vector<Factor> & factors, const FactorOverlayStyle & style)
{
  const Layout layout(style);
  const QSize size = layout.size();

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  const double background_alpha = std::clamp(style.background_alpha, 0.0, 1.0);
  if (background_alpha > 0.0) {
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, static_cast<int>(std::lround(background_alpha * 255.0))));
    painter.drawRoundedRect(QRectF(0.0, 0.0, size.width(), size.height()), 6.0, 6.0);
  }
  drawStrip(painter, factors, style, layout);
  if (layout.rows > 0) {
    drawList(painter, factors, style, layout);
  }
  painter.restore();
}

}  // namespace autoware::planning_factor_overlay_rviz_plugin
