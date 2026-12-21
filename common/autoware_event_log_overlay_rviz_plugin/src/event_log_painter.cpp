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

#include "event_log_painter.hpp"

#include <QDateTime>
#include <QFont>
#include <QFontMetricsF>
#include <QPen>
#include <QPointF>
#include <QRectF>

#include <algorithm>
#include <cmath>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

namespace
{
/// @brief Fonts and the layout that follows from them and from the style, not from the events.
struct Layout
{
  QFont label_font;
  QFont bold_font;
  QFont small_font;
  QFont badge_font;
  double padding{0.0};
  double gap{0.0};
  double header_height{0.0};
  double row_height{0.0};
  double badge_size{0.0};
  double time_left{0.0};
  double type_left{0.0};
  double detail_left{0.0};
  int width{0};
  int rows{0};

  explicit Layout(const EventLogStyle & style)
  : width(std::max(style.width, 1)), rows(std::max(style.rows, 1))
  {
    label_font.setPixelSize(std::max(style.font_size, 1));
    bold_font = label_font;
    bold_font.setBold(true);
    small_font.setPixelSize(std::max(static_cast<int>(std::lround(style.font_size * 0.85)), 1));
    badge_font = small_font;
    badge_font.setBold(true);
    const QFontMetricsF label_metrics(label_font);
    const QFontMetricsF bold_metrics(bold_font);
    const double text_height = label_metrics.height();

    padding = std::max(4.0, text_height * 0.45);
    gap = text_height * 0.6;
    header_height = std::round(QFontMetricsF(small_font).height() * 1.2);
    row_height = std::round(text_height * 1.3);
    badge_size = std::round(text_height * 1.1);
    // A badge has room for three digits.
    const double badge_column =
      std::max(badge_size, QFontMetricsF(badge_font).horizontalAdvance("000") + 6.0);
    time_left = padding + badge_column + gap;
    type_left = time_left + label_metrics.horizontalAdvance("00:00:00.0") + gap;
    double type_width = 0.0;
    for (const auto type :
         {EventType::OVERRIDE, EventType::MRM, EventType::OPERATION, EventType::PLANNER,
          EventType::MODIFIER, EventType::OPTIMIZER}) {
      type_width = std::max(type_width, bold_metrics.horizontalAdvance(eventTypeLabel(type)));
    }
    detail_left = type_left + type_width + gap;
  }

  double badgeColumnWidth() const { return time_left - gap - padding; }
  double rowTop(const int row) const { return padding + header_height + row * row_height; }

  QSize size() const { return {width, static_cast<int>(std::ceil(rowTop(rows) + padding))}; }
};

QColor withAlpha(QColor color, const double factor)
{
  color.setAlphaF(color.alphaF() * factor);
  return color;
}
}  // namespace

QColor eventColor(const EventType type)
{
  switch (type) {
    case EventType::OVERRIDE:
      return {149, 117, 205};
    case EventType::MRM:
      return {239, 83, 80};
    case EventType::OPERATION:
      return {102, 187, 106};
    default:
      return {117, 117, 117};
  }
}

QString timeText(const double stamp, const bool use_utc)
{
  // Rounded to tenths first, so that 1.96 s is 2.0 and not 1.10.
  const qint64 tenths = static_cast<qint64>(std::llround(stamp * 10.0));
  const QDateTime time = use_utc ? QDateTime::fromMSecsSinceEpoch(tenths * 100, Qt::UTC)
                                 : QDateTime::fromMSecsSinceEpoch(tenths * 100);
  return time.toString("HH:mm:ss") + "." + QString::number(((tenths % 10) + 10) % 10);
}

QSize measureEventLog(const EventLogStyle & style)
{
  return Layout(style).size();
}

void drawEventLog(
  QPainter & painter, const std::vector<Event> & events, const EventLogStyle & style)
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

  const double right = layout.width - layout.padding;
  const QColor dim(255, 255, 255, 120);

  // The names of the columns.
  painter.setFont(layout.small_font);
  painter.setPen(dim);
  const double header_top = layout.padding;
  const int header_flags = Qt::AlignVCenter | Qt::AlignLeft;
  painter.drawText(
    QRectF(layout.padding, header_top, layout.badgeColumnWidth(), layout.header_height),
    Qt::AlignCenter, "#");
  painter.drawText(
    QRectF(layout.time_left, header_top, 200.0, layout.header_height), header_flags, "Time");
  painter.drawText(
    QRectF(layout.type_left, header_top, 200.0, layout.header_height), header_flags, "Type");
  if (right > layout.detail_left) {
    painter.drawText(
      QRectF(layout.detail_left, header_top, right - layout.detail_left, layout.header_height),
      header_flags, "Detail");
  }
  painter.setPen(QPen(QColor(255, 255, 255, 50), 1.0));
  const double line_y = std::round(header_top + layout.header_height) - 0.5;
  painter.drawLine(QPointF(layout.padding, line_y), QPointF(right, line_y));

  if (events.empty()) {
    painter.setFont(layout.label_font);
    painter.setPen(dim);
    painter.drawText(
      QRectF(layout.time_left, layout.rowTop(0), right - layout.time_left, layout.row_height),
      Qt::AlignLeft | Qt::AlignVCenter, "no events");
    painter.restore();
    return;
  }

  const int count = std::min(static_cast<int>(events.size()), layout.rows);
  for (int row = 0; row < count; ++row) {
    const Event & event = events[row];
    const double top = layout.rowTop(row);
    // An event that is no longer recent is fainter.
    const bool is_old = style.fade_after > 0.0 && style.now - event.stamp > style.fade_after;
    const double strength = is_old ? 0.45 : 1.0;

    // The number on a badge in the color of the type. The badge widens for a long number.
    painter.setFont(layout.badge_font);
    const QString number = QString::number(event.number);
    const double badge_width = std::max(
      layout.badge_size, std::min(
                           layout.badgeColumnWidth(),
                           QFontMetricsF(layout.badge_font).horizontalAdvance(number) + 6.0));
    const QRectF badge(
      layout.padding + (layout.badgeColumnWidth() - badge_width) / 2.0,
      top + (layout.row_height - layout.badge_size) / 2.0, badge_width, layout.badge_size);
    painter.setPen(Qt::NoPen);
    painter.setBrush(withAlpha(eventColor(event.type), strength));
    painter.drawRoundedRect(badge, layout.badge_size / 2.0, layout.badge_size / 2.0);
    painter.setPen(withAlpha(Qt::white, strength));
    painter.drawText(badge, Qt::AlignCenter, number);

    painter.setFont(layout.label_font);
    painter.setPen(withAlpha(QColor(255, 255, 255, 230), strength));
    painter.drawText(
      QRectF(layout.time_left, top, layout.type_left - layout.time_left, layout.row_height),
      Qt::AlignLeft | Qt::AlignVCenter, timeText(event.stamp, style.use_utc));

    painter.setFont(layout.bold_font);
    painter.setPen(withAlpha(Qt::white, strength));
    painter.drawText(
      QRectF(layout.type_left, top, layout.detail_left - layout.type_left, layout.row_height),
      Qt::AlignLeft | Qt::AlignVCenter, eventTypeLabel(event.type));

    const double detail_width = right - layout.detail_left;
    if (detail_width > 0.0) {
      painter.setFont(layout.label_font);
      painter.setPen(withAlpha(QColor(255, 255, 255, 230), strength));
      painter.drawText(
        QRectF(layout.detail_left, top, detail_width, layout.row_height),
        Qt::AlignLeft | Qt::AlignVCenter,
        QFontMetricsF(layout.label_font)
          .elidedText(QString::fromStdString(event.detail), Qt::ElideRight, detail_width));
    }
  }
  painter.restore();
}

}  // namespace autoware::event_log_overlay_rviz_plugin
