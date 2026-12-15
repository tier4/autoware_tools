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

#include "state_list_painter.hpp"

#include <QFont>
#include <QFontMetricsF>
#include <QRectF>

#include <algorithm>
#include <cmath>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
/// @brief Fonts and the layout that follows from them.
struct Layout
{
  QFont label_font;
  QFont value_font;
  double padding{0.0};
  double column_gap{0.0};
  double row_height{0.0};
  double label_width{0.0};
  double value_width{0.0};

  Layout(const std::vector<StateRow> & rows, const StateListStyle & style)
  {
    label_font.setPixelSize(std::max(style.font_size, 1));
    // The values are bold, so that they stand out from the names.
    value_font = label_font;
    value_font.setBold(true);
    const QFontMetricsF label_metrics(label_font);
    const QFontMetricsF value_metrics(value_font);

    padding = std::max(3.0, label_metrics.height() * 0.35);
    column_gap = label_metrics.height() * 0.6;
    row_height = std::max(label_metrics.height(), value_metrics.height());
    for (const auto & row : rows) {
      label_width = std::max(label_width, label_metrics.horizontalAdvance(row.label));
      value_width = std::max(value_width, value_metrics.horizontalAdvance(row.value.text));
    }
  }

  QSize size(const std::size_t row_count) const
  {
    if (row_count == 0) {
      return {};
    }
    return {
      static_cast<int>(std::ceil(2.0 * padding + label_width + column_gap + value_width)),
      static_cast<int>(std::ceil(2.0 * padding + row_height * static_cast<double>(row_count)))};
  }
};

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
}  // namespace

QSize measureStateList(const std::vector<StateRow> & rows, const StateListStyle & style)
{
  return Layout(rows, style).size(rows.size());
}

void drawStateList(
  QPainter & painter, const std::vector<StateRow> & rows, const StateListStyle & style)
{
  if (rows.empty()) {
    return;
  }
  const Layout layout(rows, style);
  const QSize size = layout.size(rows.size());

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);

  const double background_alpha = std::clamp(style.background_alpha, 0.0, 1.0);
  if (background_alpha > 0.0) {
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, static_cast<int>(std::lround(background_alpha * 255.0))));
    painter.drawRoundedRect(QRectF(0.0, 0.0, size.width(), size.height()), 4.0, 4.0);
  }

  const QColor label_color(255, 255, 255, 170);
  const double value_left = layout.padding + layout.label_width + layout.column_gap;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const double top = layout.padding + layout.row_height * static_cast<double>(i);
    painter.setFont(layout.label_font);
    drawShadowedText(
      painter, QRectF(layout.padding, top, layout.label_width + 1.0, layout.row_height),
      Qt::AlignLeft | Qt::AlignVCenter, rows[i].label, label_color);
    painter.setFont(layout.value_font);
    drawShadowedText(
      painter, QRectF(value_left, top, layout.value_width + 1.0, layout.row_height),
      Qt::AlignLeft | Qt::AlignVCenter, rows[i].value.text, rows[i].value.color);
  }

  painter.restore();
}

}  // namespace autoware::state_overlay_rviz_plugin
