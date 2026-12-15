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
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
/// @brief Fonts and the layout that follows from them. It does not depend on which options are lit,
/// so that the list keeps its size.
struct Layout
{
  QFont label_font;
  QFont note_font;
  QFont option_font;
  bool show_icons{true};
  bool show_labels{true};
  double padding{0.0};
  double gap{0.0};
  double row_height{0.0};
  double row_gap{0.0};
  double icon_size{0.0};
  double option_padding{0.0};
  double option_gap{0.0};
  double label_width{0.0};
  /// Width of the options of the widest row, to which every row is stretched.
  double options_width{0.0};

  Layout(const std::vector<StateRow> & rows, const StateListStyle & style)
  : show_icons(style.show_icons), show_labels(style.show_labels)
  {
    label_font.setPixelSize(std::max(style.font_size, 1));
    note_font = label_font;
    note_font.setBold(true);
    // The options are a little smaller than the labels, so that they fit into their boxes.
    option_font.setPixelSize(std::max(static_cast<int>(std::lround(style.font_size * 0.9)), 1));
    option_font.setBold(true);
    const QFontMetricsF label_metrics(label_font);
    const QFontMetricsF option_metrics(option_font);

    const double text_height = label_metrics.height();
    padding = std::max(4.0, text_height * 0.45);
    gap = text_height * 0.45;
    row_height = std::round(text_height * 1.2);
    row_gap = std::max(1.0, std::round(text_height * 0.15));
    icon_size = std::round(text_height * 1.1);
    option_padding = std::round(text_height * 0.3);
    option_gap = std::max(2.0, std::round(text_height * 0.15));
    for (const auto & row : rows) {
      label_width = std::max(label_width, label_metrics.horizontalAdvance(row.label));
      options_width = std::max(options_width, naturalOptionsWidth(row, option_metrics));
    }
  }

  double naturalOptionWidth(const QString & option, const QFontMetricsF & metrics) const
  {
    return metrics.horizontalAdvance(option) + 2.0 * option_padding;
  }

  double naturalOptionsWidth(const StateRow & row, const QFontMetricsF & metrics) const
  {
    double width = 0.0;
    for (const auto & option : row.options) {
      width += naturalOptionWidth(option, metrics);
    }
    return width + option_gap * std::max(0, static_cast<int>(row.options.size()) - 1);
  }

  double iconLeft() const { return padding; }
  double labelLeft() const { return iconLeft() + (show_icons ? icon_size + gap : 0.0); }
  double optionsLeft() const { return labelLeft() + (show_labels ? label_width + gap : 0.0); }
  double rowTop(const std::size_t index) const
  {
    return padding + (row_height + row_gap) * static_cast<double>(index);
  }

  QSize size(const std::size_t row_count) const
  {
    if (row_count == 0) {
      return {};
    }
    const double count = static_cast<double>(row_count);
    return {
      static_cast<int>(std::ceil(optionsLeft() + options_width + padding)),
      static_cast<int>(std::ceil(2.0 * padding + row_height * count + row_gap * (count - 1.0)))};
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

/// @brief Rectangles of the options of a row, stretched to the common width of the options.
std::vector<QRectF> optionRects(const StateRow & row, const double top, const Layout & layout)
{
  std::vector<QRectF> rects;
  if (row.options.isEmpty()) {
    return rects;
  }
  const QFontMetricsF metrics(layout.option_font);
  // The room that the widest row has in addition is shared equally by the options of this row.
  const double extra =
    (layout.options_width - layout.naturalOptionsWidth(row, metrics)) / row.options.size();
  double left = layout.optionsLeft();
  for (const auto & option : row.options) {
    const double width = layout.naturalOptionWidth(option, metrics) + extra;
    rects.emplace_back(left, top, width, layout.row_height);
    left += width + layout.option_gap;
  }
  return rects;
}

bool isClickable(const StateRow & row, const int option)
{
  return option >= 0 && static_cast<std::size_t>(option) < row.clickable.size() &&
         row.clickable[option];
}

/// @brief Draws the options of a row side by side. The lit one is filled with the color of the
/// state, like a selected radio button, and the others are outlined. A clickable option has a
/// brighter outline, and it is highlighted while the mouse pointer is on it.
void drawOptions(
  QPainter & painter, const StateRow & row, const std::size_t row_index, const double top,
  const Layout & layout, const StateListStyle & style)
{
  painter.setFont(layout.option_font);
  const auto rects = optionRects(row, top, layout);
  for (int i = 0; i < static_cast<int>(rects.size()); ++i) {
    const QRectF & rect = rects[i];
    const QRectF box = rect.adjusted(0.5, 0.5, -0.5, -0.5);
    const double radius = std::min(3.0, rect.height() / 2.0);
    const bool is_clickable = isClickable(row, i);
    const bool is_hovered =
      is_clickable && style.hovered && *style.hovered == OptionIndex{row_index, i};
    if (row.indicator.active && *row.indicator.active == i) {
      painter.setPen(is_hovered ? QPen(Qt::white, 1.5) : QPen(Qt::NoPen));
      painter.setBrush(row.indicator.color);
      painter.drawRoundedRect(box, radius, radius);
      // Dark text on the bright fill.
      painter.setPen(QColor(20, 20, 20));
      painter.drawText(rect, Qt::AlignCenter, row.options[i]);
    } else {
      const int outline_alpha = is_hovered ? 230 : (is_clickable ? 110 : 50);
      painter.setPen(QPen(QColor(255, 255, 255, outline_alpha), is_hovered ? 1.5 : 1.0));
      painter.setBrush(QColor(255, 255, 255, is_hovered ? 50 : 12));
      painter.drawRoundedRect(box, radius, radius);
      painter.setPen(QColor(255, 255, 255, is_hovered ? 230 : (is_clickable ? 140 : 95)));
      painter.drawText(rect, Qt::AlignCenter, row.options[i]);
    }
  }
}
}  // namespace

void drawIcon(QPainter & painter, const Icon icon, const QRectF & box, const QColor & color)
{
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  // The drawings below use a 24 x 24 grid.
  painter.translate(box.topLeft());
  painter.scale(box.width() / 24.0, box.height() / 24.0);
  QPen pen(color, 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  painter.setPen(pen);
  painter.setBrush(Qt::NoBrush);

  switch (icon) {
    case Icon::STEERING_WHEEL: {
      painter.drawEllipse(QPointF(12.0, 12.0), 9.0, 9.0);
      painter.setBrush(color);
      painter.drawEllipse(QPointF(12.0, 12.0), 2.2, 2.2);
      painter.drawLine(QPointF(3.5, 11.0), QPointF(9.8, 12.0));
      painter.drawLine(QPointF(20.5, 11.0), QPointF(14.2, 12.0));
      painter.drawLine(QPointF(12.0, 14.2), QPointF(12.0, 20.5));
      break;
    }
    case Icon::CAR: {
      QPainterPath body;
      body.moveTo(3.0, 16.5);
      body.lineTo(3.0, 12.5);
      body.lineTo(6.0, 11.5);
      body.lineTo(8.5, 7.0);
      body.lineTo(15.5, 7.0);
      body.lineTo(18.5, 11.5);
      body.lineTo(21.0, 12.5);
      body.lineTo(21.0, 16.5);
      body.closeSubpath();
      painter.drawPath(body);
      painter.setBrush(color);
      painter.drawEllipse(QPointF(7.5, 17.0), 2.3, 2.3);
      painter.drawEllipse(QPointF(16.5, 17.0), 2.3, 2.3);
      break;
    }
    case Icon::LANES: {
      painter.drawLine(QPointF(7.0, 3.0), QPointF(3.0, 21.0));
      painter.drawLine(QPointF(17.0, 3.0), QPointF(21.0, 21.0));
      pen.setDashPattern({1.5, 2.0});
      painter.setPen(pen);
      painter.drawLine(QPointF(12.0, 3.0), QPointF(12.0, 21.0));
      break;
    }
    case Icon::FLAG: {
      painter.drawLine(QPointF(5.0, 21.0), QPointF(5.0, 3.0));
      QPolygonF flag;
      flag << QPointF(5.0, 3.5) << QPointF(19.0, 7.5) << QPointF(5.0, 11.5);
      painter.setBrush(color);
      painter.drawPolygon(flag);
      break;
    }
    case Icon::CROSSHAIR: {
      painter.drawEllipse(QPointF(12.0, 12.0), 6.5, 6.5);
      painter.drawLine(QPointF(12.0, 2.0), QPointF(12.0, 5.5));
      painter.drawLine(QPointF(12.0, 18.5), QPointF(12.0, 22.0));
      painter.drawLine(QPointF(2.0, 12.0), QPointF(5.5, 12.0));
      painter.drawLine(QPointF(18.5, 12.0), QPointF(22.0, 12.0));
      painter.setBrush(color);
      painter.drawEllipse(QPointF(12.0, 12.0), 1.8, 1.8);
      break;
    }
    case Icon::GAUGE: {
      // A semicircle from 9 o'clock to 3 o'clock with a needle.
      painter.drawArc(QRectF(3.0, 5.0, 18.0, 18.0), 0, 180 * 16);
      painter.drawLine(QPointF(3.0, 14.0), QPointF(21.0, 14.0));
      painter.drawLine(QPointF(12.0, 14.0), QPointF(16.5, 8.5));
      painter.setBrush(color);
      painter.drawEllipse(QPointF(12.0, 14.0), 1.8, 1.8);
      break;
    }
    case Icon::WARNING: {
      QPolygonF triangle;
      triangle << QPointF(12.0, 3.0) << QPointF(22.0, 20.5) << QPointF(2.0, 20.5);
      painter.drawPolygon(triangle);
      painter.drawLine(QPointF(12.0, 9.0), QPointF(12.0, 14.0));
      painter.setBrush(color);
      painter.setPen(Qt::NoPen);
      painter.drawEllipse(QPointF(12.0, 17.3), 1.3, 1.3);
      break;
    }
  }
  painter.restore();
}

QSize measureStateList(const std::vector<StateRow> & rows, const StateListStyle & style)
{
  return Layout(rows, style).size(rows.size());
}

std::optional<OptionIndex> hitTestStateList(
  const std::vector<StateRow> & rows, const StateListStyle & style, const QPointF & point)
{
  const Layout layout(rows, style);
  for (std::size_t row = 0; row < rows.size(); ++row) {
    const auto rects = optionRects(rows[row], layout.rowTop(row), layout);
    for (int option = 0; option < static_cast<int>(rects.size()); ++option) {
      if (rects[option].contains(point)) {
        return OptionIndex{row, option};
      }
    }
  }
  return std::nullopt;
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
    painter.drawRoundedRect(QRectF(0.0, 0.0, size.width(), size.height()), 6.0, 6.0);
  }

  const QColor label_color(255, 255, 255, 170);
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const auto & row = rows[i];
    const double top = layout.rowTop(i);
    // Before the first message nothing is lit, and the icon is gray.
    const QColor & state_color = row.indicator.active || !row.indicator.note.isEmpty()
                                   ? row.indicator.color
                                   : state_colors::unknown;
    if (layout.show_icons) {
      const double icon_top = top + (layout.row_height - layout.icon_size) / 2.0;
      drawIcon(
        painter, row.icon, QRectF(layout.iconLeft(), icon_top, layout.icon_size, layout.icon_size),
        state_color);
    }
    if (layout.show_labels) {
      const QRectF label_rect(layout.labelLeft(), top, layout.label_width + 1.0, layout.row_height);
      if (row.indicator.note.isEmpty()) {
        painter.setFont(layout.label_font);
        drawShadowedText(
          painter, label_rect, Qt::AlignLeft | Qt::AlignVCenter, row.label, label_color);
      } else {
        // The note takes the place of the label, so that the list keeps its width.
        painter.setFont(layout.note_font);
        const QFontMetricsF note_metrics(layout.note_font);
        drawShadowedText(
          painter, label_rect, Qt::AlignLeft | Qt::AlignVCenter,
          note_metrics.elidedText(row.indicator.note, Qt::ElideRight, label_rect.width()),
          state_color);
      }
    }
    drawOptions(painter, row, i, top, layout, style);
  }

  painter.restore();
}

}  // namespace autoware::state_overlay_rviz_plugin
