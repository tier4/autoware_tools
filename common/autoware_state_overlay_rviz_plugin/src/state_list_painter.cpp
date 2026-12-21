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
/// @brief Colors of the action buttons. A button is a dark blue pill with white text, while a lit
/// option is a bright box with dark text, so that a button is not mistaken for a state.
namespace action_colors
{
const QColor fill(30, 110, 200, 200);
const QColor hovered_fill(50, 140, 240, 240);
const QColor outline(120, 180, 255);
}  // namespace action_colors

/// @brief Fonts and the layout that follows from them. It does not depend on which options are lit,
/// so that the list keeps its size.
struct Layout
{
  QFont label_font;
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
  /// Width of the options of the widest row, to which every row is stretched. In a row with an
  /// action button it holds the button too.
  double options_width{0.0};
  double action_padding{0.0};
  /// Distance of the action button from the options, which is larger than that between options.
  double action_gap{0.0};
  /// Width of the widest action button. The buttons share it, so that they form a column. 0 if no
  /// row has a button.
  double action_width{0.0};

  Layout(const std::vector<StateRow> & rows, const StateListStyle & style)
  : show_icons(style.show_icons), show_labels(style.show_labels)
  {
    label_font.setPixelSize(std::max(style.font_size, 1));
    // The options are a little smaller than the labels, so that they fit into their boxes.
    option_font.setPixelSize(std::max(static_cast<int>(std::lround(style.font_size * 0.9)), 1));
    option_font.setBold(true);
    const QFontMetricsF label_metrics(label_font);

    const double text_height = label_metrics.height();
    padding = std::max(4.0, text_height * 0.45);
    gap = text_height * 0.45;
    row_height = std::round(text_height * 1.2);
    row_gap = std::max(1.0, std::round(text_height * 0.15));
    icon_size = std::round(text_height * 1.1);
    option_gap = std::max(2.0, std::round(text_height * 0.15));
    action_gap = std::round(text_height * 0.5);
    for (const auto & row : rows) {
      label_width = std::max(label_width, label_metrics.horizontalAdvance(row.label));
    }
    option_padding = std::round(text_height * 0.3);
    action_padding = std::round(text_height * 0.5);
    const QFontMetricsF option_metrics(option_font);
    for (const auto & row : rows) {
      if (!row.action.isEmpty()) {
        action_width = std::max(
          action_width, option_metrics.horizontalAdvance(row.action) + 2.0 * action_padding);
      }
    }
    for (const auto & row : rows) {
      options_width =
        std::max(options_width, naturalOptionsWidth(row, option_metrics) + actionRoom(row));
    }

    // A width that is set is that of the box, as in CSS: it does not change the size of the text.
    // A wider list stretches the options, and the list is not narrower than its content.
    if (style.width > 0) {
      options_width = std::max(options_width, style.width - optionsLeft() - padding);
    }
  }

  /// @brief Width that the action button of a row takes from its options, with the gap.
  double actionRoom(const StateRow & row) const
  {
    return row.action.isEmpty() ? 0.0 : action_gap + action_width;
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
    // The sum of a width that was set is that width but for the rounding of the additions, which
    // must not add a pixel.
    return {
      static_cast<int>(std::ceil(optionsLeft() + options_width + padding - 1e-6)),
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
    (layout.options_width - layout.actionRoom(row) - layout.naturalOptionsWidth(row, metrics)) /
    row.options.size();
  double left = layout.optionsLeft();
  for (const auto & option : row.options) {
    const double width = layout.naturalOptionWidth(option, metrics) + extra;
    rects.emplace_back(left, top, width, layout.row_height);
    left += width + layout.option_gap;
  }
  return rects;
}

/// @brief Rectangle of the action button of a row at the right end of the row, or an empty one if
/// the row has no button.
QRectF actionRect(const StateRow & row, const double top, const Layout & layout)
{
  if (row.action.isEmpty()) {
    return {};
  }
  return {
    layout.optionsLeft() + layout.options_width - layout.action_width, top, layout.action_width,
    layout.row_height};
}

/// @brief Draws a button as a blue pill, unlike the options, which are boxes in the color of the
/// state. It is dimmed if it is not enabled, and highlighted while the mouse pointer is on it.
void drawButton(
  QPainter & painter, const QRectF & rect, const QString & text, const bool is_enabled,
  const bool is_hovered, const Layout & layout)
{
  const QRectF box = rect.adjusted(0.5, 1.5, -0.5, -1.5);
  const double radius = box.height() / 2.0;
  painter.setFont(layout.option_font);
  if (!is_enabled) {
    painter.setPen(QPen(QColor(255, 255, 255, 35), 1.0));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(box, radius, radius);
    painter.setPen(QColor(255, 255, 255, 60));
  } else {
    painter.setPen(is_hovered ? QPen(Qt::white, 1.5) : QPen(action_colors::outline, 1.0));
    painter.setBrush(is_hovered ? action_colors::hovered_fill : action_colors::fill);
    painter.drawRoundedRect(box, radius, radius);
    painter.setPen(Qt::white);
  }
  painter.drawText(rect, Qt::AlignCenter, text);
}

bool isHovered(const StateListStyle & style, const std::size_t row, const int option)
{
  return style.hovered && *style.hovered == OptionIndex{row, option};
}

void drawAction(
  QPainter & painter, const StateRow & row, const std::size_t row_index, const double top,
  const Layout & layout, const StateListStyle & style)
{
  const QRectF rect = actionRect(row, top, layout);
  if (rect.isEmpty() || (!row.is_action_enabled && row.hides_disabled_action)) {
    return;
  }
  drawButton(
    painter, rect, row.action, row.is_action_enabled,
    row.is_action_enabled && isHovered(style, row_index, action_option), layout);
}

bool isEnabled(const StateRow & row, const int option)
{
  return option >= 0 && static_cast<std::size_t>(option) < row.enabled.size() &&
         row.enabled[option];
}

/// @brief Draws the options of a row side by side. In a row of a state the lit one is filled with
/// the color of the state, like a selected radio button, and the others are outlined. In a button
/// row they are buttons.
void drawOptions(
  QPainter & painter, const StateRow & row, const std::size_t row_index, const double top,
  const Layout & layout, const StateListStyle & style)
{
  painter.setFont(layout.option_font);
  const auto rects = optionRects(row, top, layout);
  for (int i = 0; i < static_cast<int>(rects.size()); ++i) {
    const QRectF & rect = rects[i];
    if (row.is_button_row) {
      const bool is_enabled = isEnabled(row, i);
      drawButton(
        painter, rect, row.options[i], is_enabled, is_enabled && isHovered(style, row_index, i),
        layout);
      continue;
    }
    const QRectF box = rect.adjusted(0.5, 0.5, -0.5, -0.5);
    const double radius = std::min(3.0, rect.height() / 2.0);
    if (row.indicator.active && *row.indicator.active == i) {
      painter.setPen(Qt::NoPen);
      painter.setBrush(row.indicator.color);
      painter.drawRoundedRect(box, radius, radius);
      // Dark text on the bright fill.
      painter.setPen(QColor(20, 20, 20));
      painter.drawText(rect, Qt::AlignCenter, row.options[i]);
    } else {
      painter.setPen(QPen(QColor(255, 255, 255, 50), 1.0));
      painter.setBrush(QColor(255, 255, 255, 12));
      painter.drawRoundedRect(box, radius, radius);
      painter.setPen(QColor(255, 255, 255, 95));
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
    case Icon::STOP_SIGN: {
      QPolygonF octagon;
      octagon << QPointF(8.0, 3.0) << QPointF(16.0, 3.0) << QPointF(21.0, 8.0)
              << QPointF(21.0, 16.0) << QPointF(16.0, 21.0) << QPointF(8.0, 21.0)
              << QPointF(3.0, 16.0) << QPointF(3.0, 8.0);
      painter.drawPolygon(octagon);
      painter.drawLine(QPointF(8.0, 12.0), QPointF(16.0, 12.0));
      break;
    }
    case Icon::ARROW: {
      // Down from the row above, then to the right.
      QPainterPath path;
      path.moveTo(7.0, 3.0);
      path.lineTo(7.0, 13.0);
      path.lineTo(19.0, 13.0);
      painter.drawPath(path);
      painter.drawLine(QPointF(19.0, 13.0), QPointF(15.0, 9.0));
      painter.drawLine(QPointF(19.0, 13.0), QPointF(15.0, 17.0));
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
    if (actionRect(rows[row], layout.rowTop(row), layout).contains(point)) {
      return OptionIndex{row, action_option};
    }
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
    const QColor & state_color = row.indicator.active ? row.indicator.color : state_colors::unknown;
    if (layout.show_icons) {
      const double icon_top = top + (layout.row_height - layout.icon_size) / 2.0;
      drawIcon(
        painter, row.icon, QRectF(layout.iconLeft(), icon_top, layout.icon_size, layout.icon_size),
        state_color);
    }
    if (layout.show_labels) {
      const QRectF label_rect(layout.labelLeft(), top, layout.label_width + 1.0, layout.row_height);
      // The label is the name of the state whatever the state is. The options tell the state.
      painter.setFont(layout.label_font);
      drawShadowedText(
        painter, label_rect, Qt::AlignLeft | Qt::AlignVCenter, row.label, label_color);
    }
    drawOptions(painter, row, i, top, layout, style);
    drawAction(painter, row, i, top, layout, style);
  }

  painter.restore();
}

}  // namespace autoware::state_overlay_rviz_plugin
