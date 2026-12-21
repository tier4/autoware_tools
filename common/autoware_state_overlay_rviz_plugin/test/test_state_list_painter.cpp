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

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
const QColor value_color(255, 0, 255);

bool isValueColor(const QRgb pixel)
{
  return qAlpha(pixel) > 150 && qRed(pixel) > 150 && qBlue(pixel) > 150 && qGreen(pixel) < 100;
}

const QStringList options = {"STOP", "AUTO", "LOCAL", "REMOTE"};

std::vector<StateRow> rows(const int count, const Indicator & indicator = {1, value_color, {}})
{
  std::vector<StateRow> result;
  for (int i = 0; i < count; ++i) {
    result.push_back({Icon::STEERING_WHEEL, "Operation", options, indicator});
  }
  return result;
}
}  // namespace

class StateListPainterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Drawing text needs a QGuiApplication. The offscreen platform works without a display.
    if (!QGuiApplication::instance()) {
      qputenv("QT_QPA_PLATFORM", "offscreen");
      static int argc = 1;
      static char name[] = "test_state_list_painter";
      static char * argv[] = {name, nullptr};
      application_ = std::make_unique<QGuiApplication>(argc, argv);
    }
  }

  static void TearDownTestSuite() { application_.reset(); }

private:
  static std::unique_ptr<QGuiApplication> application_;
};

std::unique_ptr<QGuiApplication> StateListPainterTest::application_;

TEST_F(StateListPainterTest, FitsSizeToText)
{
  const StateListStyle style;
  const QSize one_row = measureStateList(rows(1), style);
  const QSize seven_rows = measureStateList(rows(7), style);

  // A row is about one line of text high.
  EXPECT_GT(one_row.height(), style.font_size);
  EXPECT_LT(one_row.height(), style.font_size * 3);
  // Each further row adds the same height, a little less than the height of the first one, which
  // also holds the margins.
  const int row_height = (seven_rows.height() - one_row.height()) / 6;
  EXPECT_GT(row_height, style.font_size);
  EXPECT_LT(row_height, one_row.height());
  EXPECT_EQ(seven_rows.width(), one_row.width());
  // Seven rows of 11 px text stay small.
  EXPECT_LT(seven_rows.width(), 320);
  EXPECT_LT(seven_rows.height(), 160);

  EXPECT_TRUE(measureStateList({}, style).isEmpty());
}

TEST_F(StateListPainterTest, KeepsSizeWhileStatesChange)
{
  const StateListStyle style;
  const QSize size = measureStateList(rows(3), style);

  EXPECT_EQ(measureStateList(rows(3, {3, value_color, {}}), style), size);
  EXPECT_EQ(measureStateList(rows(3, noData()), style), size);
  // A remark is for the Status property of the display. It is not drawn, so the label stays the
  // name of the state.
  const auto draw = [&size, &style](const std::vector<StateRow> & list) {
    QImage image(size, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    drawStateList(painter, list, style);
    painter.end();
    return image;
  };
  const auto with_remark = rows(3, {2, value_color, "A REMARK LONGER THAN THE LABEL"});
  EXPECT_EQ(measureStateList(with_remark, style), size);
  EXPECT_EQ(draw(with_remark), draw(rows(3, {2, value_color, {}})));
}

TEST_F(StateListPainterTest, FollowsWidthThatIsSet)
{
  StateListStyle style;
  const auto list = rows(3);
  const QSize natural = measureStateList(list, style);
  // Right end of the last option of the first row.
  const auto right_end = [&list](const StateListStyle & with) {
    const QSize size = measureStateList(list, with);
    int end = -1;
    for (int x = 0; x < size.width(); ++x) {
      const auto hit = hitTestStateList(list, with, QPointF(x + 0.5, 8.0));
      if (hit && hit->option == 3) {
        end = x;
      }
    }
    return end;
  };

  // A wider list keeps its height, and its options are stretched to the right end.
  style.width = natural.width() + 100;
  EXPECT_EQ(measureStateList(list, style), QSize(natural.width() + 100, natural.height()));
  EXPECT_GT(right_end(style), natural.width() + 100 - 12);

  // The list is not narrower than its content, and the text keeps its size: what is drawn is
  // what is drawn without a width.
  const auto draw = [&list](const StateListStyle & with) {
    QImage image(measureStateList(list, with), QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    drawStateList(painter, list, with);
    painter.end();
    return image;
  };
  const QImage fitted = draw(StateListStyle{});
  for (const int width : {natural.width() - 40, 20, 1}) {
    style.width = width;
    EXPECT_EQ(measureStateList(list, style), natural) << width;
    EXPECT_EQ(draw(style), fitted) << width;
  }

  // The width that fits the content is the one that is used without a width.
  style.width = natural.width();
  EXPECT_EQ(measureStateList(list, style), natural);
}

TEST_F(StateListPainterTest, StretchesOptionsOfShortRowsToWidestRow)
{
  const StateListStyle style;
  std::vector<StateRow> list = rows(1);
  list.push_back({Icon::FLAG, "Route", {"SET"}, {0, value_color, {}}});
  const QSize size = measureStateList(list, style);
  QImage image(size, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    drawStateList(painter, list, style);
  }

  // The single option of the second row is lit and spans to the right end of the first row.
  int right_end = 0;
  for (int y = size.height() / 2; y < size.height(); ++y) {
    for (int x = 0; x < size.width(); ++x) {
      if (isValueColor(image.pixel(x, y))) {
        right_end = std::max(right_end, x);
      }
    }
  }
  EXPECT_GT(right_end, size.width() - 12);
}

TEST_F(StateListPainterTest, FindsOptionUnderPoint)
{
  const StateListStyle style;
  const auto list = rows(2);
  const QSize size = measureStateList(list, style);

  // The options span the right part of each row, from left to right.
  const double row_center = size.height() * 0.75;  // second row
  const auto first = hitTestStateList(list, style, QPointF(size.width() * 0.45, row_center));
  const auto last = hitTestStateList(list, style, QPointF(size.width() - 8.0, row_center));
  ASSERT_TRUE(first);
  ASSERT_TRUE(last);
  EXPECT_EQ(first->row, 1U);
  EXPECT_EQ(last->row, 1U);
  EXPECT_EQ(last->option, 3);
  EXPECT_LT(first->option, last->option);

  // Not on an option: the icon, the label and outside of the list.
  EXPECT_FALSE(hitTestStateList(list, style, QPointF(8.0, row_center)));
  EXPECT_FALSE(hitTestStateList(list, style, QPointF(size.width() + 5.0, row_center)));
}

TEST_F(StateListPainterTest, PutsActionButtonsInColumnAtRightEnd)
{
  const StateListStyle style;
  auto list = rows(3);
  list[1].action = "CLEAR";
  list[2].action = "INIT";
  const QSize size = measureStateList(list, style);
  const auto row_center = [&size](const int row) { return size.height() * (row + 0.5) / 3.0; };
  // Columns of a row that belong to its action button, from the first to the last.
  const auto button_columns = [&](const int row) {
    std::pair<int, int> columns{size.width(), -1};
    for (int x = 0; x < size.width(); ++x) {
      const auto hit = hitTestStateList(list, style, QPointF(x + 0.5, row_center(row)));
      if (hit && hit->option == action_option) {
        EXPECT_EQ(hit->row, static_cast<std::size_t>(row));
        columns.first = std::min(columns.first, x);
        columns.second = std::max(columns.second, x);
      }
    }
    return columns;
  };

  // A row without a button has none, and its options span to the right end.
  EXPECT_EQ(button_columns(0).second, -1);
  const auto last_option =
    hitTestStateList(list, style, QPointF(size.width() - 8.0, row_center(0)));
  ASSERT_TRUE(last_option);
  EXPECT_EQ(last_option->option, 3);

  // The buttons are at the right end, and they share their width whatever their text is.
  const auto clear = button_columns(1);
  const auto init = button_columns(2);
  EXPECT_GT(clear.second, size.width() - 12);
  EXPECT_GT(clear.second - clear.first, 20);
  EXPECT_EQ(init, clear);

  // The options of a row with a button end before the button, with a gap in between.
  const auto before_button =
    hitTestStateList(list, style, QPointF(clear.first - 1.0, row_center(1)));
  EXPECT_FALSE(before_button);
  int last_option_column = -1;
  for (int x = 0; x < clear.first; ++x) {
    const auto hit = hitTestStateList(list, style, QPointF(x + 0.5, row_center(1)));
    if (hit) {
      EXPECT_EQ(hit->row, 1U);
      EXPECT_GE(hit->option, 0);
      last_option_column = x;
    }
  }
  EXPECT_GT(last_option_column, 0);
  EXPECT_LT(last_option_column, clear.first - 2);
  const auto last_of_row =
    hitTestStateList(list, style, QPointF(last_option_column + 0.5, row_center(1)));
  ASSERT_TRUE(last_of_row);
  EXPECT_EQ(last_of_row->option, 3);
}

TEST_F(StateListPainterTest, DrawsActionButtonUnlikeOptions)
{
  StateListStyle style;
  auto list = rows(2, noData());
  list[1].action = "CLEAR";
  const QSize size = measureStateList(list, style);
  const auto draw = [&size](const std::vector<StateRow> & to_draw, const StateListStyle & with) {
    QImage image(size, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    drawStateList(painter, to_draw, with);
    painter.end();
    return image;
  };
  // Pixels that are clearly blue, which nothing but an enabled button is.
  const auto blue_pixels = [](const QImage & image) {
    int count = 0;
    for (int y = 0; y < image.height(); ++y) {
      for (int x = 0; x < image.width(); ++x) {
        const QRgb pixel = image.pixel(x, y);
        count += qAlpha(pixel) > 150 && qBlue(pixel) > qRed(pixel) + 80 ? 1 : 0;
      }
    }
    return count;
  };

  const QImage enabled = draw(list, style);
  EXPECT_GT(blue_pixels(enabled), 50);
  EXPECT_EQ(blue_pixels(draw(rows(2, noData()), style)), 0);

  // The button takes its room from the options of its row, not from the width of the list. It
  // does not change the size of the list, whether it is enabled or not.
  list[1].is_action_enabled = false;
  EXPECT_EQ(measureStateList(list, style), size);
  const QImage disabled = draw(list, style);
  EXPECT_EQ(blue_pixels(disabled), 0);
  EXPECT_NE(disabled, enabled);

  // A button that is hidden while it is not enabled leaves its room empty.
  list[1].hides_disabled_action = true;
  EXPECT_EQ(measureStateList(list, style), size);
  const QImage hidden = draw(list, style);
  EXPECT_NE(hidden, disabled);
  list[1].is_action_enabled = true;
  EXPECT_EQ(draw(list, style), enabled);
  list[1].is_action_enabled = false;
  list[1].hides_disabled_action = false;

  // Only an enabled button is highlighted under the mouse pointer.
  style.hovered = OptionIndex{1, action_option};
  EXPECT_EQ(draw(list, style), disabled);
  list[1].is_action_enabled = true;
  EXPECT_NE(draw(list, style), enabled);
  // The highlight is that of the button, not of an option of the row.
  style.hovered = OptionIndex{0, action_option};
  EXPECT_EQ(draw(list, style), enabled);
}

TEST_F(StateListPainterTest, DrawsButtonRowBelowOptionsOfSameName)
{
  StateListStyle style;
  auto list = rows(1, noData());
  StateRow buttons{Icon::ARROW, "Change to", options, noData()};
  buttons.is_button_row = true;
  buttons.enabled = {true, false, true, true};
  list.push_back(buttons);
  const QSize size = measureStateList(list, style);
  const auto draw = [&size](const std::vector<StateRow> & to_draw, const StateListStyle & with) {
    QImage image(size, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    drawStateList(painter, to_draw, with);
    painter.end();
    return image;
  };
  // Clearly blue pixels of the lower half, which only enabled buttons have, by option.
  const auto blue_pixels_by_button = [&](const QImage & image) {
    std::vector<int> counts(options.size(), 0);
    for (int y = size.height() / 2; y < size.height(); ++y) {
      for (int x = 0; x < size.width(); ++x) {
        const QRgb pixel = image.pixel(x, y);
        const auto hit = hitTestStateList(list, style, QPointF(x + 0.5, y + 0.5));
        if (hit && qAlpha(pixel) > 150 && qBlue(pixel) > qRed(pixel) + 80) {
          ++counts[hit->option];
        }
      }
    }
    return counts;
  };

  // The button row is as large as a row of a state with the same label and options, and each
  // button is below the option of its name.
  auto as_states = rows(2);
  as_states[1].label = "Change to";
  EXPECT_EQ(size, measureStateList(as_states, style));
  for (int x = 0; x < size.width(); ++x) {
    const auto option = hitTestStateList(list, style, QPointF(x + 0.5, size.height() * 0.25));
    const auto button = hitTestStateList(list, style, QPointF(x + 0.5, size.height() * 0.75));
    ASSERT_EQ(option.has_value(), button.has_value()) << x;
    if (option) {
      EXPECT_EQ(option->row, 0U);
      EXPECT_EQ(button->row, 1U);
      EXPECT_EQ(option->option, button->option) << x;
    }
  }

  // The enabled buttons are blue, and the one that is not enabled is not.
  const QImage plain = draw(list, style);
  const auto blue = blue_pixels_by_button(plain);
  EXPECT_GT(blue[0], 30);
  EXPECT_EQ(blue[1], 0);
  EXPECT_GT(blue[2], 30);
  EXPECT_GT(blue[3], 30);

  // An enabled button is highlighted under the mouse pointer.
  style.hovered = OptionIndex{1, 2};
  EXPECT_NE(draw(list, style), plain);
  // A button that is not enabled is not, and neither is an option of a state, which only shows it.
  style.hovered = OptionIndex{1, 1};
  EXPECT_EQ(draw(list, style), plain);
  style.hovered = OptionIndex{0, 2};
  EXPECT_EQ(draw(list, style), plain);

  // Nothing is lit in a button row, whatever its indicator says.
  list[1].indicator = {0, value_color, {}};
  bool has_value_color = false;
  const QImage with_indicator = draw(list, StateListStyle{});
  for (int y = size.height() / 2; y < size.height(); ++y) {
    for (int x = 0; x < size.width(); ++x) {
      has_value_color |= hitTestStateList(list, style, QPointF(x + 0.5, y + 0.5)).has_value() &&
                         isValueColor(with_indicator.pixel(x, y));
    }
  }
  EXPECT_FALSE(has_value_color);
}

TEST_F(StateListPainterTest, LeavesOutIconsAndLabels)
{
  StateListStyle style;
  const QSize full = measureStateList(rows(3), style);
  style.show_labels = false;
  const QSize icons_only = measureStateList(rows(3), style);
  style.show_icons = false;
  const QSize values_only = measureStateList(rows(3), style);

  EXPECT_LT(icons_only.width(), full.width() - 30);
  EXPECT_LT(values_only.width(), icons_only.width() - 8);
  EXPECT_EQ(icons_only.height(), full.height());
}

TEST_F(StateListPainterTest, DrawsIconsInColorOfValue)
{
  const QRectF box(0.0, 0.0, 48.0, 48.0);
  for (const Icon icon :
       {Icon::STEERING_WHEEL, Icon::CAR, Icon::LANES, Icon::FLAG, Icon::CROSSHAIR, Icon::GAUGE,
        Icon::WARNING, Icon::STOP_SIGN, Icon::ARROW}) {
    QImage image(48, 48, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    {
      QPainter painter(&image);
      drawIcon(painter, icon, box, value_color);
    }
    int count = 0;
    for (int y = 0; y < image.height(); ++y) {
      for (int x = 0; x < image.width(); ++x) {
        count += isValueColor(image.pixel(x, y)) ? 1 : 0;
      }
    }
    // A line drawing, neither empty nor a filled square.
    EXPECT_GT(count, 60) << "icon " << static_cast<int>(icon);
    EXPECT_LT(count, 48 * 48 / 2) << "icon " << static_cast<int>(icon);
  }
}

TEST_F(StateListPainterTest, GrowsWithFontSize)
{
  StateListStyle style;
  const QSize small = measureStateList(rows(3), style);
  style.font_size = 22;
  const QSize large = measureStateList(rows(3), style);

  EXPECT_GT(large.width(), small.width() * 3 / 2);
  EXPECT_GT(large.height(), small.height() * 3 / 2);
}

TEST_F(StateListPainterTest, LightsOnlyActiveOption)
{
  const StateListStyle style;
  const auto lit_columns = [&style](const Indicator & indicator) {
    const auto list = rows(1, indicator);
    const QSize size = measureStateList(list, style);
    QImage image(size, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    {
      QPainter painter(&image);
      drawStateList(painter, list, style);
    }
    int left = size.width();
    int right = -1;
    for (int y = 0; y < size.height(); ++y) {
      for (int x = 0; x < size.width(); ++x) {
        if (isValueColor(image.pixel(x, y))) {
          left = std::min(left, x);
          right = std::max(right, x);
        }
      }
    }
    return std::make_pair(left, right);
  };

  const auto second = lit_columns({1, value_color, {}});
  const auto fourth = lit_columns({3, value_color, {}});
  // The icon is drawn in the color too, so the lit option is the rightmost colored area.
  EXPECT_LT(second.second, fourth.second - 20);
  // Nothing is lit before the first message, and the icon is gray.
  EXPECT_EQ(lit_columns(noData()).second, -1);
}

TEST_F(StateListPainterTest, DrawsValuesInTheirColorInsideMeasuredSize)
{
  const StateListStyle style;
  const auto list = rows(2);
  const QSize size = measureStateList(list, style);
  QImage image(size.width() + 20, size.height() + 20, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    drawStateList(painter, list, style);
  }

  int inside = 0;
  int outside = 0;
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const bool is_inside = x < size.width() && y < size.height();
      if (isValueColor(image.pixel(x, y))) {
        ++(is_inside ? inside : outside);
      }
      if (!is_inside) {
        EXPECT_EQ(qAlpha(image.pixel(x, y)), 0) << x << ", " << y;
      }
    }
  }
  EXPECT_GT(inside, 20);
  EXPECT_EQ(outside, 0);
}

}  // namespace autoware::state_overlay_rviz_plugin
