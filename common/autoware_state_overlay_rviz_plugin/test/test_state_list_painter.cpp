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
  // A note that is longer than the label is shortened instead of widening the list.
  EXPECT_EQ(
    measureStateList(rows(3, {2, value_color, "A NOTE LONGER THAN THE LABEL"}), style), size);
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

TEST_F(StateListPainterTest, HighlightsHoveredClickableOption)
{
  StateListStyle style;
  auto list = rows(1, noData());
  const QSize size = measureStateList(list, style);
  const auto draw = [&size](const std::vector<StateRow> & to_draw, const StateListStyle & with) {
    QImage image(size, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    drawStateList(painter, to_draw, with);
    painter.end();
    return image;
  };

  const QImage plain = draw(list, style);
  style.hovered = OptionIndex{0, 2};
  // Hovering does not change an option that cannot be clicked.
  EXPECT_EQ(draw(list, style), plain);

  list[0].clickable = {false, false, true, false};
  const QImage clickable = draw(list, style);
  style.hovered.reset();
  const QImage clickable_not_hovered = draw(list, style);
  EXPECT_NE(clickable_not_hovered, plain);
  EXPECT_NE(clickable, clickable_not_hovered);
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
        Icon::WARNING}) {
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
