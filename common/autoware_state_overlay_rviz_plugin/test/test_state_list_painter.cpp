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

#include <memory>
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

std::vector<StateRow> rows(const int count, const QString & value = "AUTONOMOUS")
{
  std::vector<StateRow> result;
  for (int i = 0; i < count; ++i) {
    result.push_back({"Operation", {value, value_color}});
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
  const QSize longer_value = measureStateList(rows(1, "OPERATING: EMERGENCY STOP"), style);

  // A row is about one line of text high.
  EXPECT_GT(one_row.height(), style.font_size);
  EXPECT_LT(one_row.height(), style.font_size * 3);
  // Each further row adds the same height, a little less than the height of the first one, which
  // also holds the margins.
  const int row_height = (seven_rows.height() - one_row.height()) / 6;
  EXPECT_GT(row_height, style.font_size);
  EXPECT_LT(row_height, one_row.height());
  EXPECT_EQ(seven_rows.width(), one_row.width());
  EXPECT_GT(longer_value.width(), one_row.width());
  // Seven rows of 11 px text stay small.
  EXPECT_LT(seven_rows.width(), 200);
  EXPECT_LT(seven_rows.height(), 130);

  EXPECT_TRUE(measureStateList({}, style).isEmpty());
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
