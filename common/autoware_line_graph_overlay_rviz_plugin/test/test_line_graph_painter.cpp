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

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
constexpr int image_width = 360;
constexpr int image_height = 150;
constexpr double time_window = 20.0;
// The legend is drawn in the color of the line. It lies above this row with the font size used
// here, so the rows from here on only contain the line itself in that color.
constexpr int first_line_row = 30;

const QColor line_color(255, 0, 255);

bool isLineColor(const QRgb pixel)
{
  return qAlpha(pixel) > 200 && qRed(pixel) > 200 && qBlue(pixel) > 200 && qGreen(pixel) < 80;
}

/// @brief Where the line was drawn, below the legend.
struct LineExtent
{
  int pixel_count{0};
  int top{std::numeric_limits<int>::max()};
  int bottom{-1};
  /// Number of line pixels in each pixel column.
  std::vector<int> column_counts = std::vector<int>(image_width, 0);
};

LineExtent drawAndMeasure(const std::vector<QPointF> & points)
{
  GraphSeries series;
  series.color = line_color;
  series.points = points;

  GraphStyle style;
  style.time_window = time_window;
  style.background_alpha = 0.0;
  style.font_size = 8;
  style.auto_y_range = false;
  style.y_min = 0.0;
  style.y_max = 1.0;

  QImage image(image_width, image_height, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    drawLineGraph(painter, QRectF(0.0, 0.0, image_width, image_height), {series}, style);
  }

  LineExtent extent;
  for (int y = first_line_row; y < image_height; ++y) {
    for (int x = 0; x < image_width; ++x) {
      if (!isLineColor(image.pixel(x, y))) {
        continue;
      }
      ++extent.pixel_count;
      ++extent.column_counts[x];
      extent.top = std::min(extent.top, y);
      extent.bottom = std::max(extent.bottom, y);
    }
  }
  return extent;
}

/// @brief Longest run of columns without the line, between the first and the last column with it.
int longestGap(const LineExtent & extent)
{
  const auto & counts = extent.column_counts;
  const auto has_line = [](const int count) { return count > 0; };
  const auto first = std::find_if(counts.begin(), counts.end(), has_line);
  const auto last = std::find_if(counts.rbegin(), counts.rend(), has_line).base();

  int longest = 0;
  int current = 0;
  for (auto it = first; it < last; ++it) {
    current = *it > 0 ? 0 : current + 1;
    longest = std::max(longest, current);
  }
  return longest;
}
}  // namespace

class LineGraphPainterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Drawing text needs a QGuiApplication. The offscreen platform works without a display.
    if (!QGuiApplication::instance()) {
      qputenv("QT_QPA_PLATFORM", "offscreen");
      static int argc = 1;
      static char name[] = "test_line_graph_painter";
      static char * argv[] = {name, nullptr};
      application_ = std::make_unique<QGuiApplication>(argc, argv);
    }
  }

  static void TearDownTestSuite() { application_.reset(); }

private:
  static std::unique_ptr<QGuiApplication> application_;
};

std::unique_ptr<QGuiApplication> LineGraphPainterTest::application_;

TEST_F(LineGraphPainterTest, DrawsLineAcrossTimeWindow)
{
  const LineExtent extent = drawAndMeasure({{-time_window, 0.5}, {0.0, 0.5}});

  EXPECT_EQ(longestGap(extent), 0);
  EXPECT_GT(
    std::count_if(
      extent.column_counts.begin(), extent.column_counts.end(),
      [](const int count) { return count > 0; }),
    image_width / 2);
  // A flat line of the default width is only a few pixels high.
  EXPECT_LT(extent.bottom - extent.top, 6);
}

TEST_F(LineGraphPainterTest, KeepsPeakOfSingleSampleInDenseLine)
{
  // 1 kHz, i.e. dozens of samples per pixel column, with one sample that stands out.
  std::vector<QPointF> points;
  const int sample_count = 20000;
  for (int i = 0; i < sample_count; ++i) {
    points.emplace_back(-time_window + time_window * i / sample_count, i == 12345 ? 1.0 : 0.0);
  }

  const LineExtent flat = drawAndMeasure({{-time_window, 0.0}, {0.0, 0.0}});
  const LineExtent extent = drawAndMeasure(points);

  ASSERT_GT(flat.pixel_count, 0);
  ASSERT_GT(extent.pixel_count, 0);
  EXPECT_LT(extent.top, flat.top - 60);
  EXPECT_EQ(longestGap(extent), 0);
}

TEST_F(LineGraphPainterTest, BreaksLineWhereValueIsMissing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<QPointF> points;
  const int sample_count = 2000;
  for (int i = 0; i < sample_count; ++i) {
    const double time = -time_window + time_window * i / sample_count;
    // No value for 4 s of the 20 s window, which is about a fifth of the plot width.
    points.emplace_back(time, (time > -12.0 && time < -8.0) ? nan : 0.5);
  }

  const LineExtent extent = drawAndMeasure(points);

  ASSERT_GT(extent.pixel_count, 0);
  EXPECT_GT(longestGap(extent), 40);
  EXPECT_LT(longestGap(extent), 80);
}

TEST_F(LineGraphPainterTest, DrawsIsolatedSampleAsDot)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const LineExtent extent = drawAndMeasure({{-15.0, nan}, {-10.0, 0.5}, {-5.0, nan}});

  EXPECT_GT(extent.pixel_count, 0);
  EXPECT_LT(extent.pixel_count, 40);
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
