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

const QColor line_color(255, 0, 255);
const QColor reference_color(0, 255, 255);

bool isLineColor(const QRgb pixel)
{
  return qAlpha(pixel) > 200 && qRed(pixel) > 200 && qBlue(pixel) > 200 && qGreen(pixel) < 80;
}

bool isReferenceColor(const QRgb pixel)
{
  return qAlpha(pixel) > 200 && qGreen(pixel) > 200 && qBlue(pixel) > 200 && qRed(pixel) < 80;
}

bool isYellow(const QRgb pixel)
{
  return qAlpha(pixel) > 200 && qRed(pixel) > 200 && qGreen(pixel) > 200 && qBlue(pixel) < 80;
}

bool isDrawn(const QRgb pixel)
{
  return qAlpha(pixel) > 100;
}

/// @brief Color of the title, the axis labels and the text of the legend.
bool isTextColor(const QRgb pixel)
{
  return qAlpha(pixel) > 150 && qRed(pixel) > 180 && qGreen(pixel) > 180 && qBlue(pixel) > 180;
}

/// @brief Text of the legend. Its thin glyphs are darkened by the backdrop of the legend.
bool isLegendTextColor(const QRgb pixel)
{
  return qAlpha(pixel) > 150 && qRed(pixel) > 100 && qGreen(pixel) > 100 && qBlue(pixel) > 100;
}

/// @brief Where the pixels of one color are.
struct Extent
{
  int pixel_count{0};
  int top{std::numeric_limits<int>::max()};
  int bottom{-1};
  int left{std::numeric_limits<int>::max()};
  int right{-1};
  /// Number of the pixels in each pixel column.
  std::vector<int> column_counts = std::vector<int>(image_width, 0);
};

Extent measure(const QImage & image, bool (*is_counted)(QRgb), const QRect & area)
{
  Extent extent;
  for (int y = area.top(); y <= area.bottom(); ++y) {
    for (int x = area.left(); x <= area.right(); ++x) {
      if (!is_counted(image.pixel(x, y))) {
        continue;
      }
      ++extent.pixel_count;
      ++extent.column_counts[x];
      extent.top = std::min(extent.top, y);
      extent.bottom = std::max(extent.bottom, y);
      extent.left = std::min(extent.left, x);
      extent.right = std::max(extent.right, x);
    }
  }
  return extent;
}

Extent measure(const QImage & image, bool (*is_counted)(QRgb))
{
  return measure(image, is_counted, image.rect());
}

/// @brief Style with a value axis from 0 to 1 and without the legend, so that the line is the only
/// thing drawn in its color.
GraphStyle defaultStyle()
{
  GraphStyle style;
  style.time_window = time_window;
  style.background_alpha = 0.0;
  style.font_size = 8;
  style.show_legend = false;
  style.legend_font_size = 8;
  style.y_min = 0.0;
  style.y_max = 1.0;
  return style;
}

QImage draw(const std::vector<GraphSeries> & series, const GraphStyle & style)
{
  QImage image(image_width, image_height, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    drawLineGraph(painter, QRectF(0.0, 0.0, image_width, image_height), series, style);
  }
  return image;
}

QImage draw(const std::vector<QPointF> & points, const GraphStyle & style = defaultStyle())
{
  GraphSeries series;
  series.label = "label of the line";
  series.color = line_color;
  series.points = points;
  return draw(std::vector<GraphSeries>{series}, style);
}

/// @brief A flat line at `value` in the first half of the time window, in the line color.
GraphSeries earlierSeries(const double value, const Axis axis)
{
  GraphSeries series;
  series.label = "earlier";
  series.color = line_color;
  series.points = {{-time_window, value}, {-time_window * 0.55, value}};
  series.axis = axis;
  return series;
}

/// @brief A flat line at `value` in the second half of the time window, in the reference color.
///
/// It does not overlap with earlierSeries(), so neither of the two lines hides the other one when
/// they are at the same height, and it ends before "now".
GraphSeries laterSeries(const double value, const Axis axis)
{
  GraphSeries series;
  series.label = "later";
  series.color = reference_color;
  series.points = {{-time_window * 0.45, value}, {-time_window * 0.25, value}};
  series.axis = axis;
  return series;
}

/// @brief Middle of the image, without the tick labels on both sides. With two axes, the labels
/// of an axis are drawn in the color of its line.
const QRect plot_interior(60, 0, image_width - 120, image_height - 20);

/// @brief Style in which both ends of both value axes follow the data.
GraphStyle fittedStyle()
{
  GraphStyle style = defaultStyle();
  style.y_min.reset();
  style.y_max.reset();
  return style;
}

Extent drawAndMeasureLine(
  const std::vector<QPointF> & points, const GraphStyle & style = defaultStyle())
{
  return measure(draw(points, style), isLineColor);
}

/// @brief Longest run of columns without the line, between the first and the last column with it.
int longestGap(const Extent & extent)
{
  int longest = 0;
  int current = 0;
  for (int x = extent.left; x <= extent.right; ++x) {
    current = extent.column_counts[x] > 0 ? 0 : current + 1;
    longest = std::max(longest, current);
  }
  return longest;
}

/// @brief A series without a value, so that nothing but its legend is drawn in its color.
std::vector<QPointF> noValue()
{
  return {{-1.0, std::numeric_limits<double>::quiet_NaN()}};
}

const std::vector<QPointF> flat_line = {{-time_window, 0.5}, {0.0, 0.5}};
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

TEST(FormatValue, ShowsTinyValuesAsZero)
{
  // The noise of a signal that stands still.
  EXPECT_EQ(formatValue(-2.79e-107, 2), "0.00");
  EXPECT_EQ(formatValue(3.16e-106, 2), "0.00");
  EXPECT_EQ(formatValue(-0.004, 2), "0.00");
  EXPECT_EQ(formatValue(0.006, 2), "0.01");
  EXPECT_EQ(formatValue(-1.5, 1), "-1.5");
  EXPECT_EQ(formatValue(0.00012, 5), "0.00012");
  EXPECT_EQ(formatValue(2.5e7, 2), "2.5e+07");
  EXPECT_EQ(formatValue(std::numeric_limits<double>::quiet_NaN(), 2), "--");
}

TEST_F(LineGraphPainterTest, DrawsLineAcrossTimeWindow)
{
  const Extent extent = drawAndMeasureLine(flat_line);

  EXPECT_EQ(longestGap(extent), 0);
  EXPECT_GT(extent.right - extent.left, image_width / 2);
  // A flat line of the default width is only a few pixels high.
  EXPECT_LT(extent.bottom - extent.top, 6);
}

TEST_F(LineGraphPainterTest, TakesRowForTitleOnlyIfThereIsOne)
{
  // Above the line and right of the value labels there is nothing but the title.
  const QRect title_area(40, 0, image_width - 40, 16);
  GraphStyle style = defaultStyle();
  const QImage without_title = draw(flat_line, style);
  style.title = "Title of the graph";
  const QImage with_title = draw(flat_line, style);

  EXPECT_EQ(measure(without_title, isTextColor, title_area).pixel_count, 0);
  EXPECT_GT(measure(with_title, isTextColor, title_area).pixel_count, 20);
  // The plot starts below the title, so the line in its middle is lower.
  EXPECT_GT(measure(with_title, isLineColor).top, measure(without_title, isLineColor).top + 2);
}

TEST_F(LineGraphPainterTest, DrawsLegendInsidePlotWithoutTakingRoom)
{
  GraphStyle style = defaultStyle();
  const Extent line_without_legend = drawAndMeasureLine({{-time_window, 0.1}, {0.0, 0.1}}, style);
  EXPECT_EQ(measure(draw(noValue(), style), isLineColor).pixel_count, 0);

  style.show_legend = true;
  // The piece of the line in the legend is in the top left corner by default.
  const Extent swatch = measure(draw(noValue(), style), isLineColor);
  ASSERT_GT(swatch.pixel_count, 0);
  EXPECT_LT(swatch.right, image_width / 2);
  EXPECT_LT(swatch.bottom, image_height / 2);

  // The plot has the same size with the legend, so a line in its lower part stays put.
  const QRect lower_half(0, image_height / 2, image_width, image_height / 2);
  const Extent line_with_legend =
    measure(draw({{-time_window, 0.1}, {0.0, 0.1}}, style), isLineColor, lower_half);
  EXPECT_EQ(line_with_legend.top, line_without_legend.top);
  EXPECT_EQ(line_with_legend.bottom, line_without_legend.bottom);
}

TEST_F(LineGraphPainterTest, PlacesLegendInChosenCorner)
{
  GraphStyle style = defaultStyle();
  style.show_legend = true;

  style.legend_position = LegendPosition::TOP_RIGHT;
  const Extent top_right = measure(draw(noValue(), style), isLineColor);
  style.legend_position = LegendPosition::BOTTOM_LEFT;
  const Extent bottom_left = measure(draw(noValue(), style), isLineColor);
  style.legend_position = LegendPosition::BOTTOM_RIGHT;
  const Extent bottom_right = measure(draw(noValue(), style), isLineColor);

  ASSERT_GT(top_right.pixel_count, 0);
  ASSERT_GT(bottom_left.pixel_count, 0);
  ASSERT_GT(bottom_right.pixel_count, 0);
  EXPECT_GT(top_right.left, image_width / 2);
  EXPECT_LT(top_right.bottom, image_height / 2);
  EXPECT_LT(bottom_left.right, image_width / 2);
  EXPECT_GT(bottom_left.top, image_height / 2);
  EXPECT_GT(bottom_right.left, image_width / 2);
  EXPECT_GT(bottom_right.top, image_height / 2);
}

TEST_F(LineGraphPainterTest, DrawsLegendInItsOwnFontSize)
{
  // The text of the legend is in the top left corner of the plot, right of the value labels.
  const QRect legend_area(40, 0, image_width / 2, image_height / 2);
  GraphStyle style = defaultStyle();
  style.show_legend = true;
  style.legend_font_size = 7;
  const int small_legend =
    measure(draw(noValue(), style), isLegendTextColor, legend_area).pixel_count;
  style.legend_font_size = 14;
  const int large_legend =
    measure(draw(noValue(), style), isLegendTextColor, legend_area).pixel_count;

  EXPECT_GT(small_legend, 0);
  EXPECT_GT(large_legend, small_legend * 2);
}

TEST_F(LineGraphPainterTest, LabelsTicksOfTimeAxis)
{
  // Below the plot, away from both ends of the time axis.
  const QRect middle_of_time_axis(image_width / 3, image_height - 16, image_width / 3, 16);

  EXPECT_GT(measure(draw(flat_line), isTextColor, middle_of_time_axis).pixel_count, 0);
}

TEST_F(LineGraphPainterTest, FixesEachEndOfValueAxisSeparately)
{
  // A flat line is drawn in the middle of the plot when both ends follow the data.
  const std::vector<QPointF> points = {{-time_window, 10.0}, {0.0, 10.0}};
  GraphStyle style = defaultStyle();
  style.y_min.reset();
  style.y_max.reset();
  const Extent fitted = drawAndMeasureLine(points, style);

  // Axis from 5 to about 11: the line is in the upper part.
  style.y_min = 5.0;
  const Extent lower_end_fixed = drawAndMeasureLine(points, style);

  // Axis from about 9 to 15: the line is in the lower part.
  style.y_min.reset();
  style.y_max = 15.0;
  const Extent upper_end_fixed = drawAndMeasureLine(points, style);

  // Axis from 0 to 40: the line is a quarter of the height above the bottom.
  style.y_min = 0.0;
  style.y_max = 40.0;
  const Extent both_ends_fixed = drawAndMeasureLine(points, style);

  ASSERT_GT(fitted.pixel_count, 0);
  ASSERT_GT(lower_end_fixed.pixel_count, 0);
  ASSERT_GT(upper_end_fixed.pixel_count, 0);
  ASSERT_GT(both_ends_fixed.pixel_count, 0);
  EXPECT_LT(lower_end_fixed.top, fitted.top - 20);
  EXPECT_GT(upper_end_fixed.top, fitted.top + 20);
  EXPECT_GT(both_ends_fixed.top, fitted.top + 15);
  EXPECT_LT(both_ends_fixed.top, upper_end_fixed.top);
}

TEST_F(LineGraphPainterTest, KeepsAxisValidWhenDataIsBeyondFixedEnd)
{
  // The data is far below the fixed lower end, so the line is outside of the plot.
  GraphStyle style = defaultStyle();
  style.y_min = 100.0;
  style.y_max.reset();
  const QImage image = draw({{-time_window, 1.0}, {0.0, 1.0}}, style);

  EXPECT_EQ(measure(image, isLineColor).pixel_count, 0);
  // The labels of the axes are still drawn, so the graph was not given up.
  EXPECT_GT(measure(image, isTextColor).pixel_count, 0);
}

TEST_F(LineGraphPainterTest, DrawsReferenceLineAndFitsAxisToIt)
{
  const std::vector<QPointF> points = {{-time_window, 10.0}, {0.0, 10.0}};
  GraphStyle style = defaultStyle();
  style.y_min.reset();
  style.y_max.reset();
  const Extent line_alone = drawAndMeasureLine(points, style);

  style.reference_lines.push_back({20.0, "", reference_color});
  const QImage image = draw(points, style);
  const Extent reference = measure(image, isReferenceColor);
  const Extent line = measure(image, isLineColor);

  // The reference line spans the plot and is thin.
  ASSERT_GT(reference.pixel_count, 0);
  EXPECT_GT(reference.right - reference.left, image_width / 2);
  EXPECT_LT(reference.bottom - reference.top, 3);
  // The axis now reaches up to the reference line, which is above the data.
  EXPECT_LT(reference.bottom, line.top);
  EXPECT_GT(line.top, line_alone.top + 15);
}

TEST_F(LineGraphPainterTest, LabelsReferenceLine)
{
  GraphStyle style = defaultStyle();
  style.reference_lines.push_back({0.5, "", reference_color});
  const int without_label = measure(draw(noValue(), style), isReferenceColor).pixel_count;
  style.reference_lines.back().label = "Upper Limit";
  const int with_label = measure(draw(noValue(), style), isReferenceColor).pixel_count;

  EXPECT_GT(without_label, 0);
  EXPECT_GT(with_label, without_label);
}

TEST_F(LineGraphPainterTest, LabelsReferenceLineAwayFromLegend)
{
  // The line itself is the same in both images, so a difference comes from the label.
  const QRect left_half(0, 0, image_width / 2, image_height);
  const QRect right_half(image_width / 2, 0, image_width / 2, image_height);
  GraphStyle style = defaultStyle();
  style.show_legend = true;
  style.reference_lines.push_back({0.2, "Lower Limit", reference_color});

  style.legend_position = LegendPosition::TOP_LEFT;
  const QImage legend_on_left = draw(noValue(), style);
  style.legend_position = LegendPosition::TOP_RIGHT;
  const QImage legend_on_right = draw(noValue(), style);

  EXPECT_GT(
    measure(legend_on_left, isReferenceColor, right_half).pixel_count,
    measure(legend_on_right, isReferenceColor, right_half).pixel_count);
  EXPECT_GT(
    measure(legend_on_right, isReferenceColor, left_half).pixel_count,
    measure(legend_on_left, isReferenceColor, left_half).pixel_count);
}

TEST_F(LineGraphPainterTest, LeavesOutReferenceLineOutsideOfFixedAxis)
{
  GraphStyle style = defaultStyle();
  style.reference_lines.push_back({2.0, "Upper Limit", reference_color});

  // The value axis is fixed to the range from 0 to 1.
  EXPECT_EQ(measure(draw(flat_line, style), isReferenceColor).pixel_count, 0);
}

TEST_F(LineGraphPainterTest, PlotsLineAgainstRightAxisWithScaleOfItsOwn)
{
  const GraphStyle style = fittedStyle();
  const auto top_of = [](const QImage & image, bool (*is_counted)(QRgb)) {
    return measure(image, is_counted, plot_interior).top;
  };

  // An axis that fits both 10 and 1000 puts the two lines at its bottom and at its top.
  const QImage one_axis =
    draw({earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::LEFT)}, style);
  EXPECT_GT(top_of(one_axis, isLineColor), top_of(one_axis, isReferenceColor) + 60);

  // On an axis of its own, each of the two flat lines is in the middle of the plot.
  const QImage two_axes =
    draw({earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::RIGHT)}, style);
  EXPECT_NEAR(top_of(two_axes, isLineColor), top_of(two_axes, isReferenceColor), 3);
}

TEST_F(LineGraphPainterTest, DrawsRightAxisOnlyIfSomethingUsesIt)
{
  const GraphStyle style = fittedStyle();
  const QImage one_axis =
    draw({earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::LEFT)}, style);
  const QImage two_axes =
    draw({earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::RIGHT)}, style);

  // The lines end before "now", so the right edge of the image, between the title and the time
  // labels, only holds the tick labels of the right axis.
  const QRect right_edge(image_width - 12, 20, 12, image_height - 45);
  EXPECT_EQ(measure(one_axis, isDrawn, right_edge).pixel_count, 0);
  EXPECT_GT(measure(two_axes, isDrawn, right_edge).pixel_count, 0);
  // The labels take room from the plot, so the later line ends further to the left.
  EXPECT_LT(
    measure(two_axes, isReferenceColor, plot_interior).right,
    measure(one_axis, isReferenceColor, plot_interior).right - 5);
}

TEST_F(LineGraphPainterTest, FixesEndsOfRightAxisSeparatelyFromLeftAxis)
{
  GraphStyle style = fittedStyle();
  const std::vector<GraphSeries> series = {
    earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::RIGHT)};
  const QImage fitted = draw(series, style);

  // Right axis from 0 to 4000: its line is a quarter of the height above the bottom.
  style.right_y_min = 0.0;
  style.right_y_max = 4000.0;
  const QImage right_axis_fixed = draw(series, style);

  EXPECT_GT(
    measure(right_axis_fixed, isReferenceColor, plot_interior).top,
    measure(fitted, isReferenceColor, plot_interior).top + 15);
  EXPECT_EQ(
    measure(right_axis_fixed, isLineColor, plot_interior).top,
    measure(fitted, isLineColor, plot_interior).top);
}

TEST_F(LineGraphPainterTest, PlacesReferenceLineOnItsAxis)
{
  GraphStyle style = fittedStyle();
  const std::vector<GraphSeries> series = {
    earlierSeries(10.0, Axis::LEFT), laterSeries(1000.0, Axis::RIGHT)};
  // The value of the reference line is one of the right axis, on which it meets the line at 1000.
  // It is visible where the lines of the series do not cover it.
  style.reference_lines.push_back({1000.0, "", QColor(255, 255, 0), Axis::RIGHT});
  const QImage image = draw(series, style);

  const Extent reference = measure(image, isYellow, plot_interior);
  ASSERT_GT(reference.pixel_count, 0);
  EXPECT_NEAR(reference.top, measure(image, isReferenceColor, plot_interior).top, 4);
  // The line of the left axis at 10 is in the middle of the plot too, although 1000 is far
  // above 10.
  EXPECT_NEAR(reference.top, measure(image, isLineColor, plot_interior).top, 4);
}

TEST_F(LineGraphPainterTest, KeepsPeakOfSingleSampleInDenseLine)
{
  // 1 kHz, i.e. dozens of samples per pixel column, with one sample that stands out.
  std::vector<QPointF> points;
  const int sample_count = 20000;
  for (int i = 0; i < sample_count; ++i) {
    points.emplace_back(-time_window + time_window * i / sample_count, i == 12345 ? 1.0 : 0.0);
  }

  const Extent flat = drawAndMeasureLine({{-time_window, 0.0}, {0.0, 0.0}});
  const Extent extent = drawAndMeasureLine(points);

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

  const Extent extent = drawAndMeasureLine(points);

  ASSERT_GT(extent.pixel_count, 0);
  EXPECT_GT(longestGap(extent), 40);
  EXPECT_LT(longestGap(extent), 80);
}

TEST_F(LineGraphPainterTest, DrawsIsolatedSampleAsDot)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Extent extent = drawAndMeasureLine({{-15.0, nan}, {-10.0, 0.5}, {-5.0, nan}});

  EXPECT_GT(extent.pixel_count, 0);
  EXPECT_LT(extent.pixel_count, 40);
}

/// @brief Style of a profile: the horizontal axis is of what lies ahead.
GraphStyle aheadStyle()
{
  GraphStyle style = defaultStyle();
  style.x_axis = XAxis::AHEAD;
  return style;
}

TEST_F(LineGraphPainterTest, DrawsProfileFromLeftEndOfAxis)
{
  // The first half of what lies ahead is the left half of the plot.
  const Extent first_half =
    drawAndMeasureLine({{0.0, 0.5}, {time_window / 2.0, 0.5}}, aheadStyle());
  ASSERT_GT(first_half.pixel_count, 0);
  EXPECT_LT(first_half.left, image_width / 5);
  EXPECT_NEAR(first_half.right, (first_half.left + image_width) / 2, 12);

  const Extent second_half =
    drawAndMeasureLine({{time_window / 2.0, 0.5}, {time_window, 0.5}}, aheadStyle());
  ASSERT_GT(second_half.pixel_count, 0);
  EXPECT_NEAR(second_half.left, first_half.right, 6);
  EXPECT_GT(second_half.right, image_width - 20);

  // With the axis of the past, what lies ahead is not in the plot.
  EXPECT_LT(drawAndMeasureLine({{1.0, 0.5}, {time_window, 0.5}}).pixel_count, 10);
  // And with the axis of what lies ahead, the past is not.
  EXPECT_LT(drawAndMeasureLine({{-time_window, 0.5}, {-1.0, 0.5}}, aheadStyle()).pixel_count, 10);
}

TEST_F(LineGraphPainterTest, LeavesOutProfileBeyondEndOfAxis)
{
  // The line goes on to twice the length of the axis, and it is cut at the end of the plot.
  const Extent extent = drawAndMeasureLine({{0.0, 0.5}, {2.0 * time_window, 0.5}}, aheadStyle());
  const Extent to_end = drawAndMeasureLine({{0.0, 0.5}, {time_window, 0.5}}, aheadStyle());
  EXPECT_EQ(longestGap(extent), 0);
  EXPECT_NEAR(extent.right, to_end.right, 2);
}

TEST_F(LineGraphPainterTest, FitsValueAxisToProfileInsideAxis)
{
  // The value beyond the end of the axis does not count: the line that is in the plot is flat,
  // so it is drawn in the middle.
  GraphStyle style = aheadStyle();
  style.y_min.reset();
  style.y_max.reset();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Extent extent = drawAndMeasureLine(
    {{0.0, 0.5}, {time_window, 0.5}, {1.5 * time_window, nan}, {2.0 * time_window, 100.0}}, style);
  ASSERT_GT(extent.pixel_count, 0);
  EXPECT_GT(extent.top, image_height / 4);
  EXPECT_LT(extent.bottom, image_height * 3 / 4);
}

TEST_F(LineGraphPainterTest, LabelsTicksOfAxisAhead)
{
  const QRect middle_of_axis(image_width / 3, image_height - 16, image_width / 3, 16);
  const std::vector<QPointF> line = {{0.0, 0.5}, {time_window, 0.5}};

  const QImage image = draw(line, aheadStyle());
  EXPECT_GT(measure(image, isTextColor, middle_of_axis).pixel_count, 0);

  // The origin is labeled from the left end of the plot, and the tick at the end of the axis up
  // to the right end, so that neither label leaves the graph.
  const Extent line_extent = measure(image, isLineColor);
  const QRect below_left_end(line_extent.left, image_height - 16, 20, 16);
  const QRect below_right_end(line_extent.right - 20, image_height - 16, 20, 16);
  const QRect beyond_right_end(
    line_extent.right + 3, image_height - 16, image_width - line_extent.right - 3, 16);
  EXPECT_GT(measure(image, isTextColor, below_left_end).pixel_count, 0);
  EXPECT_GT(measure(image, isTextColor, below_right_end).pixel_count, 0);
  EXPECT_EQ(measure(image, isTextColor, beyond_right_end).pixel_count, 0);

  GraphStyle other_origin = aheadStyle();
  other_origin.x_origin_label = "0m";
  EXPECT_NE(draw(line, other_origin), image);
  GraphStyle other_unit = aheadStyle();
  other_unit.x_unit = "m";
  EXPECT_NE(draw(line, other_unit), image);
}

TEST_F(LineGraphPainterTest, ShowsFirstValueOfProfileInLegend)
{
  GraphStyle style = aheadStyle();
  style.show_legend = true;
  // The lines are above the fixed value axis, so that only the legend tells them apart.
  const QImage image = draw({{0.0, 5.0}, {time_window, 7.0}}, style);
  EXPECT_EQ(draw({{0.0, 5.0}, {time_window, 9.0}}, style), image);
  EXPECT_NE(draw({{0.0, 6.0}, {time_window, 7.0}}, style), image);

  // The legend of a scrolling graph has the latest value.
  style.x_axis = XAxis::PAST;
  const QImage scrolling = draw({{-time_window, 5.0}, {0.0, 7.0}}, style);
  EXPECT_EQ(draw({{-time_window, 6.0}, {0.0, 7.0}}, style), scrolling);
  EXPECT_NE(draw({{-time_window, 5.0}, {0.0, 9.0}}, style), scrolling);
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
