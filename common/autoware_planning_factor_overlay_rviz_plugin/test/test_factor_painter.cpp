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

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

namespace
{
Factor velocityFactor(const double distance, const bool is_stopped, const std::string & behavior)
{
  Factor factor;
  factor.kind = Factor::Kind::VELOCITY;
  factor.module = behavior;
  factor.action = is_stopped ? "stop" : "slow down";
  factor.is_active = is_stopped;
  factor.distance = distance;
  factor.end_distance = distance;
  return factor;
}

Factor steeringFactor(
  const double start, const double end, const Factor::Direction direction, const bool is_turning)
{
  Factor factor;
  factor.kind = Factor::Kind::STEERING;
  factor.module = "lane_change";
  factor.action = "shift";
  factor.is_active = is_turning;
  factor.distance = start;
  factor.end_distance = end;
  factor.direction = direction;
  return factor;
}

/// @brief Whether a pixel has about the color, which the antialiased edges of a shape do not.
bool isColor(const QRgb pixel, const QColor & color)
{
  return qAlpha(pixel) > 200 && std::abs(qRed(pixel) - color.red()) < 30 &&
         std::abs(qGreen(pixel) - color.green()) < 30 && std::abs(qBlue(pixel) - color.blue()) < 30;
}

QImage draw(const std::vector<Factor> & factors, const FactorOverlayStyle & style)
{
  QImage image(measureFactorOverlay(style), QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawFactorOverlay(painter, factors, style);
  painter.end();
  return image;
}

/// @brief Columns of the strip that have the color, from the first to the last, or {-1, -1}.
std::pair<int, int> stripColumns(
  const QImage & image, const FactorOverlayStyle & style, const QColor & color)
{
  const QRectF strip = stripRect(style);
  std::pair<int, int> columns{-1, -1};
  for (int x = 0; x < image.width(); ++x) {
    for (int y = static_cast<int>(strip.top()); y <= static_cast<int>(strip.bottom()) + 1; ++y) {
      if (isColor(image.pixel(x, y), color)) {
        columns.first = columns.first < 0 ? x : columns.first;
        columns.second = x;
        break;
      }
    }
  }
  return columns;
}

int countColor(const QImage & image, const QColor & color, const int top, const int bottom)
{
  int count = 0;
  for (int y = top; y < std::min(bottom, image.height()); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      count += isColor(image.pixel(x, y), color) ? 1 : 0;
    }
  }
  return count;
}
}  // namespace

class FactorPainterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Drawing text needs a QGuiApplication. The offscreen platform works without a display.
    if (!QGuiApplication::instance()) {
      qputenv("QT_QPA_PLATFORM", "offscreen");
      static int argc = 1;
      static char name[] = "test_factor_painter";
      static char * argv[] = {name, nullptr};
      application_ = std::make_unique<QGuiApplication>(argc, argv);
    }
  }

  static void TearDownTestSuite() { application_.reset(); }

private:
  static std::unique_ptr<QGuiApplication> application_;
};

std::unique_ptr<QGuiApplication> FactorPainterTest::application_;

TEST_F(FactorPainterTest, KeepsSizeWhateverTheFactorsAre)
{
  const FactorOverlayStyle style;
  const QSize size = measureFactorOverlay(style);
  EXPECT_EQ(size.width(), style.width);
  // The strip and four rows of 11 px text stay small.
  EXPECT_GT(size.height(), 4 * style.font_size);
  EXPECT_LT(size.height(), 140);

  // Nothing is drawn outside of that size, with no factor and with more than there are rows.
  std::vector<Factor> many;
  for (int i = 0; i < 12; ++i) {
    many.push_back(
      velocityFactor(10.0 * i, i == 0, "a-behavior-with-a-long-name-" + std::to_string(i)));
  }
  for (const auto & factors : {std::vector<Factor>{}, many}) {
    QImage image(size.width() + 20, size.height() + 20, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    {
      QPainter painter(&image);
      drawFactorOverlay(painter, factors, style);
    }
    for (int y = 0; y < image.height(); ++y) {
      for (int x = 0; x < image.width(); ++x) {
        if (x >= size.width() || y >= size.height()) {
          ASSERT_EQ(qAlpha(image.pixel(x, y)), 0) << x << ", " << y;
        }
      }
    }
  }
}

TEST_F(FactorPainterTest, GrowsWithRowsAndFontSize)
{
  FactorOverlayStyle style;
  const QSize four_rows = measureFactorOverlay(style);
  style.rows = 6;
  const QSize six_rows = measureFactorOverlay(style);
  style.rows = 2;
  const QSize two_rows = measureFactorOverlay(style);
  style.rows = 0;
  const QSize strip_only = measureFactorOverlay(style);
  EXPECT_GT(six_rows.height(), four_rows.height());
  // Each row adds the same height.
  EXPECT_EQ(six_rows.height() - four_rows.height(), four_rows.height() - two_rows.height());
  // Without rows only the strip is left, which is higher than a line of text.
  EXPECT_LT(strip_only.height(), two_rows.height());
  EXPECT_GT(strip_only.height(), style.font_size);

  style.rows = 4;
  style.font_size = 22;
  EXPECT_GT(measureFactorOverlay(style).height(), four_rows.height());
  EXPECT_EQ(measureFactorOverlay(style).width(), four_rows.width());
}

TEST_F(FactorPainterTest, PutsVelocityFactorAtItsDistance)
{
  FactorOverlayStyle style;
  style.rows = 0;
  const QRectF strip = stripRect(style);
  const auto center_of = [&style](const double distance, const bool is_stopped) {
    const QColor color = is_stopped ? factor_colors::stop : factor_colors::slow_down;
    const auto columns =
      stripColumns(draw({velocityFactor(distance, is_stopped, "")}, style), style, color);
    EXPECT_GE(columns.first, 0) << distance;
    return (columns.first + columns.second + 1) / 2.0;
  };

  // The vehicle is at the left end and the range at the right end.
  EXPECT_NEAR(center_of(0.0, true), strip.left(), 1.5);
  EXPECT_NEAR(center_of(50.0, false), strip.center().x(), 1.5);
  EXPECT_NEAR(center_of(100.0, false), strip.right(), 1.5);
  EXPECT_NEAR(center_of(25.0, true), strip.left() + strip.width() / 4.0, 1.5);
  // A factor behind the vehicle is at the vehicle.
  EXPECT_NEAR(center_of(-5.0, true), strip.left(), 1.5);

  // The range sets the scale.
  style.range = 50.0;
  EXPECT_NEAR(center_of(25.0, false), stripRect(style).center().x(), 1.5);
}

TEST_F(FactorPainterTest, ColorsVelocityFactorByItsStatus)
{
  FactorOverlayStyle style;
  style.rows = 0;
  const QImage stopped = draw({velocityFactor(30.0, true, "")}, style);
  const QImage approaching = draw({velocityFactor(30.0, false, "")}, style);
  EXPECT_GT(countColor(stopped, factor_colors::stop, 0, stopped.height()), 20);
  EXPECT_EQ(countColor(stopped, factor_colors::slow_down, 0, stopped.height()), 0);
  EXPECT_GT(countColor(approaching, factor_colors::slow_down, 0, approaching.height()), 10);
  EXPECT_EQ(countColor(approaching, factor_colors::stop, 0, approaching.height()), 0);
}

TEST_F(FactorPainterTest, DrawsFactorBeyondRangeFainterAtTheEnd)
{
  FactorOverlayStyle style;
  style.rows = 0;
  const QImage beyond = draw({velocityFactor(250.0, false, "")}, style);
  // It is not drawn in its full color, but it is drawn, at the right end of the strip.
  EXPECT_EQ(countColor(beyond, factor_colors::slow_down, 0, beyond.height()), 0);
  const QImage empty = draw({}, style);
  EXPECT_NE(beyond, empty);
  const QRectF strip = stripRect(style);
  int first_changed = -1;
  for (int x = 0; x < beyond.width() && first_changed < 0; ++x) {
    for (int y = 0; y < beyond.height(); ++y) {
      if (beyond.pixel(x, y) != empty.pixel(x, y)) {
        first_changed = x;
        break;
      }
    }
  }
  EXPECT_GT(first_changed, strip.right() - 20.0);

  // A factor without a distance has no place on the strip.
  EXPECT_EQ(
    draw({velocityFactor(std::numeric_limits<double>::quiet_NaN(), false, "")}, style), empty);
}

TEST_F(FactorPainterTest, DrawsSteeringFactorAsSection)
{
  FactorOverlayStyle style;
  style.rows = 0;
  const QRectF strip = stripRect(style);
  const QImage image = draw({steeringFactor(25.0, 75.0, Factor::Direction::LEFT, true)}, style);
  const auto columns = stripColumns(image, style, factor_colors::steering);
  // The section spans from its beginning to its end.
  EXPECT_NEAR(columns.first, strip.left() + strip.width() * 0.25, 8.0);
  EXPECT_NEAR(columns.second, strip.left() + strip.width() * 0.75, 3.0);

  // The direction changes the drawing, and so does whether the vehicle is turning.
  EXPECT_NE(draw({steeringFactor(25.0, 75.0, Factor::Direction::RIGHT, true)}, style), image);
  EXPECT_NE(draw({steeringFactor(25.0, 75.0, Factor::Direction::NONE, true)}, style), image);
  EXPECT_NE(draw({steeringFactor(25.0, 75.0, Factor::Direction::LEFT, false)}, style), image);

  // A section that the vehicle is in begins at the vehicle.
  const auto within = stripColumns(
    draw({steeringFactor(-10.0, 20.0, Factor::Direction::RIGHT, true)}, style), style,
    factor_colors::steering);
  EXPECT_NEAR(within.first, strip.left(), 3.0);
  EXPECT_NEAR(within.second, strip.left() + strip.width() * 0.2, 3.0);
}

TEST_F(FactorPainterTest, ListsNearestFactorsAndCountsTheRest)
{
  FactorOverlayStyle style;
  style.rows = 3;
  const int list_top = static_cast<int>(stripRect(style).bottom()) + 14;
  const auto list_pixels = [&](const std::vector<Factor> & factors, const QColor & color) {
    const QImage image = draw(factors, style);
    return countColor(image, color, list_top, image.height());
  };

  // A row has the symbol and the distance of its factor in the color of the factor.
  const std::vector<Factor> one = {velocityFactor(18.2, true, "traffic-signal")};
  const int one_stop = list_pixels(one, factor_colors::stop);
  EXPECT_GT(one_stop, 30);
  EXPECT_EQ(list_pixels(one, factor_colors::slow_down), 0);

  // Three factors fill the three rows.
  std::vector<Factor> factors = {
    velocityFactor(18.2, true, "traffic-signal"), velocityFactor(42.0, true, "stop-sign"),
    velocityFactor(60.0, true, "crosswalk")};
  EXPECT_GT(list_pixels(factors, factor_colors::stop), 2 * one_stop);
  // With a fourth one the last row says how many are left out, so only two are listed.
  factors.push_back(velocityFactor(80.0, true, "intersection"));
  const int listed = list_pixels(factors, factor_colors::stop);
  EXPECT_GT(listed, one_stop);
  EXPECT_LT(listed, list_pixels({factors[0], factors[1], factors[2]}, factor_colors::stop));
  // More factors change the count that is shown, not the rows.
  const QImage four = draw(factors, style);
  factors.push_back(velocityFactor(90.0, true, "merge"));
  EXPECT_NE(draw(factors, style), four);
}

TEST_F(FactorPainterTest, SaysWhyTheListIsEmpty)
{
  FactorOverlayStyle style;
  const QImage no_factors = draw({}, style);
  style.has_data = false;
  const QImage no_data = draw({}, style);
  EXPECT_NE(no_factors, no_data);
  // With factors there is nothing to say.
  style.has_data = true;
  EXPECT_NE(draw({velocityFactor(10.0, false, "crosswalk")}, style), no_factors);
}

TEST_F(FactorPainterTest, ListsModuleAndAction)
{
  const FactorOverlayStyle style;
  Factor factor = velocityFactor(10.0, true, "obstacle_stop");
  const QImage image = draw({factor}, style);
  factor.module = "traffic_light_stop";
  EXPECT_NE(draw({factor}, style), image);
  factor.module = "obstacle_stop";
  factor.action = "halt";
  EXPECT_NE(draw({factor}, style), image);
  // A module without a name is still listed.
  factor.module.clear();
  EXPECT_NE(draw({factor}, style), draw({}, style));
}

TEST_F(FactorPainterTest, ListsCountOfFactorsThatAreAlike)
{
  const FactorOverlayStyle style;
  Factor factor = velocityFactor(10.0, true, "validator");
  const QImage once = draw({factor}, style);
  factor.count = 2;
  const QImage twice = draw({factor}, style);
  EXPECT_NE(twice, once);
  factor.count = 3;
  EXPECT_NE(draw({factor}, style), twice);
}

TEST_F(FactorPainterTest, ListsDetailInRoomThatModuleLeaves)
{
  const FactorOverlayStyle style;
  Factor factor = velocityFactor(10.0, true, "validator");
  const QImage without_detail = draw({factor}, style);
  factor.detail = "red_light_violation";
  const QImage with_detail = draw({factor}, style);
  EXPECT_NE(with_detail, without_detail);
  factor.detail = "collision";
  EXPECT_NE(draw({factor}, style), with_detail);

  // A module that fills the row leaves no room, and its detail is left out.
  factor.module = std::string(80, 'm');
  factor.detail.clear();
  const QImage long_module = draw({factor}, style);
  factor.detail = "red_light_violation";
  EXPECT_EQ(draw({factor}, style), long_module);
}

TEST_F(FactorPainterTest, FormatsDistance)
{
  EXPECT_EQ(distanceText(velocityFactor(18.24, false, "")), "18.2 m");
  EXPECT_EQ(distanceText(velocityFactor(0.0, true, "")), "0.0 m");
  EXPECT_EQ(distanceText(velocityFactor(-0.5, true, "")), "-0.5 m");
  EXPECT_EQ(distanceText(velocityFactor(std::numeric_limits<double>::quiet_NaN(), false, "")), "-");
  EXPECT_EQ(
    distanceText(steeringFactor(75.2, 90.4, Factor::Direction::LEFT, false)),
    QString::fromUtf8("75 \u2013 90 m"));
  // Within the section its beginning is behind the vehicle.
  EXPECT_EQ(
    distanceText(steeringFactor(-3.0, 12.0, Factor::Direction::LEFT, true)),
    QString::fromUtf8("0 \u2013 12 m"));
}

TEST_F(FactorPainterTest, ColorsFactorByKindAndStatus)
{
  EXPECT_EQ(factorColor(velocityFactor(1.0, true, "")), factor_colors::stop);
  EXPECT_EQ(factorColor(velocityFactor(1.0, false, "")), factor_colors::slow_down);
  EXPECT_EQ(
    factorColor(steeringFactor(1.0, 2.0, Factor::Direction::LEFT, true)), factor_colors::steering);
}

}  // namespace autoware::planning_factor_overlay_rviz_plugin
