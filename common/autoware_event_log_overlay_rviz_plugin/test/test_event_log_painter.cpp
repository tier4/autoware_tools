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

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <gtest/gtest.h>

#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

namespace
{
bool isColor(const QRgb pixel, const QColor & color)
{
  return qAlpha(pixel) > 200 && std::abs(qRed(pixel) - color.red()) < 30 &&
         std::abs(qGreen(pixel) - color.green()) < 30 && std::abs(qBlue(pixel) - color.blue()) < 30;
}

int countColor(const QImage & image, const QColor & color)
{
  int count = 0;
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      count += isColor(image.pixel(x, y), color) ? 1 : 0;
    }
  }
  return count;
}

QImage draw(const std::vector<Event> & events, const EventLogStyle & style)
{
  QImage image(measureEventLog(style), QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawEventLog(painter, events, style);
  painter.end();
  return image;
}

EventLogStyle styleAt(const double now)
{
  EventLogStyle style;
  style.now = now;
  style.use_utc = true;
  return style;
}
}  // namespace

class EventLogPainterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Drawing text needs a QGuiApplication. The offscreen platform works without a display.
    if (!QGuiApplication::instance()) {
      qputenv("QT_QPA_PLATFORM", "offscreen");
      static int argc = 1;
      static char name[] = "test_event_log_painter";
      static char * argv[] = {name, nullptr};
      application_ = std::make_unique<QGuiApplication>(argc, argv);
    }
  }

  static void TearDownTestSuite() { application_.reset(); }

private:
  static std::unique_ptr<QGuiApplication> application_;
};

std::unique_ptr<QGuiApplication> EventLogPainterTest::application_;

TEST_F(EventLogPainterTest, KeepsSizeWhateverTheEventsAre)
{
  const EventLogStyle style = styleAt(100.0);
  const QSize size = measureEventLog(style);
  EXPECT_EQ(size.width(), style.width);
  // A header and six rows of 11 px text stay small.
  EXPECT_GT(size.height(), 6 * style.font_size);
  EXPECT_LT(size.height(), 160);

  // Nothing is drawn outside of that size, with no event and with more events than rows, long
  // details and large numbers.
  std::vector<Event> many;
  for (int i = 0; i < 20; ++i) {
    many.push_back(
      {12345 - i, 100.0 - i, EventType::MRM,
       "a detail that is much longer than the overlay is " + std::string(80, 'w')});
  }
  for (const auto & events : {std::vector<Event>{}, many}) {
    QImage image(size.width() + 20, size.height() + 20, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    {
      QPainter painter(&image);
      drawEventLog(painter, events, style);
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

TEST_F(EventLogPainterTest, GrowsWithRowsAndFontSize)
{
  EventLogStyle style;
  const QSize six_rows = measureEventLog(style);
  style.rows = 8;
  const QSize eight_rows = measureEventLog(style);
  style.rows = 4;
  const QSize four_rows = measureEventLog(style);
  EXPECT_GT(eight_rows.height(), six_rows.height());
  // Each row adds the same height.
  EXPECT_EQ(eight_rows.height() - six_rows.height(), six_rows.height() - four_rows.height());

  style.rows = 6;
  style.font_size = 22;
  EXPECT_GT(measureEventLog(style).height(), six_rows.height());
  EXPECT_EQ(measureEventLog(style).width(), six_rows.width());
}

TEST_F(EventLogPainterTest, ColorsBadgeByType)
{
  const EventLogStyle style = styleAt(100.0);
  const QColor override_color = eventColor(EventType::OVERRIDE);
  const QColor mrm_color = eventColor(EventType::MRM);
  // An override, an MRM and the beginning of autonomous driving stand out, and the others share
  // a neutral color.
  const QColor operation_color = eventColor(EventType::OPERATION);
  EXPECT_NE(override_color, mrm_color);
  EXPECT_NE(operation_color, mrm_color);
  EXPECT_NE(operation_color, override_color);
  EXPECT_NE(operation_color, eventColor(EventType::PLANNER));
  EXPECT_GT(
    countColor(draw({{3, 100.0, EventType::OPERATION, "AUTO"}}, style), operation_color), 40);
  EXPECT_EQ(eventColor(EventType::PLANNER), eventColor(EventType::MODIFIER));
  EXPECT_EQ(eventColor(EventType::PLANNER), eventColor(EventType::OPTIMIZER));
  EXPECT_NE(eventColor(EventType::PLANNER), mrm_color);

  const QImage image = draw({{2, 100.0, EventType::OVERRIDE, "brake"}}, style);
  EXPECT_GT(countColor(image, override_color), 40);
  EXPECT_EQ(countColor(image, mrm_color), 0);
  EXPECT_GT(countColor(draw({{1, 100.0, EventType::MRM, "#03"}}, style), mrm_color), 40);
}

TEST_F(EventLogPainterTest, ShowsOnlyAsManyEventsAsRows)
{
  EventLogStyle style = styleAt(100.0);
  style.rows = 2;
  const QColor mrm_color = eventColor(EventType::MRM);
  const Event event{1, 100.0, EventType::MRM, "#03"};
  const int one = countColor(draw({event}, style), mrm_color);
  const int two = countColor(draw({event, event}, style), mrm_color);
  EXPECT_NEAR(two, 2 * one, one / 4);
  // A third event has no row.
  EXPECT_EQ(countColor(draw({event, event, event}, style), mrm_color), two);
}

TEST_F(EventLogPainterTest, DrawsOldEventsFainter)
{
  EventLogStyle style = styleAt(100.0);
  const QColor mrm_color = eventColor(EventType::MRM);
  const QImage recent = draw({{1, 95.0, EventType::MRM, "#03"}}, style);
  const QImage old = draw({{1, 80.0, EventType::MRM, "#03"}}, style);
  // The time of the event differs, and so does the strength of the row.
  EXPECT_GT(countColor(recent, mrm_color), 40);
  EXPECT_EQ(countColor(old, mrm_color), 0);

  // Without fading the old event is drawn in full.
  style.fade_after = 0.0;
  EXPECT_GT(countColor(draw({{1, 80.0, EventType::MRM, "#03"}}, style), mrm_color), 40);
  // An event exactly at the age is not old yet.
  style.fade_after = 20.0;
  EXPECT_GT(countColor(draw({{1, 80.0, EventType::MRM, "#03"}}, style), mrm_color), 40);
}

TEST_F(EventLogPainterTest, SaysThatThereAreNoEvents)
{
  const EventLogStyle style = styleAt(100.0);
  const QImage empty = draw({}, style);
  EXPECT_NE(draw({{1, 100.0, EventType::PLANNER, "A"}}, style), empty);
  // The backdrop alone is not all that is drawn.
  EventLogStyle without_backdrop = style;
  without_backdrop.background_alpha = 0.0;
  const QImage text_only = draw({}, without_backdrop);
  int drawn = 0;
  for (int y = 0; y < text_only.height(); ++y) {
    for (int x = 0; x < text_only.width(); ++x) {
      drawn += qAlpha(text_only.pixel(x, y)) > 0 ? 1 : 0;
    }
  }
  EXPECT_GT(drawn, 100);
}

TEST_F(EventLogPainterTest, DrawsDetailTypeAndNumber)
{
  const EventLogStyle style = styleAt(100.0);
  const QImage image = draw({{1, 100.0, EventType::PLANNER, "MLPlanner"}}, style);
  EXPECT_NE(draw({{1, 100.0, EventType::PLANNER, "SafetyPlanner"}}, style), image);
  EXPECT_NE(draw({{1, 100.0, EventType::MODIFIER, "MLPlanner"}}, style), image);
  EXPECT_NE(draw({{2, 100.0, EventType::PLANNER, "MLPlanner"}}, style), image);
  EXPECT_NE(draw({{1, 99.0, EventType::PLANNER, "MLPlanner"}}, style), image);
}

TEST_F(EventLogPainterTest, FormatsTimeOfDayWithTenths)
{
  EXPECT_EQ(timeText(0.0, true), "00:00:00.0");
  EXPECT_EQ(timeText(3661.7, true), "01:01:01.7");
  // Rounded to tenths, which carries into the seconds.
  EXPECT_EQ(timeText(3661.96, true), "01:01:02.0");
  EXPECT_EQ(timeText(86399.94, true), "23:59:59.9");
  // The time of day of a date.
  EXPECT_EQ(timeText(1700000000.25, true), "22:13:20.3");
}

}  // namespace autoware::event_log_overlay_rviz_plugin
