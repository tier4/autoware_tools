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

#include "rate_of_change.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace
{
using autoware::line_graph_overlay_rviz_plugin::RateOfChange;

// A time like the one of a message stamp, where a double only resolves a fraction of a microsecond.
constexpr double start_stamp = 1.7e9;
constexpr double period = 0.01;  // 100 Hz

/// @brief Feeds samples of `value(elapsed)` at 100 Hz and collects the rates. The time that is
/// given with each sample is its elapsed time, so the time of a rate tells the sample it belongs
/// to.
template <class Function>
std::vector<RateOfChange::Point> rates(
  const Function & value, const int sample_count, const double window)
{
  RateOfChange rate_of_change;
  std::vector<RateOfChange::Point> points;
  for (int i = 0; i < sample_count; ++i) {
    const double elapsed = period * i;
    if (
      const auto point =
        rate_of_change.update(start_stamp + elapsed, value(elapsed), elapsed, window)) {
      points.push_back(*point);
    }
  }
  return points;
}
}  // namespace

TEST(RateOfChange, TakesRateAtPreviousSampleFromItsNeighbors)
{
  RateOfChange rate;

  EXPECT_FALSE(rate.update(start_stamp, 0.0, 0.0, 0.0));
  EXPECT_FALSE(rate.update(start_stamp + 1.0, 1.0, 1.0, 0.0));
  // The rate at the second sample is the slope from the first to the third one.
  const auto point = rate.update(start_stamp + 2.0, 5.0, 2.0, 0.0);
  ASSERT_TRUE(point);
  EXPECT_DOUBLE_EQ(point->time, 1.0);
  EXPECT_NEAR(point->rate, 2.5, 1e-6);
}

TEST(RateOfChange, ReturnsSlopeOfRamp)
{
  // An acceleration that rises by 2 m/s^2 per second has a jerk of 2 m/s^3.
  for (const double window : {0.0, 0.2}) {
    const auto points = rates([](const double t) { return 5.0 + 2.0 * t; }, 100, window);
    ASSERT_FALSE(points.empty()) << "window " << window;
    for (const auto & point : points) {
      EXPECT_NEAR(point.rate, 2.0, 1e-3) << "window " << window << ", time " << point.time;
    }
  }
}

TEST(RateOfChange, LagsBehindByHalfWindow)
{
  // 1 s of samples. With a window of 0.2 s the last rate is the one of the sample 0.1 s before the
  // last sample, and the first one is the one of the sample 0.1 s after the first sample.
  const auto points = rates([](const double t) { return t; }, 101, 0.2);

  ASSERT_FALSE(points.empty());
  EXPECT_NEAR(points.front().time, 0.1, 1e-9);
  EXPECT_NEAR(points.back().time, 0.9, 1e-9);
  // A rate for every sample in between.
  EXPECT_EQ(points.size(), 81U);
}

TEST(RateOfChange, IsNotShiftedInTime)
{
  // The rate of a sine is a cosine. The slope between the newest sample and the one 0.2 s earlier
  // would be the cosine of 0.1 s earlier, which is off by about 0.1 * 2 * pi for a period of 1 s.
  const double omega = 2.0 * M_PI;
  const auto points = rates([omega](const double t) { return std::sin(omega * t); }, 300, 0.2);

  ASSERT_FALSE(points.empty());
  for (const auto & point : points) {
    // The central difference over 0.2 s slightly underestimates the amplitude of the cosine. The
    // tolerance covers the resolution of a stamp of the size of `start_stamp`.
    const double expected =
      omega * std::cos(omega * point.time) * std::sin(omega * 0.1) / (omega * 0.1);
    EXPECT_NEAR(point.rate, expected, 1e-4) << "time " << point.time;
  }
}

TEST(RateOfChange, AveragesOverWindow)
{
  // A ramp with a rate of 1 per second and noise of up to 0.05 in each sample.
  const auto noisy_ramp = [](const double t) {
    const double sample = std::round(t / period);
    return t + 0.05 * std::sin(12.9898 * sample * sample);
  };
  const auto largest_error = [&noisy_ramp](const double window) {
    double largest = 0.0;
    for (const auto & point : rates(noisy_ramp, 300, window)) {
      largest = std::max(largest, std::abs(point.rate - 1.0));
    }
    return largest;
  };

  // Between the neighbors of a sample, 0.02 s apart, the noise changes the rate by up to 5.
  EXPECT_GT(largest_error(0.0), 1.0);
  // Over 0.5 s it changes the rate by up to 0.2.
  EXPECT_LT(largest_error(0.5), 0.21);
}

TEST(RateOfChange, IgnoresSampleWithoutLaterStamp)
{
  RateOfChange rate;
  rate.update(start_stamp, 0.0, 0.0, 0.0);
  rate.update(start_stamp + 1.0, 1.0, 1.0, 0.0);

  // The same stamp again would mean a division by zero.
  EXPECT_FALSE(rate.update(start_stamp + 1.0, 5.0, 1.5, 0.0));

  // It did not replace the sample that it repeats.
  const auto point = rate.update(start_stamp + 2.0, 4.0, 2.0, 0.0);
  ASSERT_TRUE(point);
  EXPECT_DOUBLE_EQ(point->time, 1.0);
  EXPECT_NEAR(point->rate, 2.0, 1e-6);
}

TEST(RateOfChange, StartsOverWhenStampGoesBack)
{
  RateOfChange rate;
  rate.update(start_stamp + 100.0, 50.0, 100.0, 0.0);
  rate.update(start_stamp + 101.0, 51.0, 101.0, 0.0);

  // A rosbag was restarted: the samples before do not count.
  EXPECT_FALSE(rate.update(start_stamp, 0.0, 0.0, 0.0));
  EXPECT_FALSE(rate.update(start_stamp + 1.0, 1.0, 1.0, 0.0));
  const auto point = rate.update(start_stamp + 2.0, 4.0, 2.0, 0.0);
  ASSERT_TRUE(point);
  EXPECT_NEAR(point->rate, 2.0, 1e-6);
}

TEST(RateOfChange, StartsOverAfterMissingValue)
{
  RateOfChange rate;
  rate.update(start_stamp, 0.0, 0.0, 0.0);
  rate.update(start_stamp + 1.0, 1.0, 1.0, 0.0);

  EXPECT_FALSE(rate.update(start_stamp + 2.0, std::numeric_limits<double>::quiet_NaN(), 2.0, 0.0));
  // The values before the interruption are not used.
  EXPECT_FALSE(rate.update(start_stamp + 3.0, 100.0, 3.0, 0.0));
  EXPECT_FALSE(rate.update(start_stamp + 4.0, 101.0, 4.0, 0.0));
  const auto point = rate.update(start_stamp + 5.0, 103.0, 5.0, 0.0);
  ASSERT_TRUE(point);
  EXPECT_NEAR(point->rate, 1.5, 1e-6);
}
