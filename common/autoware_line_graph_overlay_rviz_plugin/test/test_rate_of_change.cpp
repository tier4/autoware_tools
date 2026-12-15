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

#include <cmath>
#include <limits>
#include <optional>

namespace
{
using autoware::line_graph_overlay_rviz_plugin::RateOfChange;

// A time like the one of a message stamp, where a double only resolves a fraction of a microsecond.
constexpr double start_time = 1.7e9;
}  // namespace

TEST(RateOfChange, NeedsTwoSamples)
{
  RateOfChange rate;

  EXPECT_FALSE(rate.update(start_time, 1.0, 0.0));
  EXPECT_TRUE(rate.update(start_time + 0.01, 1.0, 0.0));
}

TEST(RateOfChange, ReturnsSlopeOfRamp)
{
  // An acceleration that rises by 2 m/s^2 per second has a jerk of 2 m/s^3.
  for (const double window : {0.0, 0.2}) {
    RateOfChange rate;
    std::optional<double> latest;
    for (int i = 0; i < 100; ++i) {
      const double elapsed = 0.01 * i;
      latest = rate.update(start_time + elapsed, 5.0 + 2.0 * elapsed, window);
      if (latest) {
        EXPECT_NEAR(*latest, 2.0, 1e-3) << "window " << window << ", sample " << i;
      }
    }
    EXPECT_TRUE(latest);
  }
}

TEST(RateOfChange, UsesPreviousSampleWithoutWindow)
{
  RateOfChange rate;
  rate.update(start_time, 0.0, 0.0);
  rate.update(start_time + 1.0, 0.0, 0.0);

  // Only the step from the previous sample counts, not the samples before it.
  const auto latest = rate.update(start_time + 2.0, 3.0, 0.0);
  ASSERT_TRUE(latest);
  EXPECT_NEAR(*latest, 3.0, 1e-6);
}

TEST(RateOfChange, AveragesOverWindow)
{
  // The value alternates between 0 and 1 at 100 Hz, like a quantized or a noisy signal.
  const auto largest_rate = [](const double window) {
    RateOfChange rate;
    double largest = 0.0;
    for (int i = 0; i < 200; ++i) {
      const auto latest = rate.update(start_time + 0.01 * i, i % 2, window);
      // The window is not filled during the first samples.
      if (latest && i >= 100) {
        largest = std::max(largest, std::abs(*latest));
      }
    }
    return largest;
  };

  // Consecutive samples differ by 1 in 0.01 s.
  EXPECT_NEAR(largest_rate(0.0), 100.0, 1e-2);
  // Over 0.5 s the samples differ by at most 1.
  EXPECT_LT(largest_rate(0.5), 2.1);
}

TEST(RateOfChange, UsesOldestSampleUntilWindowIsFilled)
{
  RateOfChange rate;
  rate.update(start_time, 0.0, 10.0);
  rate.update(start_time + 1.0, 1.0, 10.0);

  // No sample is 10 s old yet, so the slope is taken from the first one.
  const auto latest = rate.update(start_time + 2.0, 4.0, 10.0);
  ASSERT_TRUE(latest);
  EXPECT_NEAR(*latest, 2.0, 1e-6);
}

TEST(RateOfChange, IgnoresSampleWithoutLaterTime)
{
  RateOfChange rate;
  rate.update(start_time, 0.0, 0.0);
  rate.update(start_time + 1.0, 1.0, 0.0);

  // The same stamp again would mean a division by zero.
  EXPECT_FALSE(rate.update(start_time + 1.0, 5.0, 0.0));

  // It did not replace the sample that it repeats.
  const auto latest = rate.update(start_time + 2.0, 3.0, 0.0);
  ASSERT_TRUE(latest);
  EXPECT_NEAR(*latest, 2.0, 1e-6);
}

TEST(RateOfChange, StartsOverWhenTimeGoesBack)
{
  RateOfChange rate;
  rate.update(start_time + 100.0, 50.0, 0.0);
  rate.update(start_time + 101.0, 51.0, 0.0);

  // A rosbag was restarted: the first sample after that has no rate.
  EXPECT_FALSE(rate.update(start_time, 0.0, 0.0));
  const auto latest = rate.update(start_time + 1.0, 2.0, 0.0);
  ASSERT_TRUE(latest);
  EXPECT_NEAR(*latest, 2.0, 1e-6);
}

TEST(RateOfChange, StartsOverAfterMissingValue)
{
  RateOfChange rate;
  rate.update(start_time, 0.0, 0.0);
  rate.update(start_time + 1.0, 1.0, 0.0);

  EXPECT_FALSE(rate.update(start_time + 2.0, std::numeric_limits<double>::quiet_NaN(), 0.0));
  // The value before the interruption is not used.
  EXPECT_FALSE(rate.update(start_time + 3.0, 100.0, 0.0));
  const auto latest = rate.update(start_time + 4.0, 101.0, 0.0);
  ASSERT_TRUE(latest);
  EXPECT_NEAR(*latest, 1.0, 1e-6);
}
