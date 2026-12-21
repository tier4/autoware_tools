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

#include "trajectory_profile.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace
{
using autoware::line_graph_overlay_rviz_plugin::hasTimeFromStart;
using autoware::line_graph_overlay_rviz_plugin::ProfileAxis;
using autoware::line_graph_overlay_rviz_plugin::velocityProfile;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;

TrajectoryPoint point(const double time, const double x, const double y, const float velocity)
{
  TrajectoryPoint result;
  result.time_from_start.sec = static_cast<int32_t>(std::floor(time));
  result.time_from_start.nanosec =
    static_cast<uint32_t>(std::lround((time - std::floor(time)) * 1e9));
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.longitudinal_velocity_mps = velocity;
  return result;
}

/// @brief A trajectory that slows down to a stop, with a point every 0.1 s.
Trajectory slowingDown()
{
  Trajectory trajectory;
  double x = 100.0;
  for (int i = 1; i <= 80; ++i) {
    const float velocity = std::max(0.0F, 4.0F - 0.1F * static_cast<float>(i));
    x += velocity * 0.1;
    trajectory.points.push_back(point(0.1 * i, x, 50.0, velocity));
  }
  return trajectory;
}
}  // namespace

TEST(TrajectoryProfile, PlotsVelocityAgainstTimeFromStart)
{
  const auto profile = velocityProfile(slowingDown(), ProfileAxis::TIME, 1.0);
  ASSERT_EQ(profile.size(), 80U);
  EXPECT_NEAR(profile.front().x(), 0.1, 1e-9);
  EXPECT_NEAR(profile.front().y(), 3.9, 1e-6);
  EXPECT_NEAR(profile[19].x(), 2.0, 1e-9);
  EXPECT_NEAR(profile[19].y(), 2.0, 1e-6);
  EXPECT_NEAR(profile.back().x(), 8.0, 1e-9);
  EXPECT_NEAR(profile.back().y(), 0.0, 1e-6);
  // The velocity goes down gradually, one step with every point, until the stop.
  for (std::size_t i = 1; i < profile.size(); ++i) {
    EXPECT_GT(profile[i].x(), profile[i - 1].x());
    EXPECT_LE(profile[i].y(), profile[i - 1].y());
    EXPECT_GE(profile[i].y(), profile[i - 1].y() - 0.1 - 1e-6);
  }
}

TEST(TrajectoryProfile, PlotsVelocityAgainstDistanceAlongTrajectory)
{
  Trajectory trajectory;
  trajectory.points = {
    point(0.0, 10.0, 20.0, 5.0F), point(0.0, 13.0, 24.0, 4.0F), point(0.0, 13.0, 24.0, 3.0F),
    point(0.0, 13.0, 30.0, 2.0F)};
  const auto profile = velocityProfile(trajectory, ProfileAxis::DISTANCE, 1.0);
  ASSERT_EQ(profile.size(), 4U);
  EXPECT_DOUBLE_EQ(profile[0].x(), 0.0);
  EXPECT_DOUBLE_EQ(profile[1].x(), 5.0);
  // Two points at the same place, as where a trajectory stops, are both kept.
  EXPECT_DOUBLE_EQ(profile[2].x(), 5.0);
  EXPECT_DOUBLE_EQ(profile[3].x(), 11.0);
  EXPECT_DOUBLE_EQ(profile[0].y(), 5.0);
  EXPECT_DOUBLE_EQ(profile[3].y(), 2.0);
}

TEST(TrajectoryProfile, ScalesVelocity)
{
  const auto profile = velocityProfile(slowingDown(), ProfileAxis::TIME, 3.6);
  ASSERT_EQ(profile.size(), 80U);
  EXPECT_NEAR(profile.front().y(), 3.9 * 3.6, 1e-5);
  EXPECT_NEAR(profile.front().x(), 0.1, 1e-9);
}

TEST(TrajectoryProfile, KnowsWhetherPointsHaveTimeFromStart)
{
  EXPECT_TRUE(hasTimeFromStart(slowingDown()));

  // A planner that plans a path and a velocity along it leaves the time at zero.
  Trajectory without_time;
  without_time.points = {point(0.0, 0.0, 0.0, 5.0F), point(0.0, 1.0, 0.0, 5.0F)};
  EXPECT_FALSE(hasTimeFromStart(without_time));
  EXPECT_TRUE(velocityProfile(without_time, ProfileAxis::TIME, 1.0).empty());
  EXPECT_EQ(velocityProfile(without_time, ProfileAxis::DISTANCE, 1.0).size(), 2U);

  Trajectory single;
  single.points = {point(1.0, 0.0, 0.0, 5.0F)};
  EXPECT_FALSE(hasTimeFromStart(single));
  EXPECT_FALSE(hasTimeFromStart(Trajectory{}));
  EXPECT_TRUE(velocityProfile(Trajectory{}, ProfileAxis::TIME, 1.0).empty());
  EXPECT_TRUE(velocityProfile(Trajectory{}, ProfileAxis::DISTANCE, 1.0).empty());
}

TEST(TrajectoryProfile, LeavesOutPointThatIsBeforeTheOneInFrontOfIt)
{
  Trajectory trajectory;
  trajectory.points = {
    point(0.1, 0.0, 0.0, 1.0F), point(0.3, 1.0, 0.0, 2.0F), point(0.2, 2.0, 0.0, 3.0F),
    point(0.3, 3.0, 0.0, 4.0F), point(0.4, 4.0, 0.0, 5.0F)};
  const auto profile = velocityProfile(trajectory, ProfileAxis::TIME, 1.0);
  // The line has to go from left to right.
  ASSERT_EQ(profile.size(), 4U);
  EXPECT_DOUBLE_EQ(profile[1].y(), 2.0);
  EXPECT_DOUBLE_EQ(profile[2].y(), 4.0);
  EXPECT_DOUBLE_EQ(profile[3].y(), 5.0);
}

TEST(TrajectoryProfile, LeavesOutPointWhosePlaceIsNotFinite)
{
  Trajectory trajectory;
  trajectory.points = {
    point(0.0, 0.0, 0.0, 1.0F), point(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 2.0F),
    point(0.0, 3.0, 0.0, 3.0F)};
  const auto profile = velocityProfile(trajectory, ProfileAxis::DISTANCE, 1.0);
  ASSERT_EQ(profile.size(), 1U);
  EXPECT_DOUBLE_EQ(profile[0].y(), 1.0);
}
