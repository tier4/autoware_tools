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

#include "planning_factor.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

namespace
{
using autoware::planning_factor_overlay_rviz_plugin::Factor;
using autoware::planning_factor_overlay_rviz_plugin::mergeFactors;
using autoware_adapi_v1_msgs::msg::SteeringFactor;
using autoware_adapi_v1_msgs::msg::SteeringFactorArray;
using autoware_adapi_v1_msgs::msg::VelocityFactor;
using autoware_adapi_v1_msgs::msg::VelocityFactorArray;

VelocityFactor velocityFactor(
  const std::string & behavior, const float distance, const uint16_t status)
{
  VelocityFactor factor;
  factor.behavior = behavior;
  factor.distance = distance;
  factor.status = status;
  return factor;
}

SteeringFactor steeringFactor(
  const std::string & behavior, const float start, const float end, const uint16_t direction,
  const uint16_t status)
{
  SteeringFactor factor;
  factor.behavior = behavior;
  factor.distance = {start, end};
  factor.direction = direction;
  factor.status = status;
  return factor;
}
}  // namespace

TEST(PlanningFactor, ConvertsVelocityFactor)
{
  VelocityFactorArray velocity;
  velocity.factors.push_back(velocityFactor("traffic-signal", 18.25F, VelocityFactor::APPROACHING));
  velocity.factors.back().detail = "red";
  velocity.factors.push_back(velocityFactor("crosswalk", 0.0F, VelocityFactor::STOPPED));

  const auto factors = mergeFactors(&velocity, nullptr);
  ASSERT_EQ(factors.size(), 2U);
  // The nearest first.
  EXPECT_EQ(factors[0].behavior, "crosswalk");
  EXPECT_EQ(factors[0].kind, Factor::Kind::VELOCITY);
  EXPECT_TRUE(factors[0].is_active);
  EXPECT_EQ(factors[1].behavior, "traffic-signal");
  EXPECT_FALSE(factors[1].is_active);
  EXPECT_FLOAT_EQ(factors[1].distance, 18.25);
  EXPECT_FLOAT_EQ(factors[1].end_distance, 18.25);
  EXPECT_EQ(factors[1].direction, Factor::Direction::NONE);
  EXPECT_EQ(factors[1].detail, "red");
}

TEST(PlanningFactor, ConvertsSteeringFactor)
{
  SteeringFactorArray steering;
  steering.factors.push_back(
    steeringFactor("lane-change", 75.0F, 90.0F, SteeringFactor::LEFT, SteeringFactor::APPROACHING));
  steering.factors.push_back(
    steeringFactor("intersection", -3.0F, 12.0F, SteeringFactor::RIGHT, SteeringFactor::TURNING));
  steering.factors.push_back(
    steeringFactor("avoidance", 30.0F, 40.0F, SteeringFactor::STRAIGHT, SteeringFactor::UNKNOWN));
  steering.factors.push_back(steeringFactor("", 50.0F, 60.0F, 99, SteeringFactor::APPROACHING));

  const auto factors = mergeFactors(nullptr, &steering);
  ASSERT_EQ(factors.size(), 4U);
  // The section that the vehicle is in begins behind it, so it is the nearest.
  EXPECT_EQ(factors[0].behavior, "intersection");
  EXPECT_EQ(factors[0].kind, Factor::Kind::STEERING);
  EXPECT_TRUE(factors[0].is_active);
  EXPECT_EQ(factors[0].direction, Factor::Direction::RIGHT);
  EXPECT_FLOAT_EQ(factors[0].distance, -3.0);
  EXPECT_FLOAT_EQ(factors[0].end_distance, 12.0);
  EXPECT_EQ(factors[1].direction, Factor::Direction::STRAIGHT);
  EXPECT_FALSE(factors[1].is_active);
  // A direction that is not known is none.
  EXPECT_EQ(factors[2].direction, Factor::Direction::NONE);
  EXPECT_EQ(factors[3].direction, Factor::Direction::LEFT);
}

TEST(PlanningFactor, MergesBothKindsByDistance)
{
  VelocityFactorArray velocity;
  velocity.factors.push_back(velocityFactor("stop-sign", 42.0F, VelocityFactor::APPROACHING));
  velocity.factors.push_back(velocityFactor("traffic-signal", 18.0F, VelocityFactor::APPROACHING));
  SteeringFactorArray steering;
  steering.factors.push_back(
    steeringFactor("lane-change", 30.0F, 60.0F, SteeringFactor::LEFT, SteeringFactor::APPROACHING));
  steering.factors.push_back(steeringFactor(
    "intersection", 18.0F, 25.0F, SteeringFactor::RIGHT, SteeringFactor::APPROACHING));

  const auto factors = mergeFactors(&velocity, &steering);
  ASSERT_EQ(factors.size(), 4U);
  // At the same distance the velocity factor comes first.
  EXPECT_EQ(factors[0].behavior, "traffic-signal");
  EXPECT_EQ(factors[1].behavior, "intersection");
  EXPECT_EQ(factors[2].behavior, "lane-change");
  EXPECT_EQ(factors[3].behavior, "stop-sign");
}

TEST(PlanningFactor, PutsFactorsWithoutDistanceLast)
{
  VelocityFactorArray velocity;
  velocity.factors.push_back(velocityFactor(
    "unknown", std::numeric_limits<float>::quiet_NaN(), VelocityFactor::APPROACHING));
  velocity.factors.push_back(
    velocityFactor("far", std::numeric_limits<float>::infinity(), VelocityFactor::APPROACHING));
  velocity.factors.push_back(velocityFactor("near", 5.0F, VelocityFactor::APPROACHING));

  const auto factors = mergeFactors(&velocity, nullptr);
  ASSERT_EQ(factors.size(), 3U);
  EXPECT_EQ(factors[0].behavior, "near");
  // Those without a distance keep their order.
  EXPECT_EQ(factors[1].behavior, "unknown");
  EXPECT_TRUE(std::isnan(factors[1].distance));
  EXPECT_EQ(factors[2].behavior, "far");
}

TEST(PlanningFactor, HasNoFactorsWithoutMessages)
{
  EXPECT_TRUE(mergeFactors(nullptr, nullptr).empty());
  const VelocityFactorArray velocity;
  const SteeringFactorArray steering;
  EXPECT_TRUE(mergeFactors(&velocity, &steering).empty());
}
