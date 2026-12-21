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
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

namespace
{
using autoware::planning_factor_overlay_rviz_plugin::Factor;
using autoware::planning_factor_overlay_rviz_plugin::isExcluded;
using autoware::planning_factor_overlay_rviz_plugin::mergeFactors;
using autoware::planning_factor_overlay_rviz_plugin::ModuleFactors;
using autoware::planning_factor_overlay_rviz_plugin::moduleName;
using autoware::planning_factor_overlay_rviz_plugin::removeFarFactors;
using autoware_internal_planning_msgs::msg::PlanningFactor;
using autoware_internal_planning_msgs::msg::PlanningFactorArray;

PlanningFactor planningFactor(
  const std::string & module, const uint16_t behavior, std::initializer_list<float> distances)
{
  PlanningFactor factor;
  factor.module = module;
  factor.behavior = behavior;
  for (const float distance : distances) {
    autoware_internal_planning_msgs::msg::ControlPoint point;
    point.distance = distance;
    factor.control_points.push_back(point);
  }
  return factor;
}

ModuleFactors message(
  std::initializer_list<PlanningFactor> factors, const std::string & name = "from_topic")
{
  auto result = std::make_shared<PlanningFactorArray>();
  result->factors = factors;
  return {name, result};
}
}  // namespace

TEST(PlanningFactor, ConvertsStopAndSlowDown)
{
  const auto factors = mergeFactors({message(
    {planningFactor("obstacle_stop", PlanningFactor::STOP, {18.25F}),
     planningFactor("crosswalk", PlanningFactor::SLOW_DOWN, {5.0F})})});
  ASSERT_EQ(factors.size(), 2U);
  // The nearest first.
  EXPECT_EQ(factors[0].module, "crosswalk");
  EXPECT_EQ(factors[0].kind, Factor::Kind::VELOCITY);
  EXPECT_EQ(factors[0].action, "slow down");
  EXPECT_FALSE(factors[0].is_active);
  EXPECT_EQ(factors[1].module, "obstacle_stop");
  EXPECT_EQ(factors[1].action, "stop");
  // A stop is drawn stronger than a slow down.
  EXPECT_TRUE(factors[1].is_active);
  EXPECT_FLOAT_EQ(factors[1].distance, 18.25);
  EXPECT_FLOAT_EQ(factors[1].end_distance, 18.25);
  EXPECT_EQ(factors[1].direction, Factor::Direction::NONE);
}

TEST(PlanningFactor, ConvertsShiftAndTurnToSection)
{
  auto with_detail = planningFactor("lane_change", PlanningFactor::SHIFT_LEFT, {75.0F, 90.0F});
  with_detail.detail = "to the left lane";
  const auto factors = mergeFactors({message(
    {with_detail, planningFactor("intersection", PlanningFactor::TURN_RIGHT, {-3.0F, 12.0F}),
     planningFactor("avoidance", PlanningFactor::SHIFT_RIGHT, {40.0F, 30.0F}),
     planningFactor("turn", PlanningFactor::TURN_LEFT, {50.0F})})});
  ASSERT_EQ(factors.size(), 4U);
  // The section that the vehicle is in begins behind it, so it is the nearest, and it is active.
  EXPECT_EQ(factors[0].module, "intersection");
  EXPECT_EQ(factors[0].kind, Factor::Kind::STEERING);
  EXPECT_EQ(factors[0].action, "turn");
  EXPECT_EQ(factors[0].direction, Factor::Direction::RIGHT);
  EXPECT_TRUE(factors[0].is_active);
  EXPECT_FLOAT_EQ(factors[0].distance, -3.0);
  EXPECT_FLOAT_EQ(factors[0].end_distance, 12.0);
  // The section begins at the nearer of its control points.
  EXPECT_EQ(factors[1].module, "avoidance");
  EXPECT_EQ(factors[1].action, "shift");
  EXPECT_EQ(factors[1].direction, Factor::Direction::RIGHT);
  EXPECT_FALSE(factors[1].is_active);
  EXPECT_FLOAT_EQ(factors[1].distance, 30.0);
  EXPECT_FLOAT_EQ(factors[1].end_distance, 40.0);
  // A single control point is a section without a length.
  EXPECT_EQ(factors[2].module, "turn");
  EXPECT_EQ(factors[2].direction, Factor::Direction::LEFT);
  EXPECT_FLOAT_EQ(factors[2].distance, 50.0);
  EXPECT_FLOAT_EQ(factors[2].end_distance, 50.0);
  EXPECT_EQ(factors[3].module, "lane_change");
  EXPECT_EQ(factors[3].direction, Factor::Direction::LEFT);
  EXPECT_EQ(factors[3].detail, "to the left lane");
}

TEST(PlanningFactor, MergesModulesByDistance)
{
  const auto factors = mergeFactors(
    {message({planningFactor("a", PlanningFactor::STOP, {42.0F})}), ModuleFactors{},
     message(
       {planningFactor("b", PlanningFactor::STOP, {18.0F}),
        planningFactor("c", PlanningFactor::STOP, {42.0F})}),
     message({})});
  ASSERT_EQ(factors.size(), 3U);
  EXPECT_EQ(factors[0].module, "b");
  // At the same distance the factors keep the order of the messages.
  EXPECT_EQ(factors[1].module, "a");
  EXPECT_EQ(factors[2].module, "c");
}

TEST(PlanningFactor, LeavesOutFactorsThatSayNothing)
{
  const auto factors = mergeFactors({message(
    {planningFactor("none", PlanningFactor::NONE, {1.0F}),
     planningFactor("unknown", PlanningFactor::UNKNOWN, {2.0F}),
     planningFactor("newer", 99, {3.0F}), planningFactor("stop", PlanningFactor::STOP, {4.0F})})});
  ASSERT_EQ(factors.size(), 1U);
  EXPECT_EQ(factors[0].module, "stop");
}

TEST(PlanningFactor, PutsFactorsWithoutDistanceLast)
{
  const auto factors = mergeFactors({message(
    {planningFactor("without_point", PlanningFactor::STOP, {}),
     planningFactor("shift_without_point", PlanningFactor::SHIFT_LEFT, {}),
     planningFactor("near", PlanningFactor::STOP, {5.0F})})});
  ASSERT_EQ(factors.size(), 3U);
  EXPECT_EQ(factors[0].module, "near");
  // Those without a control point keep their order.
  EXPECT_EQ(factors[1].module, "without_point");
  EXPECT_TRUE(std::isnan(factors[1].distance));
  EXPECT_EQ(factors[2].module, "shift_without_point");
  EXPECT_FALSE(factors[2].is_active);
}

TEST(PlanningFactor, CountsFactorsThatAreListedAlike)
{
  auto violation = planningFactor("trajectory_validator", PlanningFactor::STOP, {0.0F});
  violation.detail = "red_light_violation";
  auto collision = violation;
  collision.detail = "collision";
  auto nearly = violation;
  nearly.control_points.front().distance = 0.04F;
  auto farther = violation;
  farther.control_points.front().distance = 0.2F;
  const auto factors = mergeFactors(
    {message({violation, collision, nearly, violation, farther}),
     message({planningFactor("other", PlanningFactor::STOP, {0.0F})})});
  ASSERT_EQ(factors.size(), 4U);
  EXPECT_EQ(factors[0].detail, "red_light_violation");
  EXPECT_EQ(factors[0].count, 3);
  // Another detail, another module or another distance is another factor.
  EXPECT_EQ(factors[1].detail, "collision");
  EXPECT_EQ(factors[1].count, 1);
  EXPECT_EQ(factors[2].module, "other");
  EXPECT_EQ(factors[2].count, 1);
  EXPECT_FLOAT_EQ(factors[3].distance, 0.2);
  EXPECT_EQ(factors[3].count, 1);

  // So is another behavior, another direction or another end of the section.
  const auto different = mergeFactors({message(
    {planningFactor("m", PlanningFactor::STOP, {5.0F}),
     planningFactor("m", PlanningFactor::SLOW_DOWN, {5.0F}),
     planningFactor("m", PlanningFactor::SHIFT_LEFT, {5.0F, 9.0F}),
     planningFactor("m", PlanningFactor::SHIFT_RIGHT, {5.0F, 9.0F}),
     planningFactor("m", PlanningFactor::SHIFT_RIGHT, {5.0F, 12.0F}),
     planningFactor("m", PlanningFactor::SHIFT_RIGHT, {5.0F, 12.0F})})});
  ASSERT_EQ(different.size(), 5U);
  EXPECT_EQ(different[4].count, 2);

  // Factors without a distance are alike too.
  const auto without_point = mergeFactors({message(
    {planningFactor("m", PlanningFactor::STOP, {}), planningFactor("m", PlanningFactor::STOP, {}),
     planningFactor("m", PlanningFactor::STOP, {1.0F})})});
  ASSERT_EQ(without_point.size(), 2U);
  EXPECT_EQ(without_point[1].count, 2);
}

TEST(PlanningFactor, HasNoFactorsWithoutMessages)
{
  EXPECT_TRUE(mergeFactors({}).empty());
  EXPECT_TRUE(mergeFactors({ModuleFactors{}, message({})}).empty());
}

TEST(PlanningFactor, NamesFactorByTopicIfItHasNoModule)
{
  const auto factors = mergeFactors({message(
    {planningFactor("", PlanningFactor::STOP, {1.0F}),
     planningFactor("named", PlanningFactor::STOP, {2.0F})},
    "obstacle_stop")});
  ASSERT_EQ(factors.size(), 2U);
  EXPECT_EQ(factors[0].module, "obstacle_stop");
  EXPECT_EQ(factors[1].module, "named");
}

TEST(PlanningFactor, RemovesFactorsFartherThanMaxDistance)
{
  const auto all = mergeFactors({message(
    {planningFactor("near", PlanningFactor::STOP, {8.0F}),
     planningFactor("at_max", PlanningFactor::STOP, {100.0F}),
     planningFactor("far", PlanningFactor::STOP, {199.8F}),
     // A section is as far as its beginning.
     planningFactor("section_into_far", PlanningFactor::SHIFT_LEFT, {90.0F, 150.0F}),
     planningFactor("far_section", PlanningFactor::SHIFT_LEFT, {120.0F, 150.0F}),
     planningFactor("behind", PlanningFactor::TURN_LEFT, {-300.0F, 5.0F}),
     planningFactor("without_point", PlanningFactor::STOP, {})})});
  ASSERT_EQ(all.size(), 7U);

  auto factors = all;
  removeFarFactors(factors, 100.0);
  ASSERT_EQ(factors.size(), 5U);
  // The order stays.
  EXPECT_EQ(factors[0].module, "behind");
  EXPECT_EQ(factors[1].module, "near");
  EXPECT_EQ(factors[2].module, "section_into_far");
  EXPECT_EQ(factors[3].module, "at_max");
  // The distance of this one is not known, so it cannot be said to be far.
  EXPECT_EQ(factors[4].module, "without_point");

  factors = all;
  removeFarFactors(factors, 5.0);
  ASSERT_EQ(factors.size(), 2U);
  EXPECT_EQ(factors[0].module, "behind");
  EXPECT_EQ(factors[1].module, "without_point");

  // Without a maximum all stay.
  factors = all;
  removeFarFactors(factors, 0.0);
  EXPECT_EQ(factors.size(), 7U);
  removeFarFactors(factors, -1.0);
  EXPECT_EQ(factors.size(), 7U);
}

TEST(PlanningFactor, NamesModuleFromItsTopic)
{
  EXPECT_EQ(
    moduleName("/planning/planning_factors/modifier_obstacle_stop"), "modifier_obstacle_stop");
  EXPECT_EQ(moduleName("diffusion_planner"), "diffusion_planner");
  EXPECT_EQ(moduleName("/a/"), "");
}

TEST(PlanningFactor, ExcludesTopicsByWords)
{
  const std::string topic = "/planning/planning_factors/safety_planner_normal";
  EXPECT_FALSE(isExcluded(topic, ""));
  EXPECT_FALSE(isExcluded(topic, " , ,"));
  EXPECT_TRUE(isExcluded(topic, "safety_planner"));
  EXPECT_TRUE(isExcluded(topic, "validator, safety_planner"));
  EXPECT_TRUE(isExcluded(topic, "  normal  "));
  EXPECT_FALSE(isExcluded(topic, "validator,cautious"));
  EXPECT_FALSE(isExcluded("/planning/planning_factors/diffusion_planner", "safety_planner"));
}
