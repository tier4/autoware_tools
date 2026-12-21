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

#include "event_log.hpp"

#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace
{
using namespace autoware::event_log_overlay_rviz_plugin;  // NOLINT
using autoware_adapi_v1_msgs::msg::MrmState;
using autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories;

unique_identifier_msgs::msg::UUID uuid(const uint8_t id)
{
  unique_identifier_msgs::msg::UUID result;
  result.uuid.fill(id);
  return result;
}

void addGenerator(ScoredCandidateTrajectories & message, const uint8_t id, const std::string & name)
{
  autoware_internal_planning_msgs::msg::GeneratorInfo info;
  info.generator_id = uuid(id);
  info.generator_name.data = name;
  message.generator_info.push_back(info);
}

void addCandidate(ScoredCandidateTrajectories & message, const uint8_t id, const float score)
{
  autoware_internal_planning_msgs::msg::ScoredCandidateTrajectory scored;
  scored.candidate_trajectory.generator_id = uuid(id);
  scored.score = score;
  message.scored_candidate_trajectories.push_back(scored);
}
}  // namespace

TEST(EventLog, NumbersEventsAndReturnsLatestFirst)
{
  EventLog log;
  EXPECT_EQ(log.size(), 0U);
  EXPECT_TRUE(log.latest(10).empty());

  log.add(EventType::MRM, 10.0, "#03 comfortable_stop");
  log.add(EventType::OVERRIDE, 11.5, "brake");
  log.add(EventType::PLANNER, 12.0, "A \u2192 B");

  const auto events = log.latest(10);
  ASSERT_EQ(events.size(), 3U);
  EXPECT_EQ(events[0].number, 3);
  EXPECT_EQ(events[0].type, EventType::PLANNER);
  EXPECT_EQ(events[1].number, 2);
  EXPECT_EQ(events[1].detail, "brake");
  EXPECT_DOUBLE_EQ(events[1].stamp, 11.5);
  EXPECT_EQ(events[2].number, 1);

  // Only as many as asked for.
  ASSERT_EQ(log.latest(2).size(), 2U);
  EXPECT_EQ(log.latest(2)[1].number, 2);
}

TEST(EventLog, HidesTypesWithoutChangingNumbers)
{
  EventLog log;
  log.add(EventType::MRM, 1.0, "a");
  log.add(EventType::MODIFIER, 2.0, "b");
  log.add(EventType::OPTIMIZER, 3.0, "c");
  log.add(EventType::OVERRIDE, 4.0, "d");

  // The rows are filled with the events that are shown.
  const auto events = log.latest(2, {EventType::MODIFIER, EventType::OPTIMIZER});
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[0].number, 4);
  EXPECT_EQ(events[1].number, 1);
}

TEST(EventLog, DropsOldestBeyondCapacityAndRestartsWhenCleared)
{
  EventLog log(3);
  for (int i = 0; i < 5; ++i) {
    log.add(EventType::MRM, i, "event");
  }
  EXPECT_EQ(log.size(), 3U);
  const auto events = log.latest(10);
  ASSERT_EQ(events.size(), 3U);
  EXPECT_EQ(events.front().number, 5);
  EXPECT_EQ(events.back().number, 3);

  log.clear();
  EXPECT_EQ(log.size(), 0U);
  log.add(EventType::MRM, 9.0, "event");
  EXPECT_EQ(log.latest(1).front().number, 1);
}

TEST(EventLog, LabelsTypes)
{
  EXPECT_STREQ(eventTypeLabel(EventType::OVERRIDE), "OR");
  EXPECT_STREQ(eventTypeLabel(EventType::MRM), "MRM");
  EXPECT_STREQ(eventTypeLabel(EventType::OPERATION), "OP");
  EXPECT_STREQ(eventTypeLabel(EventType::PLANNER), "PLN");
  EXPECT_STREQ(eventTypeLabel(EventType::MODIFIER), "MOD");
  EXPECT_STREQ(eventTypeLabel(EventType::OPTIMIZER), "OPT");
}

TEST(OperationMode, DrivesAutonomouslyOnceTheChangeIsCompleted)
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  EXPECT_TRUE(isDrivingAutonomously(OperationModeState::AUTONOMOUS, true, false));
  // The mode is autonomous, but the driver has the control, e.g. after an override.
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::AUTONOMOUS, false, false));
  // The change to the mode is not completed yet.
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::AUTONOMOUS, true, true));
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::STOP, true, false));
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::LOCAL, true, false));
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::REMOTE, true, false));
  EXPECT_FALSE(isDrivingAutonomously(OperationModeState::UNKNOWN, true, false));

  // It is an event each time it begins: after an override, and again after the next one.
  RisingEdgeDetector detector;
  const auto begins = [&detector](const uint8_t mode, const bool control, const bool transition) {
    return !detector.update({isDrivingAutonomously(mode, control, transition)}).empty();
  };
  EXPECT_FALSE(begins(OperationModeState::AUTONOMOUS, false, false));
  EXPECT_FALSE(begins(OperationModeState::AUTONOMOUS, true, true));
  EXPECT_TRUE(begins(OperationModeState::AUTONOMOUS, true, false));
  EXPECT_FALSE(begins(OperationModeState::AUTONOMOUS, true, false));
  EXPECT_FALSE(begins(OperationModeState::AUTONOMOUS, false, false));
  EXPECT_TRUE(begins(OperationModeState::AUTONOMOUS, true, false));
  EXPECT_FALSE(begins(OperationModeState::STOP, true, false));
}

TEST(RisingEdgeDetector, ReturnsFlagsThatTurnOn)
{
  RisingEdgeDetector detector;
  // What is on from the beginning counts, so that it is logged when the display starts late.
  EXPECT_EQ(detector.update({false, true, false}), (std::vector<std::size_t>{1}));
  // A flag that stays on is not an event, and neither is one that turns off.
  EXPECT_TRUE(detector.update({false, true, false}).empty());
  EXPECT_TRUE(detector.update({false, false, false}).empty());
  EXPECT_EQ(detector.update({true, true, false}), (std::vector<std::size_t>{0, 1}));
  EXPECT_EQ(detector.update({true, true, true}), (std::vector<std::size_t>{2}));

  // After a reset what is on counts again.
  detector.reset();
  EXPECT_EQ(detector.update({true, false, true}), (std::vector<std::size_t>{0, 2}));
  // The number of flags may change, e.g. with another message type.
  EXPECT_EQ(detector.update({true, false, true, true}), (std::vector<std::size_t>{3}));
  EXPECT_TRUE(detector.update({true}).empty());
}

TEST(FlagLabel, NamesFlagByWhatItsFieldSays)
{
  EXPECT_EQ(flagLabel("brake_over_ride_status.data"), "brake");
  EXPECT_EQ(flagLabel("accel_over_ride_status.data"), "accel");
  EXPECT_EQ(flagLabel("steering_override_status"), "steering");
  EXPECT_EQ(flagLabel("report.brake_override"), "brake");
  EXPECT_EQ(flagLabel("is_enabled"), "is_enabled");
  EXPECT_EQ(flagLabel("emergency_status"), "emergency");
  // A field that says nothing has no name, e.g. that of a std_msgs/msg/Bool.
  EXPECT_EQ(flagLabel("data"), "");
  EXPECT_EQ(flagLabel(""), "");
  // What is left after the suffix is not empty.
  EXPECT_EQ(flagLabel("_status"), "_status");
}

TEST(MrmDetector, ReportsOperatingSucceededAndFailed)
{
  MrmDetector detector;
  // The normal state is not an event, also not the first one.
  EXPECT_FALSE(detector.update(MrmState::NORMAL, MrmState::NONE));
  const auto operating = detector.update(MrmState::MRM_OPERATING, MrmState::COMFORTABLE_STOP);
  ASSERT_TRUE(operating);
  EXPECT_EQ(operating->state, MrmState::MRM_OPERATING);
  EXPECT_EQ(operating->behavior, MrmState::COMFORTABLE_STOP);
  // The state is published again without a change.
  EXPECT_FALSE(detector.update(MrmState::MRM_OPERATING, MrmState::COMFORTABLE_STOP));
  // Another behavior of the operating MRM is an event.
  const auto escalated = detector.update(MrmState::MRM_OPERATING, MrmState::EMERGENCY_STOP);
  ASSERT_TRUE(escalated);
  EXPECT_EQ(escalated->behavior, MrmState::EMERGENCY_STOP);
  ASSERT_TRUE(detector.update(MrmState::MRM_SUCCEEDED, MrmState::EMERGENCY_STOP));
  EXPECT_FALSE(detector.update(MrmState::NORMAL, MrmState::NONE));
  ASSERT_TRUE(detector.update(MrmState::MRM_FAILED, MrmState::PULL_OVER));

  // An MRM that operates when the display starts is logged.
  detector.reset();
  EXPECT_TRUE(detector.update(MrmState::MRM_FAILED, MrmState::PULL_OVER));
  detector.reset();
  EXPECT_FALSE(detector.update(MrmState::UNKNOWN, 0));
}

TEST(MrmDetail, NumbersAndNamesBehavior)
{
  EXPECT_EQ(
    mrmDetail({MrmState::MRM_OPERATING, MrmState::COMFORTABLE_STOP}), "#03 comfortable_stop");
  EXPECT_EQ(mrmDetail({MrmState::MRM_OPERATING, MrmState::EMERGENCY_STOP}), "#02 emergency_stop");
  EXPECT_EQ(mrmDetail({MrmState::MRM_SUCCEEDED, MrmState::PULL_OVER}), "#04 pull_over succeeded");
  EXPECT_EQ(mrmDetail({MrmState::MRM_FAILED, MrmState::PULL_OVER}), "#04 pull_over failed");
  // A behavior that a vehicle adds has its number only, unless the AD API describes it.
  EXPECT_EQ(mrmDetail({MrmState::MRM_OPERATING, 11}), "#11");
  EXPECT_EQ(mrmDetail({MrmState::MRM_SUCCEEDED, 11}), "#11 succeeded");
  EXPECT_EQ(mrmDetail({MrmState::MRM_OPERATING, 123}), "#123");
  EXPECT_EQ(
    mrmDetail({MrmState::MRM_OPERATING, 11}, {{11, "in_lane_moderate_stop"}}),
    "#11 in_lane_moderate_stop");
  // The description of the AD API counts more than the name that is known here.
  EXPECT_EQ(mrmDetail({MrmState::MRM_FAILED, 3}, {{3, "soft_stop"}}), "#03 soft_stop failed");
}

TEST(GeneratorLabel, LeavesOutBatchNumber)
{
  EXPECT_EQ(generatorLabel("MLPlanner_batch_0"), "MLPlanner");
  EXPECT_EQ(generatorLabel("DiffusionPlanner_batch_12"), "DiffusionPlanner");
  EXPECT_EQ(generatorLabel("SafetyPlanner_Cautious"), "SafetyPlanner_Cautious");
  EXPECT_EQ(generatorLabel("MinimumRuleBasedPlanner_Go"), "MinimumRuleBasedPlanner_Go");
  // Only a number at the end is a batch number.
  EXPECT_EQ(generatorLabel("Planner_batch_"), "Planner_batch_");
  EXPECT_EQ(generatorLabel("Planner_batch_a1"), "Planner_batch_a1");
  EXPECT_EQ(generatorLabel("_batch_1"), "_batch_1");
  EXPECT_EQ(generatorLabel(""), "");
}

TEST(ActiveGeneratorName, NamesGeneratorOfHighestScore)
{
  ScoredCandidateTrajectories message;
  addGenerator(message, 1, "MLPlanner_batch_0");
  addGenerator(message, 2, "SafetyPlanner_Normal");
  addCandidate(message, 1, 0.25F);
  addCandidate(message, 2, 0.75F);
  addCandidate(message, 1, 0.75F);
  // Of equal scores the first one counts.
  EXPECT_EQ(activeGeneratorName(message), "SafetyPlanner_Normal");

  // Scores that are not a number are skipped.
  ScoredCandidateTrajectories with_nan;
  addGenerator(with_nan, 1, "first");
  addGenerator(with_nan, 2, "second");
  addCandidate(with_nan, 1, std::numeric_limits<float>::quiet_NaN());
  addCandidate(with_nan, 2, -1.0F);
  EXPECT_EQ(activeGeneratorName(with_nan), "second");

  // No candidate, e.g. when the validator rejects every trajectory.
  ScoredCandidateTrajectories without_candidates;
  addGenerator(without_candidates, 1, "first");
  EXPECT_FALSE(activeGeneratorName(without_candidates));
  // A candidate whose generator is not named.
  ScoredCandidateTrajectories unnamed;
  addCandidate(unnamed, 9, 0.5F);
  ASSERT_TRUE(activeGeneratorName(unnamed));
  EXPECT_TRUE(activeGeneratorName(unnamed)->empty());
}

TEST(PlannerDetector, ReportsSwitches)
{
  PlannerDetector detector;
  // The first planner is not a switch.
  EXPECT_FALSE(detector.update("MLPlanner"));
  EXPECT_FALSE(detector.update("MLPlanner"));
  EXPECT_EQ(detector.update("SafetyPlanner_Cautious"), "MLPlanner \u2192 SafetyPlanner_Cautious");
  // Without a planner there is no trajectory, which is told.
  EXPECT_EQ(detector.update(""), "SafetyPlanner_Cautious \u2192 none");
  EXPECT_FALSE(detector.update(""));
  EXPECT_EQ(detector.update("MLPlanner"), "none \u2192 MLPlanner");

  detector.reset();
  EXPECT_FALSE(detector.update("SafetyPlanner_Normal"));
}

TEST(ModifierLabel, NamesModifierFromItsTopic)
{
  EXPECT_EQ(modifierLabel("/planning/planning_factors/modifier_obstacle_stop"), "obstacle_stop");
  EXPECT_EQ(modifierLabel("/planning/planning_factors/stop_point_fixer"), "stop_point_fixer");
  EXPECT_EQ(modifierLabel("modifier_traffic_light_stop"), "traffic_light_stop");
  EXPECT_EQ(modifierLabel("/a/modifier_"), "modifier_");
}

TEST(PlanningBehaviorLabel, NamesBehaviorsThatSaySomething)
{
  using autoware_internal_planning_msgs::msg::PlanningFactor;
  EXPECT_EQ(planningBehaviorLabel(PlanningFactor::STOP), "stop");
  EXPECT_EQ(planningBehaviorLabel(PlanningFactor::SLOW_DOWN), "slow_down");
  EXPECT_EQ(planningBehaviorLabel(PlanningFactor::TURN_LEFT), "turn_left");
  EXPECT_EQ(planningBehaviorLabel(PlanningFactor::NONE), "");
  EXPECT_EQ(planningBehaviorLabel(PlanningFactor::UNKNOWN), "");
  EXPECT_EQ(planningBehaviorLabel(999), "");
}
