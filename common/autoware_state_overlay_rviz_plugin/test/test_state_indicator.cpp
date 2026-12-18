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
#include "state_indicator.hpp"

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_adapi_v1_msgs/msg/motion_state.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>

#include <gtest/gtest.h>

#include <optional>

namespace
{
namespace colors = autoware::state_overlay_rviz_plugin::state_colors;
using autoware::state_overlay_rviz_plugin::Indicator;
using autoware_adapi_v1_msgs::msg::MrmState;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using namespace autoware::state_overlay_rviz_plugin;  // NOLINT

/// @brief Text of the lit option, or an empty string if nothing is lit.
QString litOption(const QStringList & options, const Indicator & indicator)
{
  return indicator.active ? options.at(*indicator.active) : QString();
}
}  // namespace

TEST(StateIndicator, LightsOperationMode)
{
  const auto & options = operationModeOptions();
  const auto autonomous = operationModeIndicator(OperationModeState::AUTONOMOUS, false, true);
  EXPECT_EQ(litOption(options, autonomous), "AUTO");
  EXPECT_EQ(autonomous.color, colors::good);
  EXPECT_TRUE(autonomous.note.isEmpty());

  EXPECT_EQ(
    litOption(options, operationModeIndicator(OperationModeState::STOP, false, true)), "STOP");
  EXPECT_EQ(
    litOption(options, operationModeIndicator(OperationModeState::REMOTE, false, true)), "REMOTE");
}

TEST(StateIndicator, MarksTransitionAndMissingControl)
{
  const auto & options = operationModeOptions();
  // The target of the transition is lit, in yellow.
  const auto in_transition = operationModeIndicator(OperationModeState::AUTONOMOUS, true, true);
  EXPECT_EQ(litOption(options, in_transition), "AUTO");
  EXPECT_EQ(in_transition.color, colors::pending);

  // Without control of the vehicle the mode is not in effect, which matters more than a transition.
  const auto without_control = operationModeIndicator(OperationModeState::AUTONOMOUS, true, false);
  EXPECT_EQ(without_control.color, colors::warning);
  EXPECT_EQ(without_control.note, "NO CTRL");
}

TEST(StateIndicator, LightsControlModeOfVehicle)
{
  using autoware_vehicle_msgs::msg::ControlModeReport;
  const auto & options = controlModeOptions();
  EXPECT_EQ(litOption(options, controlModeIndicator(ControlModeReport::AUTONOMOUS)), "AUTO");
  EXPECT_EQ(litOption(options, controlModeIndicator(ControlModeReport::MANUAL)), "MANUAL");
  EXPECT_EQ(controlModeIndicator(ControlModeReport::DISENGAGED).color, colors::warning);
  // Autonomous in one direction only: AUTO in yellow, with a note.
  const auto steer_only = controlModeIndicator(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(litOption(options, steer_only), "AUTO");
  EXPECT_EQ(steer_only.color, colors::pending);
  EXPECT_EQ(steer_only.note, "STEER");
  EXPECT_FALSE(controlModeIndicator(ControlModeReport::NO_COMMAND).active);
}

TEST(StateIndicator, LightsDrivingState)
{
  const auto & options = drivingStateOptions();
  EXPECT_EQ(litOption(options, drivingStateIndicator(1)), "FOLLOW");
  EXPECT_EQ(litOption(options, drivingStateIndicator(2)), "CHANGE");
  EXPECT_EQ(drivingStateIndicator(3).color, colors::error);
  EXPECT_FALSE(drivingStateIndicator(0).active);
}

TEST(StateIndicator, LightsStatesOfAdApi)
{
  using autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  using autoware_adapi_v1_msgs::msg::MotionState;
  using autoware_adapi_v1_msgs::msg::RouteState;
  EXPECT_EQ(litOption(routeStateOptions(), routeStateIndicator(RouteState::SET)), "SET");
  EXPECT_EQ(
    litOption(
      localizationStateOptions(),
      localizationStateIndicator(LocalizationInitializationState::INITIALIZED)),
    "OK");
  EXPECT_EQ(motionStateIndicator(MotionState::STARTING).color, colors::pending);
}

TEST(StateIndicator, NotesBehaviorOfMrm)
{
  const auto & options = mrmStateOptions();
  const auto normal = mrmStateIndicator(MrmState::NORMAL, MrmState::NONE);
  EXPECT_EQ(litOption(options, normal), "NORMAL");
  EXPECT_EQ(normal.color, colors::good);
  EXPECT_TRUE(normal.note.isEmpty());

  const auto operating = mrmStateIndicator(MrmState::MRM_OPERATING, MrmState::EMERGENCY_STOP);
  EXPECT_EQ(litOption(options, operating), "OPER");
  EXPECT_EQ(operating.color, colors::error);
  EXPECT_EQ(operating.note, "E-STOP");
}

TEST(StateIndicator, LightsNothingForValueThatIsNotKnown)
{
  // A value that a newer message definition may add.
  const auto indicator = routeStateIndicator(42);
  EXPECT_FALSE(indicator.active);
  EXPECT_EQ(indicator.note, "? 42");

  EXPECT_FALSE(noData().active);
  EXPECT_TRUE(noData().note.isEmpty());
}

TEST(StateIndicator, IndexesOnlyExistingOptions)
{
  // Every value that lights an option lights one of the options of its row.
  for (int value = 0; value < 300; ++value) {
    const auto check = [value](const QStringList & options, const Indicator & indicator) {
      if (indicator.active) {
        EXPECT_GE(*indicator.active, 0) << value;
        EXPECT_LT(*indicator.active, options.size()) << value;
      }
    };
    for (const bool flag : {false, true}) {
      check(operationModeOptions(), operationModeIndicator(value, flag, !flag));
    }
    check(controlModeOptions(), controlModeIndicator(value));
    check(drivingStateOptions(), drivingStateIndicator(value));
    check(routeStateOptions(), routeStateIndicator(value));
    check(localizationStateOptions(), localizationStateIndicator(value));
    check(motionStateOptions(), motionStateIndicator(value));
    check(mrmStateOptions(), mrmStateIndicator(value, MrmState::EMERGENCY_STOP));
  }
}
