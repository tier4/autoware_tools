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
  EXPECT_TRUE(autonomous.remark.isEmpty());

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
  EXPECT_EQ(litOption(options, without_control), "AUTO");
  EXPECT_EQ(without_control.color, colors::warning);
  // The color tells it. There is nothing to report beside the state.
  EXPECT_TRUE(without_control.remark.isEmpty());
}

TEST(StateIndicator, LightsControlModeOfVehicle)
{
  using autoware_vehicle_msgs::msg::ControlModeReport;
  const auto & options = controlModeOptions();
  EXPECT_EQ(litOption(options, controlModeIndicator(ControlModeReport::AUTONOMOUS)), "AUTO");
  EXPECT_EQ(litOption(options, controlModeIndicator(ControlModeReport::MANUAL)), "MANUAL");
  // Autonomous in one direction only is an option of its own, in yellow.
  const auto steer_only = controlModeIndicator(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(litOption(options, steer_only), "STEER");
  EXPECT_EQ(steer_only.color, colors::pending);
  const auto velocity_only = controlModeIndicator(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY);
  EXPECT_EQ(litOption(options, velocity_only), "VEL");
  EXPECT_EQ(velocity_only.color, colors::pending);
  // A vehicle that is not ready is disengaged too, which the color tells apart.
  const auto disengaged = controlModeIndicator(ControlModeReport::DISENGAGED);
  const auto not_ready = controlModeIndicator(ControlModeReport::NOT_READY);
  EXPECT_EQ(litOption(options, disengaged), "DISENG");
  EXPECT_EQ(disengaged.color, colors::warning);
  EXPECT_EQ(litOption(options, not_ready), "DISENG");
  EXPECT_EQ(not_ready.color, colors::error);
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
  // A route that is being replaced is still set, in yellow.
  const auto changing = routeStateIndicator(RouteState::CHANGING);
  EXPECT_EQ(litOption(routeStateOptions(), changing), "SET");
  EXPECT_EQ(changing.color, colors::pending);
  EXPECT_EQ(
    litOption(
      localizationStateOptions(),
      localizationStateIndicator(LocalizationInitializationState::INITIALIZED)),
    "OK");
  EXPECT_EQ(motionStateIndicator(MotionState::STARTING).color, colors::pending);
}

TEST(StateIndicator, LightsStateAndBehaviorOfMrmInRowsOfTheirOwn)
{
  const auto & options = mrmStateOptions();
  const auto normal = mrmStateIndicator(MrmState::NORMAL);
  EXPECT_EQ(litOption(options, normal), "NORMAL");
  EXPECT_EQ(normal.color, colors::good);

  const auto operating = mrmStateIndicator(MrmState::MRM_OPERATING);
  EXPECT_EQ(litOption(options, operating), "OPER");
  EXPECT_EQ(operating.color, colors::error);

  const auto & behaviors = mrmBehaviorOptions();
  const auto none = mrmBehaviorIndicator(MrmState::NONE);
  EXPECT_EQ(litOption(behaviors, none), "NONE");
  EXPECT_EQ(none.color, colors::good);
  const auto emergency_stop = mrmBehaviorIndicator(MrmState::EMERGENCY_STOP);
  EXPECT_EQ(litOption(behaviors, emergency_stop), "E-STOP");
  EXPECT_EQ(emergency_stop.color, colors::error);
  EXPECT_EQ(litOption(behaviors, mrmBehaviorIndicator(MrmState::COMFORTABLE_STOP)), "C-STOP");
  EXPECT_EQ(litOption(behaviors, mrmBehaviorIndicator(MrmState::PULL_OVER)), "PULL");
}

TEST(StateIndicator, LightsNothingForValueThatIsNotKnown)
{
  // A value that a newer message definition may add.
  const auto indicator = routeStateIndicator(42);
  EXPECT_FALSE(indicator.active);
  // The value is remarked for the Status property, because the list has no place for it.
  EXPECT_TRUE(indicator.remark.contains("42"));
  EXPECT_TRUE(mrmBehaviorIndicator(42).remark.contains("42"));
  // A behavior that is not set is not a value that is not known.
  EXPECT_FALSE(mrmBehaviorIndicator(0).active);
  EXPECT_TRUE(mrmBehaviorIndicator(0).remark.isEmpty());

  // Before the first message there is nothing to remark.
  EXPECT_FALSE(noData().active);
  EXPECT_TRUE(noData().remark.isEmpty());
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
    check(mrmStateOptions(), mrmStateIndicator(value));
    check(mrmBehaviorOptions(), mrmBehaviorIndicator(value));
  }
}
