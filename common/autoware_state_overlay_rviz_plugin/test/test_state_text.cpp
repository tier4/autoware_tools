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

#include "state_text.hpp"

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_adapi_v1_msgs/msg/motion_state.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>

#include <gtest/gtest.h>

namespace
{
namespace colors = autoware::state_overlay_rviz_plugin::state_colors;
using autoware::state_overlay_rviz_plugin::controlModeText;
using autoware::state_overlay_rviz_plugin::drivingStateText;
using autoware::state_overlay_rviz_plugin::localizationStateText;
using autoware::state_overlay_rviz_plugin::motionStateText;
using autoware::state_overlay_rviz_plugin::mrmStateText;
using autoware::state_overlay_rviz_plugin::operationModeText;
using autoware::state_overlay_rviz_plugin::routeStateText;
using autoware_adapi_v1_msgs::msg::MrmState;
using autoware_adapi_v1_msgs::msg::OperationModeState;
}  // namespace

TEST(StateText, ShowsOperationModeInEffect)
{
  const auto autonomous = operationModeText(OperationModeState::AUTONOMOUS, false, true);
  EXPECT_EQ(autonomous.text, "AUTONOMOUS");
  EXPECT_EQ(autonomous.color, colors::good);

  EXPECT_EQ(operationModeText(OperationModeState::STOP, false, true).text, "STOP");
  EXPECT_EQ(operationModeText(OperationModeState::LOCAL, false, true).text, "LOCAL");
  EXPECT_EQ(operationModeText(OperationModeState::REMOTE, false, true).text, "REMOTE");
}

TEST(StateText, MarksTransitionAndMissingControl)
{
  const auto in_transition = operationModeText(OperationModeState::AUTONOMOUS, true, true);
  EXPECT_EQ(in_transition.text, "-> AUTONOMOUS");
  EXPECT_EQ(in_transition.color, colors::pending);

  // Without control of the vehicle the mode is not in effect, which matters more than a transition.
  const auto without_control = operationModeText(OperationModeState::AUTONOMOUS, true, false);
  EXPECT_EQ(without_control.text, "AUTONOMOUS (no control)");
  EXPECT_EQ(without_control.color, colors::warning);
}

TEST(StateText, ShowsControlModeOfVehicle)
{
  using autoware_vehicle_msgs::msg::ControlModeReport;
  EXPECT_EQ(controlModeText(ControlModeReport::AUTONOMOUS).color, colors::good);
  EXPECT_EQ(controlModeText(ControlModeReport::MANUAL).text, "MANUAL");
  EXPECT_EQ(controlModeText(ControlModeReport::DISENGAGED).color, colors::warning);
  EXPECT_EQ(controlModeText(ControlModeReport::AUTONOMOUS_STEER_ONLY).text, "STEER ONLY");
}

TEST(StateText, ShowsDrivingState)
{
  EXPECT_EQ(drivingStateText(1).text, "LANE FOLLOWING");
  EXPECT_EQ(drivingStateText(2).text, "LANE CHANGING");
  EXPECT_EQ(drivingStateText(3).color, colors::error);
}

TEST(StateText, ShowsStatesOfAdApi)
{
  using autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  using autoware_adapi_v1_msgs::msg::MotionState;
  using autoware_adapi_v1_msgs::msg::RouteState;
  EXPECT_EQ(routeStateText(RouteState::SET).text, "SET");
  EXPECT_EQ(
    localizationStateText(LocalizationInitializationState::UNINITIALIZED).color, colors::warning);
  EXPECT_EQ(motionStateText(MotionState::STARTING).color, colors::pending);
}

TEST(StateText, ShowsBehaviorOfMrm)
{
  const auto normal = mrmStateText(MrmState::NORMAL, MrmState::NONE);
  EXPECT_EQ(normal.text, "NORMAL");
  EXPECT_EQ(normal.color, colors::good);

  const auto operating = mrmStateText(MrmState::MRM_OPERATING, MrmState::EMERGENCY_STOP);
  EXPECT_EQ(operating.text, "OPERATING: EMERGENCY STOP");
  EXPECT_EQ(operating.color, colors::error);
}

TEST(StateText, ShowsValueThatIsNotKnown)
{
  // A value that a newer message definition may add.
  const auto text = routeStateText(42);
  EXPECT_EQ(text.text, "UNKNOWN (42)");
  EXPECT_EQ(text.color, colors::unknown);
}
