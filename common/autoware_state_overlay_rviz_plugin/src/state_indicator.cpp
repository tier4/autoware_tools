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

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
/// @brief A value that is not one of the known ones, e.g. one that a newer message adds: nothing
/// is lit, and the value is remarked.
Indicator unknownValue(const int64_t value)
{
  return {
    std::nullopt, state_colors::unknown,
    QStringLiteral("The value %1 is not known to this display.").arg(value)};
}

/// @brief The value says that the state is not known: nothing is lit.
Indicator notKnown()
{
  return {std::nullopt, state_colors::unknown, {}};
}
}  // namespace

Indicator noData()
{
  return notKnown();
}

const QStringList & operationModeOptions()
{
  static const QStringList options = {"STOP", "AUTO", "LOCAL", "REMOTE"};
  return options;
}

const QStringList & controlModeOptions()
{
  static const QStringList options = {"AUTO", "STEER", "VEL", "MANUAL", "DISENG"};
  return options;
}

const QStringList & drivingStateOptions()
{
  static const QStringList options = {"FOLLOW", "CHANGE", "ABORT", "CROSS"};
  return options;
}

const QStringList & routeStateOptions()
{
  static const QStringList options = {"UNSET", "SET", "ARRIVED"};
  return options;
}

const QStringList & localizationStateOptions()
{
  static const QStringList options = {"UNINIT", "INIT..", "OK"};
  return options;
}

const QStringList & motionStateOptions()
{
  static const QStringList options = {"STOP", "START", "MOVE"};
  return options;
}

const QStringList & mrmStateOptions()
{
  static const QStringList options = {"NORMAL", "OPER", "DONE", "FAIL"};
  return options;
}

const QStringList & mrmBehaviorOptions()
{
  static const QStringList options = {"NONE", "E-STOP", "C-STOP", "PULL"};
  return options;
}

Indicator operationModeIndicator(
  const uint8_t mode, const bool is_in_transition, const bool is_autoware_control_enabled)
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;

  Indicator result;
  switch (mode) {
    case OperationModeState::STOP:
      result = {0, state_colors::neutral, {}};
      break;
    case OperationModeState::AUTONOMOUS:
      result = {1, state_colors::good, {}};
      break;
    case OperationModeState::LOCAL:
      result = {2, state_colors::info, {}};
      break;
    case OperationModeState::REMOTE:
      result = {3, state_colors::info, {}};
      break;
    case OperationModeState::UNKNOWN:
      return notKnown();
    default:
      return unknownValue(mode);
  }

  // The mode is the one that Autoware would use. Without control of the vehicle, e.g. after the
  // driver took over, it is not in effect, which matters more than a transition.
  if (!is_autoware_control_enabled) {
    result.color = state_colors::warning;
  } else if (is_in_transition) {
    // The lit option is the mode that the transition leads to.
    result.color = state_colors::pending;
  }
  return result;
}

Indicator controlModeIndicator(const uint8_t mode)
{
  using autoware_vehicle_msgs::msg::ControlModeReport;

  switch (mode) {
    case ControlModeReport::AUTONOMOUS:
      return {0, state_colors::good, {}};
    // Autonomous in one direction only: the steering, or the velocity.
    case ControlModeReport::AUTONOMOUS_STEER_ONLY:
      return {1, state_colors::pending, {}};
    case ControlModeReport::AUTONOMOUS_VELOCITY_ONLY:
      return {2, state_colors::pending, {}};
    case ControlModeReport::MANUAL:
      return {3, state_colors::neutral, {}};
    case ControlModeReport::DISENGAGED:
      return {4, state_colors::warning, {}};
    // The vehicle is not ready to be controlled, which is worse than being disengaged.
    case ControlModeReport::NOT_READY:
      return {4, state_colors::error, {}};
    case ControlModeReport::NO_COMMAND:
      return notKnown();
    default:
      return unknownValue(mode);
  }
}

Indicator drivingStateIndicator(const int64_t state)
{
  // lane_event_classifier_msgs/msg/DrivingState. The package does not depend on it, so that it can
  // be built without lane_event_classifier, and the values are repeated here.
  switch (state) {
    case 1:  // LANE_FOLLOWING
      return {0, state_colors::good, {}};
    case 2:  // LANE_CHANGING
      return {1, state_colors::pending, {}};
    case 3:  // ABORTING_LANE_CHANGE
      return {2, state_colors::error, {}};
    case 4:  // INTENTIONAL_LANE_CROSSING
      return {3, state_colors::info, {}};
    case 0:  // UNDEFINED
    case 6:  // UNKNOWN
      return notKnown();
    default:
      return unknownValue(state);
  }
}

Indicator routeStateIndicator(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::RouteState;

  switch (state) {
    case RouteState::UNSET:
      return {0, state_colors::neutral, {}};
    case RouteState::SET:
      return {1, state_colors::good, {}};
    case RouteState::ARRIVED:
      return {2, state_colors::info, {}};
    case RouteState::CHANGING:
      // A route is set and is being replaced.
      return {1, state_colors::pending, {}};
    case RouteState::UNKNOWN:
      return notKnown();
    default:
      return unknownValue(state);
  }
}

Indicator localizationStateIndicator(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::LocalizationInitializationState;

  switch (state) {
    case LocalizationInitializationState::UNINITIALIZED:
      return {0, state_colors::warning, {}};
    case LocalizationInitializationState::INITIALIZING:
      return {1, state_colors::pending, {}};
    case LocalizationInitializationState::INITIALIZED:
      return {2, state_colors::good, {}};
    case LocalizationInitializationState::UNKNOWN:
      return notKnown();
    default:
      return unknownValue(state);
  }
}

Indicator motionStateIndicator(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::MotionState;

  switch (state) {
    case MotionState::STOPPED:
      return {0, state_colors::neutral, {}};
    case MotionState::STARTING:
      // The vehicle waits for the start to be accepted.
      return {1, state_colors::pending, {}};
    case MotionState::MOVING:
      return {2, state_colors::good, {}};
    case MotionState::UNKNOWN:
      return notKnown();
    default:
      return unknownValue(state);
  }
}

Indicator mrmStateIndicator(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::MrmState;

  switch (state) {
    case MrmState::NORMAL:
      return {0, state_colors::good, {}};
    case MrmState::MRM_OPERATING:
      return {1, state_colors::error, {}};
    case MrmState::MRM_SUCCEEDED:
      return {2, state_colors::warning, {}};
    case MrmState::MRM_FAILED:
      return {3, state_colors::error, {}};
    case MrmState::UNKNOWN:
      return notKnown();
    default:
      return unknownValue(state);
  }
}

Indicator mrmBehaviorIndicator(const uint16_t behavior)
{
  using autoware_adapi_v1_msgs::msg::MrmState;

  switch (behavior) {
    // The behaviors start at 1. 0 is what a publisher leaves behind if it does not set one.
    case 0:
      return notKnown();
    case MrmState::NONE:
      return {0, state_colors::good, {}};
    case MrmState::EMERGENCY_STOP:
      return {1, state_colors::error, {}};
    case MrmState::COMFORTABLE_STOP:
      return {2, state_colors::warning, {}};
    case MrmState::PULL_OVER:
      return {3, state_colors::warning, {}};
    default:
      return unknownValue(behavior);
  }
}

}  // namespace autoware::state_overlay_rviz_plugin
