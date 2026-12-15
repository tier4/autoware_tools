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

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
StateText unknownValue(const int64_t value)
{
  return {QStringLiteral("UNKNOWN (%1)").arg(value), state_colors::unknown};
}
}  // namespace

StateText noData()
{
  return {QStringLiteral("-"), state_colors::unknown};
}

StateText operationModeText(
  const uint8_t mode, const bool is_in_transition, const bool is_autoware_control_enabled)
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;

  StateText result;
  switch (mode) {
    case OperationModeState::STOP:
      result = {QStringLiteral("STOP"), state_colors::neutral};
      break;
    case OperationModeState::AUTONOMOUS:
      result = {QStringLiteral("AUTONOMOUS"), state_colors::good};
      break;
    case OperationModeState::LOCAL:
      result = {QStringLiteral("LOCAL"), state_colors::info};
      break;
    case OperationModeState::REMOTE:
      result = {QStringLiteral("REMOTE"), state_colors::info};
      break;
    case OperationModeState::UNKNOWN:
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(mode);
  }

  // The mode is the one that Autoware would use. Without control of the vehicle, e.g. after the
  // driver took over, it is not in effect.
  if (!is_autoware_control_enabled) {
    return {result.text + QStringLiteral(" (no control)"), state_colors::warning};
  }
  if (is_in_transition) {
    return {QStringLiteral("-> ") + result.text, state_colors::pending};
  }
  return result;
}

StateText controlModeText(const uint8_t mode)
{
  using autoware_vehicle_msgs::msg::ControlModeReport;

  switch (mode) {
    case ControlModeReport::AUTONOMOUS:
      return {QStringLiteral("AUTONOMOUS"), state_colors::good};
    case ControlModeReport::AUTONOMOUS_STEER_ONLY:
      return {QStringLiteral("STEER ONLY"), state_colors::pending};
    case ControlModeReport::AUTONOMOUS_VELOCITY_ONLY:
      return {QStringLiteral("VELOCITY ONLY"), state_colors::pending};
    case ControlModeReport::MANUAL:
      return {QStringLiteral("MANUAL"), state_colors::neutral};
    case ControlModeReport::DISENGAGED:
      return {QStringLiteral("DISENGAGED"), state_colors::warning};
    case ControlModeReport::NOT_READY:
      return {QStringLiteral("NOT READY"), state_colors::warning};
    case ControlModeReport::NO_COMMAND:
      return {QStringLiteral("NO COMMAND"), state_colors::unknown};
    default:
      return unknownValue(mode);
  }
}

StateText drivingStateText(const int64_t state)
{
  // lane_event_classifier_msgs/msg/DrivingState. The package does not depend on it, so that it can
  // be built without lane_event_classifier, and the values are repeated here.
  switch (state) {
    case 0:  // UNDEFINED
      return {QStringLiteral("UNDEFINED"), state_colors::unknown};
    case 1:  // LANE_FOLLOWING
      return {QStringLiteral("LANE FOLLOWING"), state_colors::good};
    case 2:  // LANE_CHANGING
      return {QStringLiteral("LANE CHANGING"), state_colors::pending};
    case 3:  // ABORTING_LANE_CHANGE
      return {QStringLiteral("ABORTING LANE CHANGE"), state_colors::error};
    case 4:  // INTENTIONAL_LANE_CROSSING
      return {QStringLiteral("INTENTIONAL CROSSING"), state_colors::info};
    case 6:  // UNKNOWN
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(state);
  }
}

StateText routeStateText(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::RouteState;

  switch (state) {
    case RouteState::UNSET:
      return {QStringLiteral("UNSET"), state_colors::neutral};
    case RouteState::SET:
      return {QStringLiteral("SET"), state_colors::good};
    case RouteState::ARRIVED:
      return {QStringLiteral("ARRIVED"), state_colors::info};
    case RouteState::CHANGING:
      return {QStringLiteral("CHANGING"), state_colors::pending};
    case RouteState::UNKNOWN:
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(state);
  }
}

StateText localizationStateText(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::LocalizationInitializationState;

  switch (state) {
    case LocalizationInitializationState::UNINITIALIZED:
      return {QStringLiteral("UNINITIALIZED"), state_colors::warning};
    case LocalizationInitializationState::INITIALIZING:
      return {QStringLiteral("INITIALIZING"), state_colors::pending};
    case LocalizationInitializationState::INITIALIZED:
      return {QStringLiteral("INITIALIZED"), state_colors::good};
    case LocalizationInitializationState::UNKNOWN:
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(state);
  }
}

StateText motionStateText(const uint16_t state)
{
  using autoware_adapi_v1_msgs::msg::MotionState;

  switch (state) {
    case MotionState::STOPPED:
      return {QStringLiteral("STOPPED"), state_colors::neutral};
    case MotionState::STARTING:
      // The vehicle waits for the start to be accepted.
      return {QStringLiteral("STARTING"), state_colors::pending};
    case MotionState::MOVING:
      return {QStringLiteral("MOVING"), state_colors::good};
    case MotionState::UNKNOWN:
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(state);
  }
}

StateText mrmStateText(const uint16_t state, const uint16_t behavior)
{
  using autoware_adapi_v1_msgs::msg::MrmState;

  QString behavior_text;
  switch (behavior) {
    case MrmState::NONE:
      break;
    case MrmState::EMERGENCY_STOP:
      behavior_text = QStringLiteral("EMERGENCY STOP");
      break;
    case MrmState::COMFORTABLE_STOP:
      behavior_text = QStringLiteral("COMFORTABLE STOP");
      break;
    case MrmState::PULL_OVER:
      behavior_text = QStringLiteral("PULL OVER");
      break;
    default:
      behavior_text = QStringLiteral("BEHAVIOR %1").arg(behavior);
      break;
  }
  const auto with_behavior = [&behavior_text](const QString & text) {
    return behavior_text.isEmpty() ? text : text + QStringLiteral(": ") + behavior_text;
  };

  switch (state) {
    case MrmState::NORMAL:
      return {QStringLiteral("NORMAL"), state_colors::good};
    case MrmState::MRM_OPERATING:
      return {with_behavior(QStringLiteral("OPERATING")), state_colors::error};
    case MrmState::MRM_SUCCEEDED:
      return {with_behavior(QStringLiteral("SUCCEEDED")), state_colors::warning};
    case MrmState::MRM_FAILED:
      return {with_behavior(QStringLiteral("FAILED")), state_colors::error};
    case MrmState::UNKNOWN:
      return {QStringLiteral("UNKNOWN"), state_colors::unknown};
    default:
      return unknownValue(state);
  }
}

}  // namespace autoware::state_overlay_rviz_plugin
