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

#ifndef STATE_TEXT_HPP_
#define STATE_TEXT_HPP_

#include <QColor>
#include <QString>

#include <cstdint>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Text of a state and the color it is shown in.
struct StateText
{
  QString text;
  QColor color;
};

/// @brief Colors that say how a state is to be read. They stay visible on the dark backdrop.
namespace state_colors
{
/// Working as intended, e.g. driving autonomously.
const QColor good(102, 187, 106);
/// Normal, but not driving autonomously, e.g. stopped or manual.
const QColor neutral(224, 224, 224);
/// About to change, e.g. in a transition.
const QColor pending(255, 213, 79);
/// Needs attention, e.g. Autoware has no control of the vehicle.
const QColor warning(255, 167, 38);
/// Failure or emergency.
const QColor error(239, 83, 80);
/// Not known, e.g. no message received yet.
const QColor unknown(144, 144, 144);
/// Informational, e.g. arrived.
const QColor info(79, 195, 247);
}  // namespace state_colors

/// @brief Text shown before a message has been received.
StateText noData();

/// @param mode `autoware_adapi_v1_msgs/msg/OperationModeState` mode.
StateText operationModeText(uint8_t mode, bool is_in_transition, bool is_autoware_control_enabled);

/// @param mode `autoware_vehicle_msgs/msg/ControlModeReport` mode.
StateText controlModeText(uint8_t mode);

/// @param state `lane_event_classifier_msgs/msg/DrivingState` state.
StateText drivingStateText(int64_t state);

/// @param state `autoware_adapi_v1_msgs/msg/RouteState` state.
StateText routeStateText(uint16_t state);

/// @param state `autoware_adapi_v1_msgs/msg/LocalizationInitializationState` state.
StateText localizationStateText(uint16_t state);

/// @param state `autoware_adapi_v1_msgs/msg/MotionState` state.
StateText motionStateText(uint16_t state);

/// @param state, behavior `autoware_adapi_v1_msgs/msg/MrmState` state and behavior.
StateText mrmStateText(uint16_t state, uint16_t behavior);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // STATE_TEXT_HPP_
