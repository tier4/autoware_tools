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

#ifndef STATE_INDICATOR_HPP_
#define STATE_INDICATOR_HPP_

#include <QColor>
#include <QString>
#include <QStringList>

#include <cstdint>
#include <optional>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Which of the options of a row is lit, like a radio button.
///
/// The options of a row are fixed, so the list keeps its size whatever the states are.
struct Indicator
{
  /// Index of the lit option, or std::nullopt if none applies, e.g. before the first message.
  std::optional<int> active;
  /// Color of the lit option, which tells how to read it.
  QColor color;
  /// Why nothing is lit although there is a state, e.g. a value that this display does not know.
  /// It is for the Status property of the display, and it is not drawn in the list, where the
  /// name of a row is always that of its state. Usually empty.
  QString remark;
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

/// @brief Indicator before a message has been received: nothing is lit.
Indicator noData();

/// @brief Options of the rows, in the order in which they are shown.
const QStringList & operationModeOptions();
const QStringList & controlModeOptions();
const QStringList & drivingStateOptions();
const QStringList & routeStateOptions();
const QStringList & localizationStateOptions();
const QStringList & motionStateOptions();
const QStringList & mrmStateOptions();
const QStringList & mrmBehaviorOptions();

/// @param mode `autoware_adapi_v1_msgs/msg/OperationModeState` mode.
Indicator operationModeIndicator(
  uint8_t mode, bool is_in_transition, bool is_autoware_control_enabled);

/// @param mode `autoware_vehicle_msgs/msg/ControlModeReport` mode.
Indicator controlModeIndicator(uint8_t mode);

/// @param state `lane_event_classifier_msgs/msg/DrivingState` state.
Indicator drivingStateIndicator(int64_t state);

/// @param state `autoware_adapi_v1_msgs/msg/RouteState` state.
Indicator routeStateIndicator(uint16_t state);

/// @param state `autoware_adapi_v1_msgs/msg/LocalizationInitializationState` state.
Indicator localizationStateIndicator(uint16_t state);

/// @param state `autoware_adapi_v1_msgs/msg/MotionState` state.
Indicator motionStateIndicator(uint16_t state);

/// @param state `autoware_adapi_v1_msgs/msg/MrmState` state.
Indicator mrmStateIndicator(uint16_t state);

/// @param behavior `autoware_adapi_v1_msgs/msg/MrmState` behavior.
Indicator mrmBehaviorIndicator(uint16_t behavior);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // STATE_INDICATOR_HPP_
