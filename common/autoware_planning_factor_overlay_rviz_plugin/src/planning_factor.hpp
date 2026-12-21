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

#ifndef PLANNING_FACTOR_HPP_
#define PLANNING_FACTOR_HPP_

#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>

#include <string>
#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

/// @brief Something ahead that a planning module stops, slows down or steers for.
struct Factor
{
  enum class Kind {
    /// The vehicle stops or slows down at a point.
    VELOCITY,
    /// The vehicle shifts or turns along a section.
    STEERING,
  };
  enum class Direction { NONE, LEFT, RIGHT };

  Kind kind{Kind::VELOCITY};
  /// Planning module that reports the factor, e.g. "obstacle_stop".
  std::string module;
  /// What the module does, in words: "stop", "slow down", "shift" or "turn".
  std::string action;
  /// A velocity factor is a stop, and not only a slow down. A steering factor is one whose
  /// section the vehicle is in. Such a factor is drawn stronger.
  bool is_active{false};
  /// Distance from the vehicle to the factor [m]. For a steering factor it is where the section
  /// begins. Not finite if the module does not give it.
  double distance{0.0};
  /// Distance to where the section of a steering factor ends [m]. That of a velocity factor is
  /// its distance.
  double end_distance{0.0};
  /// Direction of a steering factor.
  Direction direction{Direction::NONE};
  std::string detail;
  /// How many factors of the module say this. A module can report a factor more than once, e.g.
  /// once for each trajectory that it checks.
  int count{1};
};

/// @brief Latest factors of a planning module.
struct ModuleFactors
{
  /// Name of the module from its topic. It names the factors that do not name their module.
  std::string name;
  /// A nullptr is a module without a message.
  autoware_internal_planning_msgs::msg::PlanningFactorArray::ConstSharedPtr message;
};

/// @brief Returns the factors of the modules, the nearest first. Factors without a distance come
/// last. Factors that say nothing are left out, i.e. those whose behavior is none or not known.
/// Factors that would be listed alike are counted as one.
std::vector<Factor> mergeFactors(const std::vector<ModuleFactors> & modules);

/// @brief Removes the factors that are farther than `max_distance` [m]. A steering factor is as
/// far as the beginning of its section. A factor without a distance stays, and a `max_distance`
/// that is not positive removes nothing.
void removeFarFactors(std::vector<Factor> & factors, double max_distance);

/// @brief Name of a planning module for the list, from its topic, e.g.
/// `/planning/planning_factors/modifier_obstacle_stop` is `modifier_obstacle_stop`.
std::string moduleName(const std::string & topic);

/// @brief Whether a topic is left out: its name contains one of the comma separated words of
/// `exclude`, e.g. `safety_planner, validator`. Spaces around the words are ignored, and an empty
/// `exclude` leaves nothing out.
bool isExcluded(const std::string & topic, const std::string & exclude);

}  // namespace autoware::planning_factor_overlay_rviz_plugin

#endif  // PLANNING_FACTOR_HPP_
