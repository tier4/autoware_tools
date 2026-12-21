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

#include <autoware_adapi_v1_msgs/msg/steering_factor_array.hpp>
#include <autoware_adapi_v1_msgs/msg/velocity_factor_array.hpp>

#include <string>
#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

/// @brief Something ahead that the planner stops, slows down or steers for.
struct Factor
{
  enum class Kind {
    /// The vehicle stops or slows down at a point.
    VELOCITY,
    /// The vehicle steers along a section.
    STEERING,
  };
  enum class Direction { NONE, LEFT, RIGHT, STRAIGHT };

  Kind kind{Kind::VELOCITY};
  /// What it is for, e.g. "traffic-signal". Empty if the planner does not say.
  std::string behavior;
  /// The vehicle has stopped for the factor, or it is steering for it. Otherwise it approaches it.
  bool is_active{false};
  /// Distance from the vehicle to the factor [m]. For a steering factor it is where the section
  /// begins. Not finite if the planner does not give it.
  double distance{0.0};
  /// Distance to where the section of a steering factor ends [m]. That of a velocity factor is
  /// its distance.
  double end_distance{0.0};
  /// Direction of a steering factor.
  Direction direction{Direction::NONE};
  std::string detail;
};

/// @brief Returns the factors of both messages, the nearest first. Factors without a distance
/// come last. A message that is nullptr has no factors, e.g. one that has not been received.
std::vector<Factor> mergeFactors(
  const autoware_adapi_v1_msgs::msg::VelocityFactorArray * velocity_factors,
  const autoware_adapi_v1_msgs::msg::SteeringFactorArray * steering_factors);

}  // namespace autoware::planning_factor_overlay_rviz_plugin

#endif  // PLANNING_FACTOR_HPP_
