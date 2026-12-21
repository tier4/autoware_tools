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

#ifndef TRAJECTORY_PROFILE_HPP_
#define TRAJECTORY_PROFILE_HPP_

#include <QPointF>

#include <autoware_planning_msgs/msg/trajectory.hpp>

#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief What the velocity of a trajectory is plotted against.
enum class ProfileAxis {
  /// When the vehicle is to be at a point: the `time_from_start` of the point [s].
  TIME,
  /// How far along the trajectory a point is, from its first point [m].
  DISTANCE,
};

/// @brief Whether the points of the trajectory say when the vehicle is to be at them. A planner
/// that plans a path and a velocity along it leaves every `time_from_start` at zero.
bool hasTimeFromStart(const autoware_planning_msgs::msg::Trajectory & trajectory);

/// @brief Returns the velocity along a trajectory as the points of a line.
///
/// x is where the point is on `axis`, and y is its longitudinal velocity times `scale`, e.g. 3.6
/// for km/h. The points are ordered by x: a point that is before the one in front of it is left
/// out. Against time, a trajectory without `time_from_start` has no points.
std::vector<QPointF> velocityProfile(
  const autoware_planning_msgs::msg::Trajectory & trajectory, ProfileAxis axis, double scale);

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // TRAJECTORY_PROFILE_HPP_
