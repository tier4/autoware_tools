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

#include "trajectory_profile.hpp"

#include <cmath>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
double seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1e-9;
}
}  // namespace

bool hasTimeFromStart(const autoware_planning_msgs::msg::Trajectory & trajectory)
{
  const auto & points = trajectory.points;
  return points.size() > 1 &&
         seconds(points.back().time_from_start) > seconds(points.front().time_from_start);
}

std::vector<QPointF> velocityProfile(
  const autoware_planning_msgs::msg::Trajectory & trajectory, const ProfileAxis axis,
  const double scale)
{
  std::vector<QPointF> profile;
  if (axis == ProfileAxis::TIME && !hasTimeFromStart(trajectory)) {
    return profile;
  }

  const auto & points = trajectory.points;
  profile.reserve(points.size());
  double distance = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (i > 0) {
      const auto & from = points[i - 1].pose.position;
      const auto & to = points[i].pose.position;
      distance += std::hypot(to.x - from.x, to.y - from.y);
    }
    const double x = axis == ProfileAxis::TIME ? seconds(points[i].time_from_start) : distance;
    if (!std::isfinite(x) || (!profile.empty() && x < profile.back().x())) {
      continue;
    }
    profile.emplace_back(x, static_cast<double>(points[i].longitudinal_velocity_mps) * scale);
  }
  return profile;
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
