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

#include "planning_factor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace autoware::planning_factor_overlay_rviz_plugin
{

namespace
{
/// @brief Distance by which the factors are ordered: one that is not given comes last.
double sortDistance(const Factor & factor)
{
  return std::isfinite(factor.distance) ? factor.distance : std::numeric_limits<double>::infinity();
}
}  // namespace

std::vector<Factor> mergeFactors(
  const autoware_adapi_v1_msgs::msg::VelocityFactorArray * velocity_factors,
  const autoware_adapi_v1_msgs::msg::SteeringFactorArray * steering_factors)
{
  using autoware_adapi_v1_msgs::msg::SteeringFactor;
  using autoware_adapi_v1_msgs::msg::VelocityFactor;

  std::vector<Factor> factors;
  if (velocity_factors) {
    for (const auto & message : velocity_factors->factors) {
      Factor factor;
      factor.kind = Factor::Kind::VELOCITY;
      factor.behavior = message.behavior;
      factor.is_active = message.status == VelocityFactor::STOPPED;
      factor.distance = message.distance;
      factor.end_distance = message.distance;
      factor.detail = message.detail;
      factors.push_back(factor);
    }
  }
  if (steering_factors) {
    for (const auto & message : steering_factors->factors) {
      Factor factor;
      factor.kind = Factor::Kind::STEERING;
      factor.behavior = message.behavior;
      factor.is_active = message.status == SteeringFactor::TURNING;
      factor.distance = message.distance[0];
      factor.end_distance = message.distance[1];
      switch (message.direction) {
        case SteeringFactor::LEFT:
          factor.direction = Factor::Direction::LEFT;
          break;
        case SteeringFactor::RIGHT:
          factor.direction = Factor::Direction::RIGHT;
          break;
        case SteeringFactor::STRAIGHT:
          factor.direction = Factor::Direction::STRAIGHT;
          break;
        default:
          factor.direction = Factor::Direction::NONE;
          break;
      }
      factor.detail = message.detail;
      factors.push_back(factor);
    }
  }

  // Factors at the same distance keep the order of the messages, velocity first.
  std::stable_sort(factors.begin(), factors.end(), [](const Factor & a, const Factor & b) {
    return sortDistance(a) < sortDistance(b);
  });
  return factors;
}

}  // namespace autoware::planning_factor_overlay_rviz_plugin
