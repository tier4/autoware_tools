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
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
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

/// @brief Whether the distances are listed alike: the list has them to a tenth of a meter.
bool isSameDistance(const double a, const double b)
{
  if (!std::isfinite(a) || !std::isfinite(b)) {
    return !std::isfinite(a) && !std::isfinite(b);
  }
  return std::abs(a - b) < 0.05;
}

/// @brief Whether the factors are drawn and listed alike.
bool isSameFactor(const Factor & a, const Factor & b)
{
  return a.kind == b.kind && a.direction == b.direction && a.module == b.module &&
         a.action == b.action && a.detail == b.detail && isSameDistance(a.distance, b.distance) &&
         isSameDistance(a.end_distance, b.end_distance);
}

std::string trimmed(const std::string & text)
{
  const auto is_space = [](const unsigned char character) { return std::isspace(character) != 0; };
  const auto begin = std::find_if_not(text.begin(), text.end(), is_space);
  const auto end = std::find_if_not(text.rbegin(), text.rend(), is_space).base();
  return begin < end ? std::string(begin, end) : std::string();
}
}  // namespace

std::vector<Factor> mergeFactors(const std::vector<ModuleFactors> & modules)
{
  using autoware_internal_planning_msgs::msg::PlanningFactor;
  const double not_given = std::numeric_limits<double>::quiet_NaN();

  std::vector<Factor> factors;
  for (const auto & module : modules) {
    if (!module.message) {
      continue;
    }
    for (const auto & planning_factor : module.message->factors) {
      Factor factor;
      switch (planning_factor.behavior) {
        case PlanningFactor::STOP:
          factor.kind = Factor::Kind::VELOCITY;
          factor.action = "stop";
          factor.is_active = true;
          break;
        case PlanningFactor::SLOW_DOWN:
          factor.kind = Factor::Kind::VELOCITY;
          factor.action = "slow down";
          break;
        case PlanningFactor::SHIFT_LEFT:
        case PlanningFactor::SHIFT_RIGHT:
          factor.kind = Factor::Kind::STEERING;
          factor.action = "shift";
          factor.direction = planning_factor.behavior == PlanningFactor::SHIFT_LEFT
                               ? Factor::Direction::LEFT
                               : Factor::Direction::RIGHT;
          break;
        case PlanningFactor::TURN_LEFT:
        case PlanningFactor::TURN_RIGHT:
          factor.kind = Factor::Kind::STEERING;
          factor.action = "turn";
          factor.direction = planning_factor.behavior == PlanningFactor::TURN_LEFT
                               ? Factor::Direction::LEFT
                               : Factor::Direction::RIGHT;
          break;
        default:
          // None, not known, or a behavior that a newer message adds.
          continue;
      }
      factor.module = planning_factor.module.empty() ? module.name : planning_factor.module;
      factor.detail = planning_factor.detail;

      // The control points are where the module acts: one point for a stop or a slow down, and
      // the beginning and the end of the section for a shift or a turn.
      const auto & points = planning_factor.control_points;
      factor.distance = points.empty() ? not_given : points.front().distance;
      factor.end_distance = points.empty() ? not_given : points.back().distance;
      if (factor.kind == Factor::Kind::VELOCITY) {
        factor.end_distance = factor.distance;
      } else {
        if (factor.end_distance < factor.distance) {
          std::swap(factor.distance, factor.end_distance);
        }
        // The vehicle is in the section.
        factor.is_active = factor.distance <= 0.0 && factor.end_distance >= 0.0;
      }
      const auto same = std::find_if(factors.begin(), factors.end(), [&factor](const Factor & f) {
        return isSameFactor(f, factor);
      });
      if (same != factors.end()) {
        ++same->count;
      } else {
        factors.push_back(factor);
      }
    }
  }

  // Factors at the same distance keep the order of the messages.
  std::stable_sort(factors.begin(), factors.end(), [](const Factor & a, const Factor & b) {
    return sortDistance(a) < sortDistance(b);
  });
  return factors;
}

void removeFarFactors(std::vector<Factor> & factors, const double max_distance)
{
  if (!(max_distance > 0.0)) {
    return;
  }
  factors.erase(
    std::remove_if(
      factors.begin(), factors.end(),
      [max_distance](const Factor & factor) {
        return std::isfinite(factor.distance) && factor.distance > max_distance;
      }),
    factors.end());
}

std::string moduleName(const std::string & topic)
{
  const auto slash = topic.find_last_of('/');
  return slash == std::string::npos ? topic : topic.substr(slash + 1);
}

bool isExcluded(const std::string & topic, const std::string & exclude)
{
  std::size_t start = 0;
  while (start <= exclude.size()) {
    const auto comma = exclude.find(',', start);
    const std::string word =
      trimmed(exclude.substr(start, comma == std::string::npos ? comma : comma - start));
    if (!word.empty() && topic.find(word) != std::string::npos) {
      return true;
    }
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  return false;
}

}  // namespace autoware::planning_factor_overlay_rviz_plugin
