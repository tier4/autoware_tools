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

#include "event_log.hpp"

#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

namespace
{
bool endsWith(const std::string & text, const std::string & suffix)
{
  return text.size() >= suffix.size() &&
         text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string withoutSuffix(const std::string & text, const std::string & suffix)
{
  return endsWith(text, suffix) ? text.substr(0, text.size() - suffix.size()) : text;
}
}  // namespace

const char * eventTypeLabel(const EventType type)
{
  switch (type) {
    case EventType::OVERRIDE:
      return "OR";
    case EventType::MRM:
      return "MRM";
    case EventType::OPERATION:
      return "OP";
    case EventType::PLANNER:
      return "PLN";
    case EventType::MODIFIER:
      return "MOD";
    case EventType::OPTIMIZER:
      return "OPT";
    default:
      return "?";
  }
}

EventLog::EventLog(const std::size_t capacity) : capacity_(std::max<std::size_t>(capacity, 1))
{
}

void EventLog::add(const EventType type, const double stamp, const std::string & detail)
{
  events_.push_back({next_number_++, stamp, type, detail});
  while (events_.size() > capacity_) {
    events_.pop_front();
  }
}

void EventLog::clear()
{
  events_.clear();
  next_number_ = 1;
}

std::vector<Event> EventLog::latest(
  const std::size_t count, const std::set<EventType> & hidden) const
{
  std::vector<Event> result;
  for (auto it = events_.rbegin(); it != events_.rend() && result.size() < count; ++it) {
    if (hidden.count(it->type) == 0) {
      result.push_back(*it);
    }
  }
  return result;
}

std::vector<std::size_t> RisingEdgeDetector::update(const std::vector<bool> & flags)
{
  std::vector<std::size_t> risen;
  for (std::size_t i = 0; i < flags.size(); ++i) {
    const bool was_on = i < previous_.size() && previous_[i];
    if (flags[i] && !was_on) {
      risen.push_back(i);
    }
  }
  previous_ = flags;
  return risen;
}

std::string flagLabel(const std::string & field_path)
{
  // The last member, or the one before it if the last one is the `data` of a wrapper message.
  std::vector<std::string> members;
  std::size_t start = 0;
  while (start <= field_path.size()) {
    const auto dot = field_path.find('.', start);
    members.push_back(field_path.substr(start, dot == std::string::npos ? dot : dot - start));
    if (dot == std::string::npos) {
      break;
    }
    start = dot + 1;
  }
  while (!members.empty() && (members.back() == "data" || members.back().empty())) {
    members.pop_back();
  }
  if (members.empty()) {
    return {};
  }
  std::string label = members.back();
  for (const char * suffix : {"_over_ride_status", "_override_status", "_override", "_status"}) {
    const std::string shortened = withoutSuffix(label, suffix);
    if (shortened != label && !shortened.empty()) {
      return shortened;
    }
  }
  return label;
}

bool isDrivingAutonomously(
  const uint8_t mode, const bool is_autoware_control_enabled, const bool is_in_transition)
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  return mode == OperationModeState::AUTONOMOUS && is_autoware_control_enabled && !is_in_transition;
}

std::optional<MrmChange> MrmDetector::update(const uint16_t state, const uint16_t behavior)
{
  using autoware_adapi_v1_msgs::msg::MrmState;

  const std::pair<uint16_t, uint16_t> current{state, behavior};
  if (previous_ && *previous_ == current) {
    return std::nullopt;
  }
  previous_ = current;
  switch (state) {
    case MrmState::MRM_OPERATING:
    case MrmState::MRM_SUCCEEDED:
    case MrmState::MRM_FAILED:
      return MrmChange{state, behavior};
    default:
      return std::nullopt;
  }
}

std::string mrmDetail(const MrmChange & change, const std::map<uint16_t, std::string> & names)
{
  using autoware_adapi_v1_msgs::msg::MrmState;

  char number[16];
  std::snprintf(number, sizeof(number), "#%02u", static_cast<unsigned>(change.behavior));
  std::string detail = number;

  std::string name;
  const auto described = names.find(change.behavior);
  if (described != names.end()) {
    name = described->second;
  } else {
    switch (change.behavior) {
      case MrmState::EMERGENCY_STOP:
        name = "emergency_stop";
        break;
      case MrmState::COMFORTABLE_STOP:
        name = "comfortable_stop";
        break;
      case MrmState::PULL_OVER:
        name = "pull_over";
        break;
      default:
        break;
    }
  }
  if (!name.empty()) {
    detail += " " + name;
  }
  if (change.state == MrmState::MRM_SUCCEEDED) {
    detail += " succeeded";
  } else if (change.state == MrmState::MRM_FAILED) {
    detail += " failed";
  }
  return detail;
}

std::string generatorLabel(const std::string & generator_name)
{
  // "_batch_" followed by digits only, at the end.
  const std::string marker = "_batch_";
  const auto position = generator_name.rfind(marker);
  if (position == std::string::npos || position == 0) {
    return generator_name;
  }
  const std::string number = generator_name.substr(position + marker.size());
  const bool is_number =
    !number.empty() && std::all_of(number.begin(), number.end(), [](const unsigned char c) {
      return std::isdigit(c) != 0;
    });
  return is_number ? generator_name.substr(0, position) : generator_name;
}

std::optional<std::string> activeGeneratorName(
  const autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories & message)
{
  const autoware_internal_planning_msgs::msg::ScoredCandidateTrajectory * best = nullptr;
  for (const auto & scored : message.scored_candidate_trajectories) {
    if (std::isnan(scored.score)) {
      continue;
    }
    if (!best || scored.score > best->score) {
      best = &scored;
    }
  }
  if (!best) {
    return std::nullopt;
  }
  const auto & uuid = best->candidate_trajectory.generator_id.uuid;
  for (const auto & info : message.generator_info) {
    if (info.generator_id.uuid == uuid) {
      return info.generator_name.data;
    }
  }
  return std::string();
}

std::optional<std::string> PlannerDetector::update(const std::string & planner)
{
  if (!previous_) {
    previous_ = planner;
    return std::nullopt;
  }
  if (*previous_ == planner) {
    return std::nullopt;
  }
  const auto name = [](const std::string & label) { return label.empty() ? "none" : label; };
  const std::string detail = name(*previous_) + " \u2192 " + name(planner);
  previous_ = planner;
  return detail;
}

std::string modifierLabel(const std::string & topic)
{
  const auto slash = topic.find_last_of('/');
  const std::string name = slash == std::string::npos ? topic : topic.substr(slash + 1);
  const std::string prefix = "modifier_";
  return name.size() > prefix.size() && name.compare(0, prefix.size(), prefix) == 0
           ? name.substr(prefix.size())
           : name;
}

std::string planningBehaviorLabel(const uint16_t behavior)
{
  using autoware_internal_planning_msgs::msg::PlanningFactor;

  switch (behavior) {
    case PlanningFactor::SLOW_DOWN:
      return "slow_down";
    case PlanningFactor::STOP:
      return "stop";
    case PlanningFactor::SHIFT_LEFT:
      return "shift_left";
    case PlanningFactor::SHIFT_RIGHT:
      return "shift_right";
    case PlanningFactor::TURN_LEFT:
      return "turn_left";
    case PlanningFactor::TURN_RIGHT:
      return "turn_right";
    default:
      return {};
  }
}

}  // namespace autoware::event_log_overlay_rviz_plugin
