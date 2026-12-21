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

#ifndef EVENT_LOG_HPP_
#define EVENT_LOG_HPP_

#include <autoware_internal_planning_msgs/msg/scored_candidate_trajectories.hpp>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

/// @brief Kind of an event of the log.
enum class EventType {
  /// The driver overrides the vehicle, e.g. with the brake.
  OVERRIDE,
  /// A minimal risk maneuver operates, succeeds or fails.
  MRM,
  /// The vehicle begins to drive autonomously, e.g. again after an override.
  OPERATION,
  /// The trajectory of another planner is selected.
  PLANNER,
  /// A trajectory modifier acts on the trajectory.
  MODIFIER,
  /// A trajectory optimizer acts on the trajectory.
  OPTIMIZER,
};

/// @brief Short name of a type as the log shows it: OR, MRM, OP, PLN, MOD or OPT.
const char * eventTypeLabel(EventType type);

struct Event
{
  /// Number of the event since the log was cleared, from 1.
  int number{0};
  /// When it happened, in seconds since the epoch.
  double stamp{0.0};
  EventType type{EventType::OVERRIDE};
  std::string detail;
};

/// @brief The events in the order in which they happened. The oldest ones are dropped once there
/// are more than the capacity.
class EventLog
{
public:
  explicit EventLog(std::size_t capacity = 200);

  void add(EventType type, double stamp, const std::string & detail);
  /// @brief Forgets the events. The numbers begin at 1 again.
  void clear();
  std::size_t size() const { return events_.size(); }

  /// @brief Returns at most `count` events, the latest first, without those of the `hidden` types.
  std::vector<Event> latest(std::size_t count, const std::set<EventType> & hidden = {}) const;

private:
  std::size_t capacity_;
  std::deque<Event> events_;
  int next_number_{1};
};

/// @brief Tells which of a set of flags have turned on since the last sample.
class RisingEdgeDetector
{
public:
  /// @brief Returns the indices of the flags that are on and were not on before. Before the first
  /// sample no flag was on, so the flags that are on from the beginning are returned too.
  std::vector<std::size_t> update(const std::vector<bool> & flags);
  void reset() { previous_.clear(); }

private:
  std::vector<bool> previous_;
};

/// @brief Name of a flag for the log, from the path of its field: the last member that says
/// something, without what every flag has, e.g. `brake_over_ride_status.data` is `brake`.
/// @return An empty string if the path says nothing, e.g. `data` of a `std_msgs/msg/Bool`.
std::string flagLabel(const std::string & field_path);

/// @brief Whether the vehicle drives autonomously: the operation mode is autonomous, Autoware
/// controls the vehicle, and the change to the mode is completed.
/// @param mode `autoware_adapi_v1_msgs/msg/OperationModeState` mode.
bool isDrivingAutonomously(uint8_t mode, bool is_autoware_control_enabled, bool is_in_transition);

/// @brief State of the MRM that is worth an event: it operates, it succeeded or it failed.
struct MrmChange
{
  /// `autoware_adapi_v1_msgs/msg/MrmState` state: MRM_OPERATING, MRM_SUCCEEDED or MRM_FAILED.
  uint16_t state{0};
  /// `autoware_adapi_v1_msgs/msg/MrmState` behavior, which a vehicle may extend with its own.
  uint16_t behavior{0};
};

/// @brief Tells when the MRM begins to operate, changes its behavior, succeeds or fails.
class MrmDetector
{
public:
  /// @return The change, or std::nullopt if the state is the same as before, or normal.
  std::optional<MrmChange> update(uint16_t state, uint16_t behavior);
  void reset() { previous_.reset(); }

private:
  std::optional<std::pair<uint16_t, uint16_t>> previous_;
};

/// @brief Text of an MRM event, e.g. `#03 comfortable_stop` or `#03 comfortable_stop succeeded`.
/// @param names Names of the behaviors that the AD API describes. The behaviors of the AD API
/// itself have their names without them, and a behavior without a name is only numbered.
std::string mrmDetail(const MrmChange & change, const std::map<uint16_t, std::string> & names = {});

/// @brief Name of a trajectory generator for the log: without the number of the batch that its
/// candidate is of, e.g. `MLPlanner_batch_0` is `MLPlanner`.
std::string generatorLabel(const std::string & generator_name);

/// @brief Returns the name of the generator whose candidate has the highest score, which is the
/// one that the trajectory selector takes. Of equal scores the first one counts, and scores that
/// are not a number are skipped.
/// @return std::nullopt if there is no candidate with a score. An empty name if the message does
/// not name the generator of the candidate.
std::optional<std::string> activeGeneratorName(
  const autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories & message);

/// @brief Tells when another planner is selected.
class PlannerDetector
{
public:
  /// @param planner Label of the selected planner, or an empty string if none is selected.
  /// @return Text of the event, e.g. `MLPlanner → SafetyPlanner_Cautious`, or std::nullopt if the
  /// planner is the same as before, or the first one.
  std::optional<std::string> update(const std::string & planner);
  void reset() { previous_.reset(); }

private:
  std::optional<std::string> previous_;
};

/// @brief Name of a trajectory modifier for the log, from its planning factor topic or module
/// name, e.g. `/planning/planning_factors/modifier_obstacle_stop` is `obstacle_stop`.
std::string modifierLabel(const std::string & topic);

/// @brief Name of a behavior of `autoware_internal_planning_msgs/msg/PlanningFactor`, e.g. `stop`.
/// An empty string for a behavior that says nothing.
std::string planningBehaviorLabel(uint16_t behavior);

}  // namespace autoware::event_log_overlay_rviz_plugin

#endif  // EVENT_LOG_HPP_
