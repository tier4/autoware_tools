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

#ifndef EVENT_LOG_OVERLAY_DISPLAY_HPP_
#define EVENT_LOG_OVERLAY_DISPLAY_HPP_

#include "event_log.hpp"
#include "event_log_painter.hpp"
#include "flag_reader.hpp"

#include <QSize>
#include <QString>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <autoware_adapi_v1_msgs/srv/list_mrm_description.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

/// @brief Overlays a log of driving events on the RViz 3D view: overrides by the driver, MRMs,
/// the beginning of autonomous driving, and optionally switches of the planner and the moments at
/// which a trajectory modifier or optimizer acts.
class EventLogOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  EventLogOverlayDisplay();
  ~EventLogOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateSources();
  void updateOverlayGeometry();
  void requestRepaint();

private:
  using TopicTypes = std::map<std::string, std::vector<std::string>>;

  /// @brief A topic of a type that is only known at runtime, whose flags are events when they
  /// turn on.
  struct FlagSource
  {
    EventType type;
    QString status_name;
    /// Detail of an event of a flag whose field has no name of its own.
    std::string fallback_detail;
    /// Whether the log is expected to have this source, so that its absence is a warning.
    bool is_required{false};
    std::string topic;
    std::unique_ptr<FlagReader> reader;
    std::vector<std::string> labels;
    rclcpp::GenericSubscription::SharedPtr subscription;
    RisingEdgeDetector detector;
    bool has_failed{false};
  };

  /// @brief The planning factors of a trajectory modifier.
  struct ModifierSource
  {
    rclcpp::SubscriptionBase::SharedPtr subscription;
    RisingEdgeDetector detector;
  };

  void subscribe();
  void unsubscribe();
  /// @brief Subscribes to what has been advertised since the last call, because the topics of
  /// the sources may appear after the display, and their types are only known then.
  void connectSources();
  void connectFlagSource(FlagSource & source, const TopicTypes & topics);
  void connectModifiers(const TopicTypes & topics);
  /// @brief Subscribes to the states of the AD API once they are advertised, with the QoS of
  /// their publishers.
  void connectStates(const TopicTypes & topics);
  void requestMrmNames();
  /// @brief QoS that matches the publishers of a topic, so that their messages are received
  /// whether they are published reliably or not, and the last one if it is kept for late joiners.
  rclcpp::QoS qosLike(const std::string & topic) const;
  /// @brief Remembers the latest time of the data, which the age of the events is counted from.
  void noteStamp(const std::optional<double> & stamp);
  void addEvent(EventType type, const std::optional<double> & stamp, const std::string & detail);
  /// @brief Current time in the time of the events.
  double now() const;

  /// @brief Options with which the subscriptions of the sources are made, so that their messages
  /// are handled by handleMessages() instead of by RViz.
  rclcpp::SubscriptionOptions subscriptionOptions() const;
  /// @brief Handles the messages of the sources that have arrived since the last frame.
  void handleMessages();

  rclcpp::Node::SharedPtr node_;
  // RViz handles one message of a subscription per frame, i.e. about 30 per second, so a topic
  // that is published faster falls behind until its queue drops messages, and with them events
  // that last a few messages. The sources of the events have a callback group and an executor of
  // their own instead, which handles every message that has arrived, once per frame.
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  QSize overlay_size_;
  bool needs_repaint_{true};
  std::chrono::steady_clock::time_point last_maintenance_time_{};

  EventLog log_;
  /// Latest stamp of the messages of the sources, in seconds. 0 before the first one.
  double latest_stamp_{0.0};

  FlagSource override_source_;
  FlagSource optimizer_source_;
  rclcpp::SubscriptionBase::SharedPtr operation_subscription_;
  RisingEdgeDetector operation_detector_;
  rclcpp::SubscriptionBase::SharedPtr mrm_subscription_;
  MrmDetector mrm_detector_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ListMrmDescription>::SharedPtr mrm_names_client_;
  bool is_mrm_names_requested_{false};
  std::map<uint16_t, std::string> mrm_names_;
  rclcpp::SubscriptionBase::SharedPtr planner_subscription_;
  PlannerDetector planner_detector_;
  std::map<std::string, ModifierSource> modifier_sources_;

  rviz_common::properties::StringProperty * override_topic_property_;
  rviz_common::properties::StringProperty * mrm_topic_property_;
  rviz_common::properties::StringProperty * operation_topic_property_;
  rviz_common::properties::BoolProperty * planner_property_;
  rviz_common::properties::StringProperty * planner_topic_property_;
  rviz_common::properties::BoolProperty * modifier_property_;
  rviz_common::properties::StringProperty * modifier_prefix_property_;
  rviz_common::properties::BoolProperty * optimizer_property_;
  rviz_common::properties::StringProperty * optimizer_topic_property_;
  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * width_property_;
  rviz_common::properties::IntProperty * rows_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
  rviz_common::properties::FloatProperty * fade_after_property_;
};

}  // namespace autoware::event_log_overlay_rviz_plugin

#endif  // EVENT_LOG_OVERLAY_DISPLAY_HPP_
