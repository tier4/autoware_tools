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

#ifndef PLANNING_FACTOR_OVERLAY_DISPLAY_HPP_
#define PLANNING_FACTOR_OVERLAY_DISPLAY_HPP_

#include "factor_painter.hpp"
#include "planning_factor.hpp"

#include <QSize>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>

#include <chrono>
#include <map>
#include <string>

namespace autoware::planning_factor_overlay_rviz_plugin
{

/// @brief Overlays the planning factors on the RViz 3D view, i.e. where the planning modules stop,
/// slow down, shift or turn: a strip of the road ahead with the factors at their distances, and
/// a list of the nearest ones.
///
/// It reads the planning factors of the modules themselves, so it also shows those of modules
/// that the AD API does not collect into its velocity factors and steering factors.
class PlanningFactorOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  PlanningFactorOverlayDisplay();
  ~PlanningFactorOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateTopics();
  void updateOverlayGeometry();
  void requestRepaint();

private:
  using Clock = std::chrono::steady_clock;
  using PlanningFactorArray = autoware_internal_planning_msgs::msg::PlanningFactorArray;

  /// @brief The planning factors of a module: its topic, and its latest message.
  struct Source
  {
    rclcpp::Subscription<PlanningFactorArray>::SharedPtr subscription;
    /// nullptr before the first message, and once the module no longer publishes.
    PlanningFactorArray::ConstSharedPtr message;
    Clock::time_point time;
  };

  void subscribe();
  void unsubscribe();
  /// @brief Subscribes to the topics of the modules that have been advertised since the last
  /// call, because the modules may start after the display.
  void discoverTopics();
  /// @brief Forgets the factors of a module that no longer publishes, e.g. after the planner
  /// stopped, so that they are not shown as if they still applied.
  void dropStaleFactors();

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  /// By topic, so that the factors keep the order of the topics.
  std::map<std::string, Source> sources_;
  Clock::time_point last_discovery_time_{};
  bool needs_repaint_{true};
  QSize overlay_size_;

  rviz_common::properties::StringProperty * topic_prefix_property_;
  rviz_common::properties::StringProperty * exclude_property_;
  rviz_common::properties::FloatProperty * max_distance_property_;
  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * width_property_;
  rviz_common::properties::FloatProperty * range_property_;
  rviz_common::properties::IntProperty * rows_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
};

}  // namespace autoware::planning_factor_overlay_rviz_plugin

#endif  // PLANNING_FACTOR_OVERLAY_DISPLAY_HPP_
