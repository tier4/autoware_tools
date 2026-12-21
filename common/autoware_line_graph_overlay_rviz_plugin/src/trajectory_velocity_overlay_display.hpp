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

#ifndef TRAJECTORY_VELOCITY_OVERLAY_DISPLAY_HPP_
#define TRAJECTORY_VELOCITY_OVERLAY_DISPLAY_HPP_

#include "line_graph_painter.hpp"
#include "trajectory_profile.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <autoware_planning_msgs/msg/trajectory.hpp>

#include <chrono>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief Overlays the velocity along a trajectory on the RViz 3D view: a graph of the velocity of
/// each of its points against when the vehicle is to be there, or against how far along the
/// trajectory the point is.
///
/// Unlike the line graph, which shows how a value has changed, this shows what the planner plans
/// at this moment, e.g. that it slows the vehicle down gradually to a stop.
class TrajectoryVelocityOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  TrajectoryVelocityOverlayDisplay();
  ~TrajectoryVelocityOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateTopic();
  void updateOverlayGeometry();
  void requestRepaint();

private:
  using Clock = std::chrono::steady_clock;
  using Trajectory = autoware_planning_msgs::msg::Trajectory;

  void subscribe();
  void unsubscribe();

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  rclcpp::Subscription<Trajectory>::SharedPtr subscription_;
  /// nullptr before the first message, and once the planner no longer publishes.
  Trajectory::ConstSharedPtr trajectory_;
  Clock::time_point trajectory_time_{};
  /// Length of the horizontal axis that was last drawn, kept while there is no trajectory.
  double horizon_{10.0};
  bool needs_repaint_{true};

  rviz_common::properties::RosTopicProperty * topic_property_;
  rviz_common::properties::StringProperty * title_property_;
  rviz_common::properties::EnumProperty * x_axis_property_;
  rviz_common::properties::FloatProperty * horizon_property_;
  rviz_common::properties::EnumProperty * unit_property_;
  rviz_common::properties::ColorProperty * color_property_;
  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * width_property_;
  rviz_common::properties::IntProperty * height_property_;
  rviz_common::properties::BoolProperty * fix_y_min_property_;
  rviz_common::properties::FloatProperty * y_min_property_;
  rviz_common::properties::BoolProperty * fix_y_max_property_;
  rviz_common::properties::FloatProperty * y_max_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
  rviz_common::properties::FloatProperty * line_width_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::BoolProperty * show_legend_property_;
};

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // TRAJECTORY_VELOCITY_OVERLAY_DISPLAY_HPP_
