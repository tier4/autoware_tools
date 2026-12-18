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

#ifndef IMAGE_OVERLAY_DISPLAY_HPP_
#define IMAGE_OVERLAY_DISPLAY_HPP_

#include "frame_worker.hpp"

#include <QSize>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <chrono>
#include <memory>
#include <string>

namespace autoware::image_overlay_rviz_plugin
{

/// @brief Overlays the images of a topic on the RViz 3D view.
///
/// The topic may carry `sensor_msgs/msg/Image`, `sensor_msgs/msg/CompressedImage` or
/// `ffmpeg_image_transport_msgs/msg/FFMPEGPacket`, e.g. an AV1 or H.264 stream. The type is taken
/// from the topic.
class ImageOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  ImageOverlayDisplay();
  ~ImageOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateTopic();
  void updateOverlayGeometry();
  void updateWidth();
  void updateDecoder();
  void updateRectification();
  void fillCameraInfoTopicOptions(rviz_common::properties::EditableEnumProperty * property);
  void fillTopicOptions(rviz_common::properties::EditableEnumProperty * property);

private:
  /// @brief Subscribes if the topic is advertised. It is retried in update() until it is.
  void subscribe();
  void unsubscribe();
  /// @brief Subscribes to the calibration if the images are to be rectified.
  void subscribeCameraInfo();
  void updateStatus();

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  QSize overlay_size_;
  std::unique_ptr<FrameWorker> worker_;
  rclcpp::SubscriptionBase::SharedPtr subscription_;
  rclcpp::SubscriptionBase::SharedPtr camera_info_subscription_;
  std::string camera_info_topic_;
  bool is_camera_info_received_{false};
  std::string topic_name_;
  std::string topic_type_;
  std::string subscribe_error_;
  std::chrono::steady_clock::time_point last_maintenance_time_{};

  rviz_common::properties::EditableEnumProperty * topic_property_;
  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * width_property_;
  rviz_common::properties::FloatProperty * alpha_property_;
  rviz_common::properties::StringProperty * decoder_property_;
  rviz_common::properties::BoolProperty * rectify_property_;
  rviz_common::properties::EditableEnumProperty * camera_info_topic_property_;
};

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // IMAGE_OVERLAY_DISPLAY_HPP_
