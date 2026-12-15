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

#ifndef AUTOWARE_STATE_OVERLAY_DISPLAY_HPP_
#define AUTOWARE_STATE_OVERLAY_DISPLAY_HPP_

#include "integer_field_reader.hpp"
#include "state_indicator.hpp"

#include <QSize>
#include <QString>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Overlays a compact list of the Autoware states on the RViz 3D view.
///
/// It shows what the Autoware State Panel, the Control Mode Display and the Driving Factor Panel
/// show, without their buttons and in a fraction of their room.
class AutowareStateOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  AutowareStateOverlayDisplay();
  ~AutowareStateOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateOverlayGeometry();
  void requestRepaint();

private:
  enum Row {
    OPERATION_MODE,
    CONTROL_MODE,
    DRIVING_STATE,
    ROUTE,
    LOCALIZATION,
    MOTION,
    MRM,
    ROW_COUNT
  };

  void subscribe();
  void unsubscribe();
  /// @brief Stores the state of a row. It runs on the GUI thread, like every callback in RViz.
  void setState(Row row, const Indicator & state);

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::unique_ptr<IntegerFieldReader> driving_state_reader_;

  std::array<std::optional<Indicator>, ROW_COUNT> states_;
  bool needs_repaint_{true};
  QSize overlay_size_;

  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
  rviz_common::properties::BoolProperty * show_icons_property_;
  rviz_common::properties::BoolProperty * show_labels_property_;
  std::array<rviz_common::properties::BoolProperty *, ROW_COUNT> row_properties_{};
};

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // AUTOWARE_STATE_OVERLAY_DISPLAY_HPP_
