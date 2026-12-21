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
#include "state_list_painter.hpp"

#include <QPointF>
#include <QRectF>
#include <QSize>
#include <QString>
#include <QWindow>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <autoware_adapi_v1_msgs/msg/response_status.hpp>
#include <autoware_adapi_v1_msgs/srv/accept_start.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_adapi_v1_msgs/srv/clear_route.hpp>
#include <autoware_adapi_v1_msgs/srv/initialize_localization.hpp>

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
/// show in a fraction of their room. The rows show the states, and buttons do what is done to
/// them: a row of buttons below the operation mode changes it, and buttons at the end of other
/// rows e.g. clear the route.
class AutowareStateOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  AutowareStateOverlayDisplay();
  ~AutowareStateOverlayDisplay() override;

  void update(float wall_dt, float ros_dt) override;
  void reset() override;
  /// @brief Takes the clicks on the enabled buttons of the overlay from the 3D view. Other mouse
  /// input is left to the 3D view, e.g. to move the camera.
  bool eventFilter(QObject * watched, QEvent * event) override;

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
    MRM_BEHAVIOR,
    ROW_COUNT,
    /// Buttons that change the operation mode. They are a row of the list, not one of the states.
    OPERATION_MODE_BUTTONS
  };

  /// @brief Request that a click on a button makes.
  enum class Command {
    NONE,
    STOP,
    AUTONOMOUS,
    LOCAL,
    REMOTE,
    CLEAR_ROUTE,
    INITIALIZE_LOCALIZATION,
    ACCEPT_START
  };

  void subscribe();
  void unsubscribe();
  /// @brief Rows that are shown and the style they are drawn in, from the properties and states.
  void buildList();
  Command commandOf(const OptionIndex & option) const;
  /// @brief Whether the action button of `row` applies to its state.
  static bool isActionEnabled(Row row, const Indicator & state);
  void send(Command command);
  /// @brief Reports the response to a request in the Status property of the display.
  void reportResponse(
    const QString & request, const autoware_adapi_v1_msgs::msg::ResponseStatus & status);
  /// @brief Width of the 3D view in the pixels of the overlay, or 0 if it is not known.
  int viewWidth() const;
  /// @brief Reports in the Status property of the display how the Width property is applied.
  void reportWidth(int list_width);
  /// @brief Position of the overlay in the coordinates of the mouse events of the 3D view.
  QRectF overlayRect() const;
  /// @brief Enabled button under `position` of the 3D view, if any.
  std::optional<OptionIndex> clickableOptionAt(const QPointF & position) const;
  void setHovered(const std::optional<OptionIndex> & option);
  /// @brief Stores the state of a row, and reports its remark in the Status property of the
  /// display. It runs on the GUI thread, like every callback in RViz.
  void setState(Row row, const Indicator & state);

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::unique_ptr<IntegerFieldReader> driving_state_reader_;

  std::array<std::optional<Indicator>, ROW_COUNT> states_;
  /// Whether the operation mode can be changed to STOP, AUTO, LOCAL and REMOTE.
  std::array<bool, 4> operation_mode_enabled_{true, true, true, true};
  bool needs_repaint_{true};
  QSize overlay_size_;
  /// Width of the 3D view in the pixels of the overlay, which a width in percent refers to.
  int view_width_{0};
  bool is_width_valid_{true};
  bool is_width_in_percent_{false};

  // What is drawn, which the clicks are matched against.
  std::vector<StateRow> rows_;
  std::vector<Row> row_kinds_;
  StateListStyle style_;

  // Window of the 3D view, which receives its mouse input.
  QWindow * render_window_{nullptr};
  std::optional<OptionIndex> pressed_;

  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr client_stop_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr client_autonomous_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr client_local_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr client_remote_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedPtr client_clear_route_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::InitializeLocalization>::SharedPtr
    client_initialize_localization_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::AcceptStart>::SharedPtr client_accept_start_;

  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::StringProperty * width_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
  rviz_common::properties::BoolProperty * show_icons_property_;
  rviz_common::properties::BoolProperty * show_labels_property_;
  rviz_common::properties::BoolProperty * accept_clicks_property_;
  std::array<rviz_common::properties::BoolProperty *, ROW_COUNT> row_properties_{};
};

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // AUTOWARE_STATE_OVERLAY_DISPLAY_HPP_
