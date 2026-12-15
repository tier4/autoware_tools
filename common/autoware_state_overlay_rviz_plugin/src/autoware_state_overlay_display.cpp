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

#include "autoware_state_overlay_display.hpp"

#include "state_list_painter.hpp"

#include <QImage>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_adapi_v1_msgs/msg/motion_state.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>

#include <algorithm>
#include <exception>
#include <memory>
#include <string>
#include <vector>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

// The states of the AD API are latched, so a display that starts late still receives them.
const rclcpp::QoS api_qos = rclcpp::QoS{1}.transient_local();
const rclcpp::QoS report_qos = rclcpp::QoS{1};

constexpr char driving_factor_topic[] = "/planning/driving_factor";
constexpr char driving_factor_type[] = "lane_event_classifier_msgs/msg/DrivingFactor";
constexpr char driving_state_field[] = "driving_state.state";

/// @brief Name, icon, options and description of a row.
struct RowDefinition
{
  const char * label;
  Icon icon;
  const QStringList & (*options)();
  const char * description;
};

const RowDefinition row_definitions[] = {
  {"Operation", Icon::STEERING_WHEEL, operationModeOptions,
   "Operation mode of Autoware, from /api/operation_mode/state. Yellow while changing to the lit "
   "mode. Orange with NO CTRL while Autoware has no control of the vehicle."},
  {"Vehicle", Icon::CAR, controlModeOptions,
   "Control mode reported by the vehicle, from /vehicle/status/control_mode. DISENG is "
   "disengaged."},
  {"Driving", Icon::LANES, drivingStateOptions,
   "Driving state, from /planning/driving_factor: lane following, lane changing, aborting a lane "
   "change, intentional lane crossing."},
  {"Route", Icon::FLAG, routeStateOptions, "Route state, from /api/routing/state."},
  {"Localization", Icon::CROSSHAIR, localizationStateOptions,
   "Initialization state of the localization, from /api/localization/initialization_state: "
   "uninitialized, initializing, initialized."},
  {"Motion", Icon::GAUGE, motionStateOptions,
   "Motion state, from /api/motion/state. START waits for the start to be accepted."},
  {"MRM", Icon::WARNING, mrmStateOptions,
   "State of the minimal risk maneuver, from /api/fail_safe/mrm_state: normal, operating, "
   "succeeded, failed. The behavior, e.g. E-STOP, is shown in place of the name."},
};
}  // namespace

AutowareStateOverlayDisplay::AutowareStateOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::Property;

  anchor_property_ = new EnumProperty(
    "Anchor", "Top Left", "Corner of the 3D view the list is attached to.", this,
    SLOT(updateOverlayGeometry()), this);
  anchor_property_->addOption("Top Left", TOP_LEFT);
  anchor_property_->addOption("Top Right", TOP_RIGHT);
  anchor_property_->addOption("Bottom Left", BOTTOM_LEFT);
  anchor_property_->addOption("Bottom Right", BOTTOM_RIGHT);

  offset_x_property_ = new IntProperty(
    "Offset X", 8, "Horizontal distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_x_property_->setMin(0);
  offset_y_property_ = new IntProperty(
    "Offset Y", 8, "Vertical distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_y_property_->setMin(0);

  font_size_property_ = new IntProperty(
    "Font Size", 11, "Size of the text [px]. The icons and the badges follow it.", this,
    SLOT(requestRepaint()), this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.5, "Opacity of the dark backdrop. 0 shows only the text.", this,
    SLOT(requestRepaint()), this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  show_icons_property_ = new BoolProperty(
    "Show Icons", true, "Show an icon in front of each row, in the color of its value.", this,
    SLOT(requestRepaint()), this);
  show_labels_property_ = new BoolProperty(
    "Show Labels", true,
    "Show the name of each row. Without the names the icons tell the rows apart, and the list is "
    "narrower.",
    this, SLOT(requestRepaint()), this);

  auto * rows_property = new Property("Rows", QVariant(), "States that are listed.", this);
  for (std::size_t i = 0; i < ROW_COUNT; ++i) {
    row_properties_[i] = new BoolProperty(
      row_definitions[i].label, true, row_definitions[i].description, rows_property,
      SLOT(requestRepaint()), this);
  }
}

AutowareStateOverlayDisplay::~AutowareStateOverlayDisplay()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void AutowareStateOverlayDisplay::onInitialize()
{
  node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();

  // Overlays are only rendered once the overlay system is attached to the scene manager. Every
  // call attaches it again and all overlays are then drawn once more per frame, which makes
  // translucent areas more opaque, so the instances of this display share a single call.
  static bool is_overlay_system_prepared = false;
  if (!is_overlay_system_prepared) {
    rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
    is_overlay_system_prepared = true;
  }

  static int instance_count = 0;
  overlay_ = std::make_shared<rviz_2d_overlay_plugins::OverlayObject>(
    "AutowareStateOverlay" + std::to_string(instance_count++));
  // The texture has to exist before the overlay is shown for the first time, otherwise it does not
  // show. It is resized to the list when the list is painted.
  overlay_size_ = QSize(1, 1);
  overlay_->updateTextureSize(overlay_size_.width(), overlay_size_.height());
  updateOverlayGeometry();
  overlay_->hide();
}

void AutowareStateOverlayDisplay::onEnable()
{
  subscribe();
  if (overlay_) {
    overlay_->show();
  }
  requestRepaint();
}

void AutowareStateOverlayDisplay::onDisable()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void AutowareStateOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  states_.fill(std::nullopt);
  requestRepaint();
}

void AutowareStateOverlayDisplay::subscribe()
{
  if (!node_) {
    return;
  }
  using autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  using autoware_adapi_v1_msgs::msg::MotionState;
  using autoware_adapi_v1_msgs::msg::MrmState;
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  using autoware_adapi_v1_msgs::msg::RouteState;
  using autoware_vehicle_msgs::msg::ControlModeReport;

  // The callbacks run on the GUI thread, because RViz spins its node from the render loop.
  subscriptions_.push_back(node_->create_subscription<OperationModeState>(
    "/api/operation_mode/state", api_qos, [this](const OperationModeState::ConstSharedPtr msg) {
      setState(
        OPERATION_MODE,
        operationModeIndicator(msg->mode, msg->is_in_transition, msg->is_autoware_control_enabled));
    }));
  subscriptions_.push_back(node_->create_subscription<ControlModeReport>(
    "/vehicle/status/control_mode", report_qos,
    [this](const ControlModeReport::ConstSharedPtr msg) {
      setState(CONTROL_MODE, controlModeIndicator(msg->mode));
    }));
  subscriptions_.push_back(node_->create_subscription<RouteState>(
    "/api/routing/state", api_qos, [this](const RouteState::ConstSharedPtr msg) {
      setState(ROUTE, routeStateIndicator(msg->state));
    }));
  subscriptions_.push_back(node_->create_subscription<LocalizationInitializationState>(
    "/api/localization/initialization_state", api_qos,
    [this](const LocalizationInitializationState::ConstSharedPtr msg) {
      setState(LOCALIZATION, localizationStateIndicator(msg->state));
    }));
  subscriptions_.push_back(node_->create_subscription<MotionState>(
    "/api/motion/state", api_qos, [this](const MotionState::ConstSharedPtr msg) {
      setState(MOTION, motionStateIndicator(msg->state));
    }));
  subscriptions_.push_back(node_->create_subscription<MrmState>(
    "/api/fail_safe/mrm_state", api_qos, [this](const MrmState::ConstSharedPtr msg) {
      setState(MRM, mrmStateIndicator(msg->state, msg->behavior));
    }));

  // The driving state comes from a package that this one is not built against, so its message is
  // read through the type support that is installed at runtime.
  try {
    driving_state_reader_ =
      std::make_unique<IntegerFieldReader>(driving_factor_type, driving_state_field);
    subscriptions_.push_back(node_->create_generic_subscription(
      driving_factor_topic, driving_factor_type, report_qos,
      [this](std::shared_ptr<rclcpp::SerializedMessage> serialized) {
        if (const auto state = driving_state_reader_->read(*serialized)) {
          setState(DRIVING_STATE, drivingStateIndicator(*state));
        }
      }));
    deleteStatus("Driving");
  } catch (const std::exception & e) {
    driving_state_reader_.reset();
    setState(DRIVING_STATE, {std::nullopt, state_colors::unknown, QStringLiteral("N/A")});
    setStatus(
      StatusProperty::Warn, "Driving",
      QString("The driving state is not available: %1").arg(e.what()));
  }
}

void AutowareStateOverlayDisplay::unsubscribe()
{
  subscriptions_.clear();
  driving_state_reader_.reset();
}

void AutowareStateOverlayDisplay::setState(const Row row, const Indicator & state)
{
  auto & stored = states_[row];
  if (
    stored && stored->active == state.active && stored->color == state.color &&
    stored->note == state.note) {
    return;
  }
  stored = state;
  requestRepaint();
}

void AutowareStateOverlayDisplay::requestRepaint()
{
  needs_repaint_ = true;
  queueRender();
}

void AutowareStateOverlayDisplay::updateOverlayGeometry()
{
  if (!overlay_) {
    return;
  }

  using rviz_2d_overlay_plugins::HorizontalAlignment;
  using rviz_2d_overlay_plugins::VerticalAlignment;

  // setPosition() uses the dimensions for right/bottom alignment, so they are set first.
  overlay_->setDimensions(overlay_->getTextureWidth(), overlay_->getTextureHeight());
  const int anchor = anchor_property_->getOptionInt();
  const bool is_right = anchor == TOP_RIGHT || anchor == BOTTOM_RIGHT;
  const bool is_bottom = anchor == BOTTOM_LEFT || anchor == BOTTOM_RIGHT;
  overlay_->setPosition(
    offset_x_property_->getInt(), offset_y_property_->getInt(),
    is_right ? HorizontalAlignment::RIGHT : HorizontalAlignment::LEFT,
    is_bottom ? VerticalAlignment::BOTTOM : VerticalAlignment::TOP);
  queueRender();
}

void AutowareStateOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  if (!overlay_ || !needs_repaint_) {
    return;
  }

  std::vector<StateRow> rows;
  for (std::size_t i = 0; i < ROW_COUNT; ++i) {
    if (row_properties_[i]->getBool()) {
      rows.push_back(
        {row_definitions[i].icon, row_definitions[i].label, row_definitions[i].options(),
         states_[i].value_or(noData())});
    }
  }
  StateListStyle style;
  style.font_size = font_size_property_->getInt();
  style.background_alpha = background_alpha_property_->getFloat();
  style.show_icons = show_icons_property_->getBool();
  // A row needs either its icon or its name to be told apart from the others.
  style.show_labels = show_labels_property_->getBool() || !style.show_icons;

  // The overlay is as large as its text, so it covers as little of the view as possible.
  const QSize size = measureStateList(rows, style).expandedTo(QSize(1, 1));
  if (size != overlay_size_) {
    overlay_size_ = size;
    // A texture that replaces the one of a visible overlay does not show until the overlay is
    // shown again.
    overlay_->updateTextureSize(size.width(), size.height());
    updateOverlayGeometry();
  }
  if (!overlay_->isTextureReady()) {
    return;
  }
  needs_repaint_ = false;

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage image = buffer.getQImage(*overlay_);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawStateList(painter, rows, style);
}

}  // namespace autoware::state_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::state_overlay_rviz_plugin::AutowareStateOverlayDisplay, rviz_common::Display)
