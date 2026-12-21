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

#include "css_width.hpp"
#include "state_list_painter.hpp"

#include <QCoreApplication>
#include <QEvent>
#include <QImage>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <rviz_rendering/render_system.hpp>
// The header uses the Qt keyword `slots`, which this package turns off with QT_NO_KEYWORDS.
#define slots Q_SLOTS
#include <rviz_rendering/render_window.hpp>
#undef slots

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_adapi_v1_msgs/msg/motion_state.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>

#include <algorithm>
#include <cmath>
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
// A state that is published periodically inside of Autoware. This matches its publisher whether
// it publishes reliably or not, and whether it keeps the state for late joiners or not.
const rclcpp::QoS periodic_qos = rclcpp::QoS{1}.best_effort();

constexpr char api_operation_mode_topic[] = "/api/operation_mode/state";
constexpr char system_operation_mode_topic[] = "/system/operation_mode/state";
constexpr char api_mrm_state_topic[] = "/api/fail_safe/mrm_state";
constexpr char system_mrm_state_topic[] = "/system/fail_safe/mrm_state";

constexpr char driving_factor_topic[] = "/planning/driving_factor";
constexpr char driving_factor_type[] = "lane_event_classifier_msgs/msg/DrivingFactor";
constexpr char driving_state_field[] = "driving_state.state";

/// @brief Name, icon, options, action button and description of a row.
struct RowDefinition
{
  const char * label;
  Icon icon;
  const QStringList & (*options)();
  /// Text of the action button, or nullptr for a row without one.
  const char * action;
  const char * description;
};

const RowDefinition row_definitions[] = {
  {"Operation", Icon::STEERING_WHEEL, operationModeOptions, nullptr,
   "Operation mode of Autoware, from /api/operation_mode/state. Yellow while changing to the lit "
   "mode. Orange while Autoware has no control of the vehicle. The buttons below it change the "
   "mode. /system/operation_mode/state is read too."},
  {"Vehicle", Icon::CAR, controlModeOptions, nullptr,
   "Control mode reported by the vehicle, from /vehicle/status/control_mode. STEER and VEL are "
   "autonomous for the steering or the velocity only. DISENG is disengaged, and red if the "
   "vehicle is not ready."},
  {"Driving", Icon::LANES, drivingStateOptions, nullptr,
   "Driving state, from /planning/driving_factor: lane following, lane changing, aborting a lane "
   "change, intentional lane crossing."},
  {"Route", Icon::FLAG, routeStateOptions, "CLEAR",
   "Route state, from /api/routing/state. SET is yellow while the route is being replaced. The "
   "CLEAR button clears the route."},
  {"Localization", Icon::CROSSHAIR, localizationStateOptions, "INIT",
   "Initialization state of the localization, from /api/localization/initialization_state: "
   "uninitialized, initializing, initialized. The INIT button initializes it with GNSS."},
  {"Motion", Icon::GAUGE, motionStateOptions, "ACCEPT",
   "Motion state, from /api/motion/state. START waits for the start to be accepted, where "
   "Autoware requires that. The ACCEPT button, which is only shown then, accepts it."},
  {"MRM", Icon::WARNING, mrmStateOptions, nullptr,
   "State of the minimal risk maneuver, from /api/fail_safe/mrm_state: normal, operating, "
   "succeeded, failed."},
  {"MRM Behavior", Icon::STOP_SIGN, mrmBehaviorOptions, nullptr,
   "Behavior of the minimal risk maneuver, from /api/fail_safe/mrm_state: none, emergency stop, "
   "comfortable stop, pull over."},
};
}  // namespace

AutowareStateOverlayDisplay::AutowareStateOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::Property;
  using rviz_common::properties::StringProperty;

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

  width_property_ = new StringProperty(
    "Width", "auto",
    "Width of the list, written as in CSS: auto fits it to its content, a length like 400px sets "
    "it, and a percentage like 50% is of the width of the 3D view. It is the width of the box "
    "only: the options are stretched to it, and the size of the text follows from Font Size. The "
    "list is not narrower than its content.",
    this, SLOT(requestRepaint()), this);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.5, "Opacity of the dark backdrop. 0 shows only the text.", this,
    SLOT(requestRepaint()), this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  show_icons_property_ = new BoolProperty(
    "Show Icons", true, "Show an icon in front of each row, in the color of its value.", this,
    SLOT(requestRepaint()), this);
  accept_clicks_property_ = new BoolProperty(
    "Accept Clicks", true,
    "Show the blue buttons: those below the operation mode change it, CLEAR clears the route, "
    "INIT initializes the localization with GNSS, and ACCEPT accepts the start while a start "
    "waits for it. Without them the overlay only shows the states.",
    this, SLOT(requestRepaint()), this);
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
  if (render_window_) {
    render_window_->removeEventFilter(this);
    render_window_->unsetCursor();
  }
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
  // translucent areas more opaque. So the call is made once, and that it was made is kept by the
  // application, where the overlay displays of the other packages find it, too.
  constexpr char is_prepared_property[] = "autoware_overlay_system_prepared";
  auto * application = QCoreApplication::instance();
  if (!application || !application->property(is_prepared_property).toBool()) {
    rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
    if (application) {
      application->setProperty(is_prepared_property, true);
    }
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

  // The 3D view is the render panel in the middle of the main window. Its mouse input arrives at
  // its render window, before the render panel passes it on to the tools and the view controller.
  auto * main_window = dynamic_cast<QMainWindow *>(
    context_->getWindowManager() ? context_->getWindowManager()->getParentWindow() : nullptr);
  auto * render_panel = main_window && main_window->centralWidget()
                          ? main_window->centralWidget()->findChild<rviz_common::RenderPanel *>()
                          : nullptr;
  render_window_ = render_panel ? render_panel->getRenderWindow() : nullptr;
  if (render_window_) {
    render_window_->installEventFilter(this);
  } else {
    setStatus(
      StatusProperty::Warn, "Clicks",
      "The 3D view is not found, so the options cannot be clicked.");
  }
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
  pressed_.reset();
  if (render_window_ && style_.hovered) {
    style_.hovered.reset();
    render_window_->unsetCursor();
  }
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void AutowareStateOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  states_.fill(std::nullopt);
  operation_mode_enabled_.fill(true);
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
  using autoware_adapi_v1_msgs::srv::AcceptStart;
  using autoware_adapi_v1_msgs::srv::ChangeOperationMode;
  using autoware_adapi_v1_msgs::srv::ClearRoute;
  using autoware_adapi_v1_msgs::srv::InitializeLocalization;
  client_stop_ = node_->create_client<ChangeOperationMode>("/api/operation_mode/change_to_stop");
  client_autonomous_ =
    node_->create_client<ChangeOperationMode>("/api/operation_mode/change_to_autonomous");
  client_local_ = node_->create_client<ChangeOperationMode>("/api/operation_mode/change_to_local");
  client_remote_ =
    node_->create_client<ChangeOperationMode>("/api/operation_mode/change_to_remote");
  client_clear_route_ = node_->create_client<ClearRoute>("/api/routing/clear_route");
  client_initialize_localization_ =
    node_->create_client<InitializeLocalization>("/api/localization/initialize");
  client_accept_start_ = node_->create_client<AcceptStart>("/api/motion/accept_start");

  // The states of the AD API are only published when they change. A recording that is split
  // into files has such a state only in the files in which it changed, so the row would light
  // nothing until then. The operation mode and the MRM state are also published periodically
  // inside of Autoware, in the same types, so both are read and the latest message counts.
  const auto on_operation_mode = [this](const OperationModeState::ConstSharedPtr msg) {
    setState(
      OPERATION_MODE,
      operationModeIndicator(msg->mode, msg->is_in_transition, msg->is_autoware_control_enabled));
    // A mode can be requested if Autoware says that it is available and it is not the current
    // one, which Autoware rejects as a request without effect.
    const std::array<bool, 4> enabled = {
      msg->is_stop_mode_available && msg->mode != OperationModeState::STOP,
      msg->is_autonomous_mode_available && msg->mode != OperationModeState::AUTONOMOUS,
      msg->is_local_mode_available && msg->mode != OperationModeState::LOCAL,
      msg->is_remote_mode_available && msg->mode != OperationModeState::REMOTE};
    if (enabled != operation_mode_enabled_) {
      operation_mode_enabled_ = enabled;
      requestRepaint();
    }
  };
  subscriptions_.push_back(node_->create_subscription<OperationModeState>(
    api_operation_mode_topic, api_qos, on_operation_mode));
  subscriptions_.push_back(node_->create_subscription<OperationModeState>(
    system_operation_mode_topic, periodic_qos, on_operation_mode));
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
  const auto on_mrm_state = [this](const MrmState::ConstSharedPtr msg) {
    setState(MRM, mrmStateIndicator(msg->state));
    setState(MRM_BEHAVIOR, mrmBehaviorIndicator(msg->behavior));
  };
  subscriptions_.push_back(
    node_->create_subscription<MrmState>(api_mrm_state_topic, api_qos, on_mrm_state));
  subscriptions_.push_back(
    node_->create_subscription<MrmState>(system_mrm_state_topic, periodic_qos, on_mrm_state));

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
    setState(
      DRIVING_STATE, {std::nullopt, state_colors::unknown,
                      QString("The driving state is not available: %1").arg(e.what())});
  }
}

void AutowareStateOverlayDisplay::unsubscribe()
{
  subscriptions_.clear();
  driving_state_reader_.reset();
  client_stop_.reset();
  client_autonomous_.reset();
  client_local_.reset();
  client_remote_.reset();
  client_clear_route_.reset();
  client_initialize_localization_.reset();
  client_accept_start_.reset();
}

void AutowareStateOverlayDisplay::setState(const Row row, const Indicator & state)
{
  auto & stored = states_[row];
  if (
    stored && stored->active == state.active && stored->color == state.color &&
    stored->remark == state.remark) {
    return;
  }
  stored = state;
  // What the options cannot show, e.g. a value that is not known, is reported here, because the
  // list only has the names of the states and their options.
  if (state.remark.isEmpty()) {
    deleteStatus(row_definitions[row].label);
  } else {
    setStatus(StatusProperty::Warn, row_definitions[row].label, state.remark);
  }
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

void AutowareStateOverlayDisplay::buildList()
{
  rows_.clear();
  row_kinds_.clear();
  const bool accept_clicks = accept_clicks_property_->getBool() && render_window_;
  for (std::size_t i = 0; i < ROW_COUNT; ++i) {
    if (!row_properties_[i]->getBool()) {
      continue;
    }
    const auto row = static_cast<Row>(i);
    StateRow state_row{
      row_definitions[i].icon, row_definitions[i].label, row_definitions[i].options(),
      states_[i].value_or(noData())};
    row_kinds_.push_back(row);
    rows_.push_back(state_row);
    if (!accept_clicks) {
      continue;
    }
    if (row_definitions[i].action) {
      auto & added = rows_.back();
      added.action = row_definitions[i].action;
      added.is_action_enabled = isActionEnabled(row, added.indicator);
      // A start only waits to be accepted where Autoware is set up to require it, so the button
      // would be dimmed for good elsewhere.
      added.hides_disabled_action = row == MOTION;
    }
    if (row == OPERATION_MODE) {
      // The buttons have the names of the modes, so each one is below the option of its mode.
      StateRow buttons{Icon::ARROW, "Change to", operationModeOptions(), noData()};
      buttons.is_button_row = true;
      buttons.enabled.assign(operation_mode_enabled_.begin(), operation_mode_enabled_.end());
      row_kinds_.push_back(OPERATION_MODE_BUTTONS);
      rows_.push_back(buttons);
    }
  }

  const auto hovered = style_.hovered;
  style_ = StateListStyle{};
  style_.font_size = font_size_property_->getInt();
  const auto width = parseCssWidth(width_property_->getStdString());
  is_width_valid_ = width.has_value();
  is_width_in_percent_ = width && width->unit == CssWidth::Unit::PERCENT;
  style_.width = width ? resolveCssWidth(*width, view_width_) : 0;
  style_.background_alpha = background_alpha_property_->getFloat();
  style_.show_icons = show_icons_property_->getBool();
  // A row needs either its icon or its name to be told apart from the others.
  style_.show_labels = show_labels_property_->getBool() || !style_.show_icons;
  style_.hovered = hovered;
}

int AutowareStateOverlayDisplay::viewWidth() const
{
  // The overlay is placed in the pixels of the render window.
  return render_window_ ? static_cast<int>(std::lround(
                            render_window_->width() * render_window_->devicePixelRatio()))
                        : 0;
}

void AutowareStateOverlayDisplay::reportWidth(const int list_width)
{
  if (!is_width_valid_) {
    setStatus(
      StatusProperty::Error, "Width",
      QString(
        "\"%1\" is not a width, so the list is fitted to its content. Use auto, a length "
        "like 400px or a percentage like 50%.")
        .arg(width_property_->getString()));
  } else if (style_.width > 0 && list_width > style_.width) {
    setStatus(
      StatusProperty::Warn, "Width",
      QString(
        "The content needs %1 px, which is more than the %2 px that are set. Reduce Font "
        "Size or hide rows to make the list narrower.")
        .arg(list_width)
        .arg(style_.width));
  } else {
    deleteStatus("Width");
  }
}

void AutowareStateOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  // A width in percent follows the width of the 3D view.
  const int view_width = viewWidth();
  if (view_width != view_width_) {
    view_width_ = view_width;
    needs_repaint_ |= is_width_in_percent_;
  }
  if (!overlay_ || !needs_repaint_) {
    return;
  }
  buildList();

  // Without a width the overlay is as large as its content, so it covers as little of the view
  // as possible.
  const QSize size = measureStateList(rows_, style_).expandedTo(QSize(1, 1));
  reportWidth(size.width());
  if (size != overlay_size_) {
    overlay_size_ = size;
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
  drawStateList(painter, rows_, style_);
}

bool AutowareStateOverlayDisplay::isActionEnabled(const Row row, const Indicator & state)
{
  // The indices are those of the options in state_indicator.cpp. Without a state the button is
  // enabled unless it needs one, so that it is not held back by a state that does not arrive.
  switch (row) {
    case ROUTE:
      return state.active != 0;  // There is nothing to clear while the route is UNSET.
    case LOCALIZATION:
      return state.active != 1;  // INIT..: it is being initialized.
    case MOTION:
      return state.active == 1;  // START: only then a start waits to be accepted.
    default:
      return false;
  }
}

AutowareStateOverlayDisplay::Command AutowareStateOverlayDisplay::commandOf(
  const OptionIndex & option) const
{
  if (option.row >= row_kinds_.size()) {
    return Command::NONE;
  }
  // The indices are those of the options in state_indicator.cpp.
  switch (row_kinds_[option.row]) {
    case OPERATION_MODE_BUTTONS: {
      constexpr Command commands[] = {
        Command::STOP, Command::AUTONOMOUS, Command::LOCAL, Command::REMOTE};
      return option.option >= 0 && option.option < 4 ? commands[option.option] : Command::NONE;
    }
    // The options of the rows of the states only show the state.
    case ROUTE:
      return option.option == action_option ? Command::CLEAR_ROUTE : Command::NONE;
    case LOCALIZATION:
      return option.option == action_option ? Command::INITIALIZE_LOCALIZATION : Command::NONE;
    case MOTION:
      return option.option == action_option ? Command::ACCEPT_START : Command::NONE;
    default:
      return Command::NONE;
  }
}

void AutowareStateOverlayDisplay::send(const Command command)
{
  using autoware_adapi_v1_msgs::srv::AcceptStart;
  using autoware_adapi_v1_msgs::srv::ChangeOperationMode;
  using autoware_adapi_v1_msgs::srv::ClearRoute;
  using autoware_adapi_v1_msgs::srv::InitializeLocalization;

  // The responses are handled on the GUI thread, like the messages.
  const auto change_operation_mode =
    [this](const rclcpp::Client<ChangeOperationMode>::SharedPtr & client, const QString & request) {
      if (!client || !client->service_is_ready()) {
        setStatus(StatusProperty::Error, "Request", request + ": the service is not available.");
        return;
      }
      client->async_send_request(
        std::make_shared<ChangeOperationMode::Request>(),
        [this, request](rclcpp::Client<ChangeOperationMode>::SharedFuture future) {
          reportResponse(request, future.get()->status);
        });
    };

  switch (command) {
    case Command::STOP:
      change_operation_mode(client_stop_, "Change to STOP");
      break;
    case Command::AUTONOMOUS:
      change_operation_mode(client_autonomous_, "Change to AUTONOMOUS");
      break;
    case Command::LOCAL:
      change_operation_mode(client_local_, "Change to LOCAL");
      break;
    case Command::REMOTE:
      change_operation_mode(client_remote_, "Change to REMOTE");
      break;
    case Command::CLEAR_ROUTE: {
      const QString request = "Clear the route";
      if (!client_clear_route_ || !client_clear_route_->service_is_ready()) {
        setStatus(StatusProperty::Error, "Request", request + ": the service is not available.");
        break;
      }
      client_clear_route_->async_send_request(
        std::make_shared<ClearRoute::Request>(),
        [this, request](rclcpp::Client<ClearRoute>::SharedFuture future) {
          reportResponse(request, future.get()->status);
        });
      break;
    }
    case Command::INITIALIZE_LOCALIZATION: {
      const QString request = "Initialize the localization with GNSS";
      if (
        !client_initialize_localization_ || !client_initialize_localization_->service_is_ready()) {
        setStatus(StatusProperty::Error, "Request", request + ": the service is not available.");
        break;
      }
      // Without a pose the localization is initialized with GNSS, like the button of the Autoware
      // State Panel.
      client_initialize_localization_->async_send_request(
        std::make_shared<InitializeLocalization::Request>(),
        [this, request](rclcpp::Client<InitializeLocalization>::SharedFuture future) {
          reportResponse(request, future.get()->status);
        });
      break;
    }
    case Command::ACCEPT_START: {
      const QString request = "Accept the start";
      if (!client_accept_start_ || !client_accept_start_->service_is_ready()) {
        setStatus(StatusProperty::Error, "Request", request + ": the service is not available.");
        break;
      }
      client_accept_start_->async_send_request(
        std::make_shared<AcceptStart::Request>(),
        [this, request](rclcpp::Client<AcceptStart>::SharedFuture future) {
          reportResponse(request, future.get()->status);
        });
      break;
    }
    case Command::NONE:
      break;
  }
}

void AutowareStateOverlayDisplay::reportResponse(
  const QString & request, const autoware_adapi_v1_msgs::msg::ResponseStatus & status)
{
  if (status.success) {
    setStatus(StatusProperty::Ok, "Request", request + ": accepted.");
  } else {
    setStatus(
      StatusProperty::Error, "Request",
      QString("%1: rejected (%2) %3")
        .arg(request)
        .arg(status.code)
        .arg(QString::fromStdString(status.message)));
  }
}

QRectF AutowareStateOverlayDisplay::overlayRect() const
{
  if (!render_window_) {
    return {};
  }
  // The overlay is placed in the pixels of the render window, and the mouse events are in its
  // device independent pixels.
  const double ratio = render_window_->devicePixelRatio();
  const double width = overlay_size_.width() / ratio;
  const double height = overlay_size_.height() / ratio;
  const double offset_x = offset_x_property_->getInt() / ratio;
  const double offset_y = offset_y_property_->getInt() / ratio;
  const int anchor = anchor_property_->getOptionInt();
  const bool is_right = anchor == TOP_RIGHT || anchor == BOTTOM_RIGHT;
  const bool is_bottom = anchor == BOTTOM_LEFT || anchor == BOTTOM_RIGHT;
  const double left = is_right ? render_window_->width() - offset_x - width : offset_x;
  const double top = is_bottom ? render_window_->height() - offset_y - height : offset_y;
  return {left, top, width, height};
}

std::optional<OptionIndex> AutowareStateOverlayDisplay::clickableOptionAt(
  const QPointF & position) const
{
  const QRectF rect = overlayRect();
  if (!rect.contains(position)) {
    return std::nullopt;
  }
  const double ratio = render_window_->devicePixelRatio();
  const auto option = hitTestStateList(rows_, style_, (position - rect.topLeft()) * ratio);
  if (!option || commandOf(*option) == Command::NONE || option->row >= rows_.size()) {
    return std::nullopt;
  }
  if (option->option == action_option) {
    return rows_[option->row].is_action_enabled ? option : std::nullopt;
  }
  const auto & enabled = rows_[option->row].enabled;
  const auto index = static_cast<std::size_t>(option->option);
  if (index >= enabled.size() || !enabled[index]) {
    return std::nullopt;
  }
  return option;
}

void AutowareStateOverlayDisplay::setHovered(const std::optional<OptionIndex> & option)
{
  if (style_.hovered == option) {
    return;
  }
  style_.hovered = option;
  if (option) {
    render_window_->setCursor(Qt::PointingHandCursor);
  } else {
    render_window_->unsetCursor();
  }
  requestRepaint();
}

bool AutowareStateOverlayDisplay::eventFilter(QObject * watched, QEvent * event)
{
  if (watched != render_window_ || !isEnabled() || !accept_clicks_property_->getBool()) {
    return false;
  }

  switch (event->type()) {
    case QEvent::MouseMove: {
      const auto * mouse = static_cast<QMouseEvent *>(event);
      setHovered(clickableOptionAt(mouse->localPos()));
      // A drag that starts on an option does not move the camera.
      return pressed_.has_value();
    }
    case QEvent::MouseButtonPress:
    case QEvent::MouseButtonDblClick: {
      const auto * mouse = static_cast<QMouseEvent *>(event);
      const auto option = clickableOptionAt(mouse->localPos());
      if (mouse->button() != Qt::LeftButton || !option) {
        return false;
      }
      pressed_ = option;
      return true;
    }
    case QEvent::MouseButtonRelease: {
      const auto * mouse = static_cast<QMouseEvent *>(event);
      if (mouse->button() != Qt::LeftButton || !pressed_) {
        return false;
      }
      // Like a button, the click counts if the mouse is released on the option it was pressed on.
      const auto option = clickableOptionAt(mouse->localPos());
      if (option && *option == *pressed_) {
        send(commandOf(*option));
      }
      pressed_.reset();
      return true;
    }
    case QEvent::Leave:
      setHovered(std::nullopt);
      return false;
    default:
      return false;
  }
}

}  // namespace autoware::state_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::state_overlay_rviz_plugin::AutowareStateOverlayDisplay, rviz_common::Display)
