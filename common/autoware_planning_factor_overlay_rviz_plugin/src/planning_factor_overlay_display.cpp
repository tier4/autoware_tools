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

#include "planning_factor_overlay_display.hpp"

#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <exception>
#include <memory>
#include <string>
#include <type_traits>

namespace autoware::planning_factor_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

/// The factors are published with every planning cycle, so those of a message that is older than
/// this no longer apply.
constexpr std::chrono::milliseconds factor_timeout{1000};
}  // namespace

PlanningFactorOverlayDisplay::PlanningFactorOverlayDisplay()
{
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::StringProperty;

  velocity_topic_property_ = new StringProperty(
    "Velocity Factors Topic", "/api/planning/velocity_factors",
    "Topic of the autoware_adapi_v1_msgs/msg/VelocityFactorArray with the points at which the "
    "vehicle stops or slows down. Empty to leave them out.",
    this, SLOT(updateTopics()), this);
  steering_topic_property_ = new StringProperty(
    "Steering Factors Topic", "/api/planning/steering_factors",
    "Topic of the autoware_adapi_v1_msgs/msg/SteeringFactorArray with the sections along which "
    "the vehicle steers. Empty to leave them out.",
    this, SLOT(updateTopics()), this);

  anchor_property_ = new EnumProperty(
    "Anchor", "Top Left", "Corner of the 3D view the overlay is attached to.", this,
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

  width_property_ = new IntProperty(
    "Width", 360, "Width of the overlay [px]. The strip spans it.", this, SLOT(requestRepaint()),
    this);
  width_property_->setMin(120);
  width_property_->setMax(4096);

  range_property_ = new FloatProperty(
    "Range", 100.0,
    "Distance ahead of the vehicle that the strip shows [m]. A factor beyond it is drawn at the "
    "end of the strip, fainter.",
    this, SLOT(requestRepaint()), this);
  range_property_->setMin(1.0);

  rows_property_ = new IntProperty(
    "Rows", 4,
    "Rows of the list of the nearest factors. The overlay has room for them whether there are "
    "factors or not, so that it keeps its size. If there are more factors, the last row says how "
    "many are left out. 0 shows only the strip.",
    this, SLOT(requestRepaint()), this);
  rows_property_->setMin(0);
  rows_property_->setMax(20);

  font_size_property_ = new IntProperty(
    "Font Size", 11, "Size of the text [px]. The strip and the rows follow it.", this,
    SLOT(requestRepaint()), this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.5, "Opacity of the dark backdrop. 0 shows only the strip and the list.",
    this, SLOT(requestRepaint()), this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);
}

PlanningFactorOverlayDisplay::~PlanningFactorOverlayDisplay()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void PlanningFactorOverlayDisplay::onInitialize()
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
    "PlanningFactorOverlay" + std::to_string(instance_count++));
  // The texture has to exist before the overlay is shown for the first time, otherwise it does not
  // show. It is resized when the overlay is painted.
  overlay_size_ = QSize(1, 1);
  overlay_->updateTextureSize(overlay_size_.width(), overlay_size_.height());
  updateOverlayGeometry();
  overlay_->hide();
}

void PlanningFactorOverlayDisplay::onEnable()
{
  subscribe();
  if (overlay_) {
    overlay_->show();
  }
  requestRepaint();
}

void PlanningFactorOverlayDisplay::onDisable()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void PlanningFactorOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  velocity_factors_.reset();
  steering_factors_.reset();
  requestRepaint();
}

void PlanningFactorOverlayDisplay::updateTopics()
{
  if (!isEnabled()) {
    return;
  }
  unsubscribe();
  velocity_factors_.reset();
  steering_factors_.reset();
  subscribe();
  requestRepaint();
}

void PlanningFactorOverlayDisplay::subscribe()
{
  if (!node_) {
    return;
  }
  // The callbacks run on the GUI thread, because RViz spins its node from the render loop.
  const auto subscribe_to =
    [this](const std::string & topic, const QString & name, const auto & callback) {
      using Message = typename std::decay_t<decltype(callback)>::Message;
      typename rclcpp::Subscription<Message>::SharedPtr subscription;
      if (topic.empty()) {
        setStatus(StatusProperty::Ok, name, "Left out.");
        return subscription;
      }
      try {
        subscription = node_->create_subscription<Message>(topic, rclcpp::QoS{1}, callback);
        setStatus(StatusProperty::Warn, name, "No message received.");
      } catch (const std::exception & e) {
        setStatus(StatusProperty::Error, name, QString("Cannot subscribe: %1").arg(e.what()));
      }
      return subscription;
    };

  struct VelocityCallback
  {
    using Message = VelocityFactorArray;
    PlanningFactorOverlayDisplay * display;
    void operator()(const VelocityFactorArray::ConstSharedPtr message) const
    {
      display->velocity_factors_ = Received<VelocityFactorArray>{message, Clock::now()};
      display->setStatus(
        StatusProperty::Ok, "Velocity Factors", QString("%1 factors").arg(message->factors.size()));
      display->requestRepaint();
    }
  };
  struct SteeringCallback
  {
    using Message = SteeringFactorArray;
    PlanningFactorOverlayDisplay * display;
    void operator()(const SteeringFactorArray::ConstSharedPtr message) const
    {
      display->steering_factors_ = Received<SteeringFactorArray>{message, Clock::now()};
      display->setStatus(
        StatusProperty::Ok, "Steering Factors", QString("%1 factors").arg(message->factors.size()));
      display->requestRepaint();
    }
  };

  velocity_subscription_ = subscribe_to(
    velocity_topic_property_->getStdString(), "Velocity Factors", VelocityCallback{this});
  steering_subscription_ = subscribe_to(
    steering_topic_property_->getStdString(), "Steering Factors", SteeringCallback{this});
}

void PlanningFactorOverlayDisplay::unsubscribe()
{
  velocity_subscription_.reset();
  steering_subscription_.reset();
}

void PlanningFactorOverlayDisplay::dropStaleFactors()
{
  const auto now = Clock::now();
  if (velocity_factors_ && now - velocity_factors_->time > factor_timeout) {
    velocity_factors_.reset();
    setStatus(StatusProperty::Warn, "Velocity Factors", "No message received for 1 s.");
    requestRepaint();
  }
  if (steering_factors_ && now - steering_factors_->time > factor_timeout) {
    steering_factors_.reset();
    setStatus(StatusProperty::Warn, "Steering Factors", "No message received for 1 s.");
    requestRepaint();
  }
}

void PlanningFactorOverlayDisplay::requestRepaint()
{
  needs_repaint_ = true;
  queueRender();
}

void PlanningFactorOverlayDisplay::updateOverlayGeometry()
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

void PlanningFactorOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  dropStaleFactors();
  if (!overlay_ || !needs_repaint_) {
    return;
  }

  FactorOverlayStyle style;
  style.width = width_property_->getInt();
  style.font_size = font_size_property_->getInt();
  style.background_alpha = background_alpha_property_->getFloat();
  style.range = range_property_->getFloat();
  style.rows = rows_property_->getInt();
  style.has_data = velocity_factors_.has_value() || steering_factors_.has_value();

  const QSize size = measureFactorOverlay(style).expandedTo(QSize(1, 1));
  if (size != overlay_size_) {
    overlay_size_ = size;
    overlay_->updateTextureSize(size.width(), size.height());
    updateOverlayGeometry();
  }
  if (!overlay_->isTextureReady()) {
    return;
  }
  needs_repaint_ = false;

  const auto factors = mergeFactors(
    velocity_factors_ ? velocity_factors_->message.get() : nullptr,
    steering_factors_ ? steering_factors_->message.get() : nullptr);

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage image = buffer.getQImage(*overlay_);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawFactorOverlay(painter, factors, style);
}

}  // namespace autoware::planning_factor_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::planning_factor_overlay_rviz_plugin::PlanningFactorOverlayDisplay, rviz_common::Display)
