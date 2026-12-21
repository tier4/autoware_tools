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

#include "trajectory_velocity_overlay_display.hpp"

#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <algorithm>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };
enum Unit { METERS_PER_SECOND, KILOMETERS_PER_HOUR };

/// A trajectory is published with every planning cycle, so one that is older than this is no
/// longer what the planner plans.
constexpr std::chrono::milliseconds trajectory_timeout{1000};
}  // namespace

TrajectoryVelocityOverlayDisplay::TrajectoryVelocityOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::ColorProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::RosTopicProperty;
  using rviz_common::properties::StringProperty;

  topic_property_ = new RosTopicProperty(
    "Topic", "/planning/trajectory", "autoware_planning_msgs/msg/Trajectory",
    "Trajectory whose velocity is plotted.", this, SLOT(updateTopic()), this);

  title_property_ = new StringProperty(
    "Title", "Trajectory velocity",
    "Text shown above the graph, followed by the unit. No room is taken for it if this is empty.",
    this, SLOT(requestRepaint()), this);

  x_axis_property_ = new EnumProperty(
    "X Axis", "Time",
    "What the velocity is plotted against. Time: when the vehicle is to be at a point of the "
    "trajectory, i.e. its time_from_start. Distance: how far along the trajectory the point is. "
    "Use the distance for a trajectory whose points have no time_from_start.",
    this, SLOT(requestRepaint()), this);
  x_axis_property_->addOption("Time", static_cast<int>(ProfileAxis::TIME));
  x_axis_property_->addOption("Distance", static_cast<int>(ProfileAxis::DISTANCE));

  horizon_property_ = new FloatProperty(
    "Horizon", 0.0,
    "Length of the horizontal axis, in seconds or meters. 0 follows the trajectory, i.e. the axis "
    "ends where the trajectory ends.",
    this, SLOT(requestRepaint()), this);
  horizon_property_->setMin(0.0);

  unit_property_ = new EnumProperty(
    "Unit", "m/s", "Unit of the velocity. The trajectory has it in m/s.", this,
    SLOT(requestRepaint()), this);
  unit_property_->addOption("m/s", METERS_PER_SECOND);
  unit_property_->addOption("km/h", KILOMETERS_PER_HOUR);

  color_property_ = new ColorProperty(
    "Color", QColor(79, 195, 247), "Color of the line.", this, SLOT(requestRepaint()), this);

  anchor_property_ = new EnumProperty(
    "Anchor", "Bottom Left", "Corner of the 3D view the graph is attached to.", this,
    SLOT(updateOverlayGeometry()), this);
  anchor_property_->addOption("Top Left", TOP_LEFT);
  anchor_property_->addOption("Top Right", TOP_RIGHT);
  anchor_property_->addOption("Bottom Left", BOTTOM_LEFT);
  anchor_property_->addOption("Bottom Right", BOTTOM_RIGHT);

  offset_x_property_ = new IntProperty(
    "Offset X", 16, "Horizontal distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_x_property_->setMin(0);
  offset_y_property_ = new IntProperty(
    "Offset Y", 16, "Vertical distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_y_property_->setMin(0);

  width_property_ = new IntProperty(
    "Width", 360, "Width of the graph [px].", this, SLOT(updateOverlayGeometry()), this);
  width_property_->setMin(80);
  width_property_->setMax(4096);
  height_property_ = new IntProperty(
    "Height", 150, "Height of the graph [px].", this, SLOT(updateOverlayGeometry()), this);
  height_property_->setMin(60);
  height_property_->setMax(4096);

  // The velocity axis begins at zero by default, so that a trajectory that stops reaches the
  // bottom of the graph.
  fix_y_min_property_ = new BoolProperty(
    "Fix Y Min", true,
    "Use a fixed lower end of the velocity axis. It follows the trajectory if this is off.", this,
    SLOT(requestRepaint()), this);
  fix_y_min_property_->setDisableChildrenIfFalse(true);
  y_min_property_ = new FloatProperty(
    "Y Min", 0.0, "Lower end of the velocity axis, in the unit of the velocity.",
    fix_y_min_property_, SLOT(requestRepaint()), this);
  fix_y_max_property_ = new BoolProperty(
    "Fix Y Max", false,
    "Use a fixed upper end of the velocity axis. It follows the trajectory if this is off, so "
    "the same velocity is not always at the same height.",
    this, SLOT(requestRepaint()), this);
  fix_y_max_property_->setDisableChildrenIfFalse(true);
  y_max_property_ = new FloatProperty(
    "Y Max", 20.0, "Upper end of the velocity axis, in the unit of the velocity.",
    fix_y_max_property_, SLOT(requestRepaint()), this);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.3, "Opacity of the dark backdrop. 0 shows only the line and labels.",
    this, SLOT(requestRepaint()), this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  line_width_property_ = new FloatProperty(
    "Line Width", 2.0, "Width of the line [px].", this, SLOT(requestRepaint()), this);
  line_width_property_->setMin(0.5);
  line_width_property_->setMax(10.0);

  font_size_property_ = new IntProperty(
    "Font Size", 12, "Size of the title and of the axis labels [px].", this, SLOT(requestRepaint()),
    this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  show_legend_property_ = new BoolProperty(
    "Show Legend", true,
    "Show the velocity of the first point of the trajectory as a number, in the top right corner "
    "of the graph.",
    this, SLOT(requestRepaint()), this);
}

TrajectoryVelocityOverlayDisplay::~TrajectoryVelocityOverlayDisplay()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void TrajectoryVelocityOverlayDisplay::onInitialize()
{
  topic_property_->initialize(context_->getRosNodeAbstraction());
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
    "TrajectoryVelocityOverlay" + std::to_string(instance_count++));
  // The texture has to exist before the overlay is shown for the first time, otherwise it does not
  // show.
  updateOverlayGeometry();
  overlay_->hide();
}

void TrajectoryVelocityOverlayDisplay::onEnable()
{
  subscribe();
  if (overlay_) {
    overlay_->show();
  }
  requestRepaint();
}

void TrajectoryVelocityOverlayDisplay::onDisable()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void TrajectoryVelocityOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  trajectory_.reset();
  requestRepaint();
}

void TrajectoryVelocityOverlayDisplay::updateTopic()
{
  if (!isEnabled()) {
    return;
  }
  unsubscribe();
  subscribe();
  requestRepaint();
}

void TrajectoryVelocityOverlayDisplay::subscribe()
{
  if (!node_ || subscription_) {
    return;
  }
  const std::string topic = topic_property_->getTopicStd();
  if (topic.empty()) {
    setStatus(StatusProperty::Warn, "Topic", "No topic is set.");
    return;
  }
  try {
    // The callback runs on the GUI thread, because RViz spins its node from the render loop. Only
    // the latest trajectory is shown, so the queue holds one message. Best effort matches a
    // publisher whether it publishes reliably or not.
    subscription_ = node_->create_subscription<Trajectory>(
      topic, rclcpp::QoS{1}.best_effort(), [this](const Trajectory::ConstSharedPtr message) {
        trajectory_ = message;
        trajectory_time_ = Clock::now();
        requestRepaint();
      });
    setStatus(StatusProperty::Warn, "Topic", "No message received.");
  } catch (const std::exception & e) {
    setStatus(
      StatusProperty::Error, "Topic",
      QString("Cannot subscribe to %1: %2").arg(topic.c_str()).arg(e.what()));
  }
}

void TrajectoryVelocityOverlayDisplay::unsubscribe()
{
  subscription_.reset();
  trajectory_.reset();
}

void TrajectoryVelocityOverlayDisplay::requestRepaint()
{
  needs_repaint_ = true;
  queueRender();
}

void TrajectoryVelocityOverlayDisplay::updateOverlayGeometry()
{
  if (!overlay_) {
    return;
  }

  using rviz_2d_overlay_plugins::HorizontalAlignment;
  using rviz_2d_overlay_plugins::VerticalAlignment;

  overlay_->updateTextureSize(width_property_->getInt(), height_property_->getInt());
  // setPosition() uses the dimensions for right/bottom alignment, so they are set first.
  overlay_->setDimensions(overlay_->getTextureWidth(), overlay_->getTextureHeight());

  const int anchor = anchor_property_->getOptionInt();
  const bool is_right = anchor == TOP_RIGHT || anchor == BOTTOM_RIGHT;
  const bool is_bottom = anchor == BOTTOM_LEFT || anchor == BOTTOM_RIGHT;
  overlay_->setPosition(
    offset_x_property_->getInt(), offset_y_property_->getInt(),
    is_right ? HorizontalAlignment::RIGHT : HorizontalAlignment::LEFT,
    is_bottom ? VerticalAlignment::BOTTOM : VerticalAlignment::TOP);

  // A resized texture is empty, so it is painted on the next frame.
  requestRepaint();
}

void TrajectoryVelocityOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  // A planner that stopped is not shown as if it still planned this.
  if (trajectory_ && Clock::now() - trajectory_time_ > trajectory_timeout) {
    trajectory_.reset();
    setStatus(StatusProperty::Warn, "Topic", "No message for 1 s.");
    requestRepaint();
  }
  if (!overlay_ || !needs_repaint_ || !overlay_->isTextureReady()) {
    return;
  }
  needs_repaint_ = false;

  const auto axis = static_cast<ProfileAxis>(x_axis_property_->getOptionInt());
  const bool is_time = axis == ProfileAxis::TIME;
  const bool is_kilometers_per_hour = unit_property_->getOptionInt() == KILOMETERS_PER_HOUR;
  const QString unit = is_kilometers_per_hour ? QStringLiteral("km/h") : QStringLiteral("m/s");

  GraphSeries series;
  series.label = unit;
  series.color = color_property_->getColor();
  if (trajectory_) {
    series.points = velocityProfile(*trajectory_, axis, is_kilometers_per_hour ? 3.6 : 1.0);
    if (trajectory_->points.empty()) {
      setStatus(StatusProperty::Warn, "Topic", "The trajectory has no points.");
    } else if (is_time && !hasTimeFromStart(*trajectory_)) {
      setStatus(
        StatusProperty::Warn, "Topic",
        "The points of the trajectory have no time_from_start. Set X Axis to Distance.");
    } else {
      setStatus(
        StatusProperty::Ok, "Topic",
        QString("%1 points, up to %2 %3")
          .arg(trajectory_->points.size())
          .arg(series.points.empty() ? 0.0 : series.points.back().x(), 0, 'f', 1)
          .arg(is_time ? "s" : "m"));
    }
  }

  // Without a horizon the axis ends where the trajectory ends. While there is no trajectory, the
  // axis stays as it was.
  if (horizon_property_->getFloat() > 0.0) {
    horizon_ = horizon_property_->getFloat();
  } else if (!series.points.empty() && series.points.back().x() > 0.0) {
    horizon_ = series.points.back().x();
  }

  GraphStyle style;
  style.title = title_property_->getString();
  if (!style.title.isEmpty()) {
    style.title += QStringLiteral(" [%1]").arg(unit);
  }
  style.x_axis = XAxis::AHEAD;
  style.time_window = horizon_;
  style.x_unit = is_time ? QStringLiteral("s") : QStringLiteral("m");
  style.x_origin_label = is_time ? QStringLiteral("now") : QStringLiteral("0m");
  style.background_alpha = background_alpha_property_->getFloat();
  style.line_width = line_width_property_->getFloat();
  style.font_size = font_size_property_->getInt();
  style.show_legend = show_legend_property_->getBool();
  style.legend_font_size = std::max(style.font_size - 2, 6);
  // A trajectory that slows down, which is what one looks for here, leaves this corner free.
  style.legend_position = LegendPosition::TOP_RIGHT;
  if (fix_y_min_property_->getBool()) {
    style.y_min = y_min_property_->getFloat();
  }
  if (fix_y_max_property_->getBool()) {
    style.y_max = y_max_property_->getFloat();
  }

  std::vector<GraphSeries> graph;
  graph.push_back(std::move(series));

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage image = buffer.getQImage(*overlay_);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawLineGraph(painter, QRectF(0.0, 0.0, image.width(), image.height()), graph, style);
}

}  // namespace autoware::line_graph_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::line_graph_overlay_rviz_plugin::TrajectoryVelocityOverlayDisplay, rviz_common::Display)
