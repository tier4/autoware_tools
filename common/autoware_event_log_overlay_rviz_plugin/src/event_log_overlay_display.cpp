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

#include "event_log_overlay_display.hpp"

#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>
#include <autoware_internal_planning_msgs/msg/scored_candidate_trajectories.hpp>

#include <algorithm>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

constexpr char planning_factor_type[] = "autoware_internal_planning_msgs/msg/PlanningFactorArray";
constexpr std::chrono::seconds maintenance_period{1};

/// Messages that are kept until they are handled, which is once per frame. The messages of a
/// frame that takes long would be dropped from a short queue, and with them an event that lasts
/// a few messages, e.g. a tap on the brake of 0.1 s. This holds several seconds of a topic of
/// 100 Hz.
constexpr std::size_t queue_depth = 500;
/// Time that the messages of a frame may take. They take far less unless the display was held
/// up, and what is left then is handled with the next frames.
constexpr std::chrono::milliseconds message_budget{20};

std::optional<double> toSeconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec == 0 && stamp.nanosec == 0) {
    return std::nullopt;
  }
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}
}  // namespace

EventLogOverlayDisplay::EventLogOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::StringProperty;

  override_source_.type = EventType::OVERRIDE;
  override_source_.status_name = "Override";
  override_source_.fallback_detail = "override";
  override_source_.is_required = true;
  optimizer_source_.type = EventType::OPTIMIZER;
  optimizer_source_.status_name = "Optimizer";
  optimizer_source_.fallback_detail = "fired";

  override_topic_property_ = new StringProperty(
    "Override Topic", "/vehicle/status/override_status",
    "OR: topic with the override report of the vehicle. Each of its flags that turns on is an "
    "event, e.g. brake. The type of the topic is looked up when it is advertised, so it can be "
    "that of any vehicle. Empty to leave these events out.",
    this, SLOT(updateSources()), this);
  mrm_topic_property_ = new StringProperty(
    "MRM Topic", "/api/fail_safe/mrm_state",
    "MRM: topic with the autoware_adapi_v1_msgs/msg/MrmState. An MRM that begins to operate, "
    "succeeds or fails is an event, with the number and the name of its behavior. Empty to leave "
    "these events out.",
    this, SLOT(updateSources()), this);

  operation_topic_property_ = new StringProperty(
    "Operation Mode Topic", "/api/operation_mode/state",
    "OP: topic with the autoware_adapi_v1_msgs/msg/OperationModeState. It is an event when the "
    "vehicle begins to drive autonomously, e.g. again after an override: the mode is autonomous, "
    "Autoware controls the vehicle and the change is completed. Empty to leave these events out.",
    this, SLOT(updateSources()), this);

  planner_property_ = new BoolProperty(
    "Planner Switch", true,
    "PLN: log when the trajectory of another planner is selected, e.g. MLPlanner \u2192 "
    "SafetyPlanner.",
    this, SLOT(updateSources()), this);
  planner_topic_property_ = new StringProperty(
    "Topic", "/planning/trajectory_selector/trajectory_selector_node/output/scored_trajectories",
    "Topic with the autoware_internal_planning_msgs/msg/ScoredCandidateTrajectories of the "
    "trajectory selector. The planner of the candidate with the highest score is the selected "
    "one.",
    planner_property_, SLOT(updateSources()), this);

  modifier_property_ = new BoolProperty(
    "Modifier", true,
    "MOD: log when a trajectory modifier begins to act on the trajectory, e.g. obstacle_stop.",
    this, SLOT(updateSources()), this);
  modifier_prefix_property_ = new StringProperty(
    "Topic Prefix", "/planning/planning_factors/modifier_",
    "Beginning of the topics with the autoware_internal_planning_msgs/msg/PlanningFactorArray of "
    "the modifiers. A modifier acts while it publishes a planning factor.",
    modifier_property_, SLOT(updateSources()), this);

  optimizer_property_ = new BoolProperty(
    "Optimizer", true, "OPT: log when a trajectory optimizer begins to act on the trajectory.",
    this, SLOT(updateSources()), this);
  optimizer_topic_property_ = new StringProperty(
    "Topic", "/planning/trajectory_generator/trajectory_processor/debug/mppi/enabled",
    "Topic with a flag that is on while the optimizer acts, e.g. a std_msgs/msg/Bool. The type "
    "of the topic is looked up when it is advertised.",
    optimizer_property_, SLOT(updateSources()), this);

  anchor_property_ = new EnumProperty(
    "Anchor", "Bottom Right", "Corner of the 3D view the overlay is attached to.", this,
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
    "Width", 360, "Width of the overlay [px]. A detail that does not fit is shortened.", this,
    SLOT(requestRepaint()), this);
  width_property_->setMin(120);
  width_property_->setMax(4096);

  rows_property_ = new IntProperty(
    "Rows", 6,
    "Rows of the log, which shows the latest events. The overlay has room for them whether "
    "there are events or not, so that it keeps its size.",
    this, SLOT(requestRepaint()), this);
  rows_property_->setMin(1);
  rows_property_->setMax(50);

  font_size_property_ = new IntProperty(
    "Font Size", 11, "Size of the text [px]. The rows follow it.", this, SLOT(requestRepaint()),
    this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.5, "Opacity of the dark backdrop. 0 shows only the log.", this,
    SLOT(requestRepaint()), this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  fade_after_property_ = new FloatProperty(
    "Fade After", 10.0,
    "Age after which an event is drawn fainter [s], so that the recent ones stand out. 0 draws "
    "every event in full.",
    this, SLOT(requestRepaint()), this);
  fade_after_property_->setMin(0.0);
}

EventLogOverlayDisplay::~EventLogOverlayDisplay()
{
  unsubscribe();
  // The executor lets go of the group before the group goes with the display.
  if (executor_ && callback_group_) {
    executor_->remove_callback_group(callback_group_);
  }
  executor_.reset();
  if (overlay_) {
    overlay_->hide();
  }
}

void EventLogOverlayDisplay::onInitialize()
{
  node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
  // The group is not added to the executor of RViz with the node.
  callback_group_ =
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_callback_group(callback_group_, node_->get_node_base_interface());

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
    "EventLogOverlay" + std::to_string(instance_count++));
  // The texture has to exist before the overlay is shown for the first time, otherwise it does not
  // show. It is resized when the overlay is painted.
  overlay_size_ = QSize(1, 1);
  overlay_->updateTextureSize(overlay_size_.width(), overlay_size_.height());
  updateOverlayGeometry();
  overlay_->hide();
}

void EventLogOverlayDisplay::onEnable()
{
  subscribe();
  if (overlay_) {
    overlay_->show();
  }
  requestRepaint();
}

void EventLogOverlayDisplay::onDisable()
{
  unsubscribe();
  if (overlay_) {
    overlay_->hide();
  }
}

void EventLogOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  // The states of the sources are forgotten with the events, so that what is on is logged again.
  log_.clear();
  latest_stamp_ = 0.0;
  if (isEnabled()) {
    unsubscribe();
    subscribe();
  }
  requestRepaint();
}

void EventLogOverlayDisplay::updateSources()
{
  if (isEnabled()) {
    unsubscribe();
    subscribe();
  }
  requestRepaint();
}

void EventLogOverlayDisplay::subscribe()
{
  if (!node_) {
    return;
  }
  using autoware_adapi_v1_msgs::srv::ListMrmDescription;
  using autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories;

  override_source_.topic = override_topic_property_->getStdString();
  optimizer_source_.topic =
    optimizer_property_->getBool() ? optimizer_topic_property_->getStdString() : std::string();

  if (!mrm_topic_property_->getStdString().empty()) {
    mrm_names_client_ =
      node_->create_client<ListMrmDescription>("/api/fail_safe/list_mrm_description");
  }

  if (!planner_property_->getBool()) {
    setStatus(StatusProperty::Ok, "Planner Switch", "Left out.");
  } else {
    planner_subscription_ = node_->create_subscription<ScoredCandidateTrajectories>(
      planner_topic_property_->getStdString(), rclcpp::QoS{queue_depth},
      [this](const ScoredCandidateTrajectories::ConstSharedPtr message) {
        // The message has no stamp of its own, so that of its first candidate is taken.
        std::optional<double> stamp;
        if (!message->scored_candidate_trajectories.empty()) {
          stamp = toSeconds(
            message->scored_candidate_trajectories.front().candidate_trajectory.header.stamp);
        }
        noteStamp(stamp);
        const auto name = activeGeneratorName(*message);
        const std::string planner =
          !name ? std::string() : (name->empty() ? "unknown" : generatorLabel(*name));
        setStatus(
          StatusProperty::Ok, "Planner Switch",
          QString("Selected: %1").arg(planner.empty() ? "none" : planner.c_str()));
        if (const auto detail = planner_detector_.update(planner)) {
          addEvent(EventType::PLANNER, stamp, *detail);
        }
      },
      subscriptionOptions());
    setStatus(StatusProperty::Ok, "Planner Switch", "No message received.");
  }

  if (!modifier_property_->getBool()) {
    setStatus(StatusProperty::Ok, "Modifier", "Left out.");
  }
  connectSources();
}

void EventLogOverlayDisplay::unsubscribe()
{
  for (FlagSource * source : {&override_source_, &optimizer_source_}) {
    source->subscription.reset();
    source->reader.reset();
    source->labels.clear();
    source->detector.reset();
    source->has_failed = false;
  }
  operation_subscription_.reset();
  operation_detector_.reset();
  mrm_subscription_.reset();
  mrm_detector_.reset();
  mrm_names_client_.reset();
  is_mrm_names_requested_ = false;
  planner_subscription_.reset();
  planner_detector_.reset();
  modifier_sources_.clear();
}

void EventLogOverlayDisplay::connectSources()
{
  last_maintenance_time_ = std::chrono::steady_clock::now();
  if (!node_) {
    return;
  }
  const TopicTypes topics = node_->get_topic_names_and_types();
  connectFlagSource(override_source_, topics);
  connectFlagSource(optimizer_source_, topics);
  connectStates(topics);
  if (modifier_property_->getBool()) {
    connectModifiers(topics);
  }
  requestMrmNames();
}

void EventLogOverlayDisplay::connectFlagSource(FlagSource & source, const TopicTypes & topics)
{
  if (source.subscription || source.has_failed) {
    return;
  }
  if (source.topic.empty()) {
    setStatus(StatusProperty::Ok, source.status_name, "Left out.");
    return;
  }
  const auto found = topics.find(source.topic);
  if (found == topics.end() || found->second.empty()) {
    // The log is expected to have the overrides, so their absence is a warning.
    setStatus(
      source.is_required ? StatusProperty::Warn : StatusProperty::Ok, source.status_name,
      "The topic is not advertised.");
    return;
  }

  const std::string & type = found->second.front();
  try {
    source.reader = std::make_unique<FlagReader>(type);
    source.labels.clear();
    for (const auto & path : source.reader->fieldPaths()) {
      source.labels.push_back(flagLabel(path));
    }
    if (source.labels.empty()) {
      throw std::runtime_error("'" + type + "' has no flag");
    }
    FlagSource * target = &source;
    source.subscription = node_->create_generic_subscription(
      source.topic, type, qosLike(source.topic),
      [this, target](std::shared_ptr<rclcpp::SerializedMessage> serialized) {
        const auto sample = target->reader ? target->reader->read(*serialized) : std::nullopt;
        if (!sample) {
          return;
        }
        noteStamp(sample->stamp);
        for (const std::size_t index : target->detector.update(sample->flags)) {
          const std::string & label = target->labels[index];
          addEvent(target->type, sample->stamp, label.empty() ? target->fallback_detail : label);
        }
      },
      subscriptionOptions());
    setStatus(
      StatusProperty::Ok, source.status_name,
      QString("%1 flags of %2").arg(source.labels.size()).arg(type.c_str()));
  } catch (const std::exception & e) {
    // It is not tried again until the topic is set again, so that the error stays to be read.
    source.reader.reset();
    source.has_failed = true;
    setStatus(
      StatusProperty::Error, source.status_name,
      QString("Cannot read the topic: %1").arg(e.what()));
  }
}

void EventLogOverlayDisplay::connectStates(const TopicTypes & topics)
{
  using autoware_adapi_v1_msgs::msg::MrmState;
  using autoware_adapi_v1_msgs::msg::OperationModeState;

  // A state of the AD API is kept for late joiners, and the same state inside of Autoware is
  // published periodically. A subscription only matches one of them, so it is made with the QoS
  // of the publishers, once there are any.
  const auto connect = [this, &topics](
                         rclcpp::SubscriptionBase::SharedPtr & subscription,
                         const std::string & topic, const QString & name, const auto & subscribe) {
    if (subscription) {
      return;
    }
    if (topic.empty()) {
      setStatus(StatusProperty::Ok, name, "Left out.");
    } else if (topics.count(topic) == 0) {
      setStatus(StatusProperty::Warn, name, "The topic is not advertised.");
    } else {
      try {
        subscription = subscribe(topic, qosLike(topic));
        setStatus(StatusProperty::Warn, name, "No message received.");
      } catch (const std::exception & e) {
        setStatus(StatusProperty::Error, name, QString("Cannot subscribe: %1").arg(e.what()));
      }
    }
  };

  connect(
    operation_subscription_, operation_topic_property_->getStdString(), "Operation Mode",
    [this](const std::string & topic, const rclcpp::QoS & qos) {
      return node_->create_subscription<OperationModeState>(
        topic, qos,
        [this](const OperationModeState::ConstSharedPtr message) {
          const auto stamp = toSeconds(message->stamp);
          noteStamp(stamp);
          setStatus(StatusProperty::Ok, "Operation Mode", "Receiving.");
          const bool is_autonomous = isDrivingAutonomously(
            message->mode, message->is_autoware_control_enabled, message->is_in_transition);
          if (!operation_detector_.update({is_autonomous}).empty()) {
            addEvent(EventType::OPERATION, stamp, "AUTO");
          }
        },
        subscriptionOptions());
    });
  connect(
    mrm_subscription_, mrm_topic_property_->getStdString(), "MRM",
    [this](const std::string & topic, const rclcpp::QoS & qos) {
      return node_->create_subscription<MrmState>(
        topic, qos,
        [this](const MrmState::ConstSharedPtr message) {
          const auto stamp = toSeconds(message->stamp);
          noteStamp(stamp);
          setStatus(StatusProperty::Ok, "MRM", "Receiving.");
          if (const auto change = mrm_detector_.update(message->state, message->behavior)) {
            addEvent(EventType::MRM, stamp, mrmDetail(*change, mrm_names_));
          }
        },
        subscriptionOptions());
    });
}

void EventLogOverlayDisplay::connectModifiers(const TopicTypes & topics)
{
  using autoware_internal_planning_msgs::msg::PlanningFactorArray;

  const std::string prefix = modifier_prefix_property_->getStdString();
  if (prefix.empty()) {
    setStatus(StatusProperty::Ok, "Modifier", "Left out.");
    return;
  }
  for (const auto & [topic, types] : topics) {
    if (
      topic.compare(0, prefix.size(), prefix) != 0 || modifier_sources_.count(topic) != 0 ||
      std::find(types.begin(), types.end(), planning_factor_type) == types.end()) {
      continue;
    }
    ModifierSource & source = modifier_sources_[topic];
    ModifierSource * target = &source;
    const std::string name = modifierLabel(topic);
    source.subscription = node_->create_subscription<PlanningFactorArray>(
      topic, rclcpp::QoS{queue_depth},
      [this, target, name](const PlanningFactorArray::ConstSharedPtr message) {
        const auto stamp = toSeconds(message->header.stamp);
        noteStamp(stamp);
        if (!target->detector.update({!message->factors.empty()}).empty()) {
          const std::string behavior = planningBehaviorLabel(message->factors.front().behavior);
          addEvent(EventType::MODIFIER, stamp, behavior.empty() ? name : name + ": " + behavior);
        }
      },
      subscriptionOptions());
  }
  setStatus(StatusProperty::Ok, "Modifier", QString("%1 modifiers").arg(modifier_sources_.size()));
}

void EventLogOverlayDisplay::requestMrmNames()
{
  using autoware_adapi_v1_msgs::srv::ListMrmDescription;

  // The AD API describes the behaviors that a vehicle adds to those of the AD API. It is asked
  // once the service is there, which it is not while a recording is played.
  if (!mrm_names_client_ || is_mrm_names_requested_ || !mrm_names_client_->service_is_ready()) {
    return;
  }
  is_mrm_names_requested_ = true;
  mrm_names_client_->async_send_request(
    std::make_shared<ListMrmDescription::Request>(),
    [this](rclcpp::Client<ListMrmDescription>::SharedFuture future) {
      for (const auto & description : future.get()->descriptions) {
        if (!description.name.empty()) {
          mrm_names_[description.behavior] = description.name;
        }
      }
    });
}

rclcpp::SubscriptionOptions EventLogOverlayDisplay::subscriptionOptions() const
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  return options;
}

void EventLogOverlayDisplay::handleMessages()
{
  if (!executor_) {
    return;
  }
  // The callbacks run here, on the GUI thread, like those that RViz handles.
  try {
    executor_->spin_all(message_budget);
  } catch (const std::exception & e) {
    setStatus(StatusProperty::Error, "Messages", QString("Cannot handle them: %1").arg(e.what()));
  }
}

rclcpp::QoS EventLogOverlayDisplay::qosLike(const std::string & topic) const
{
  rclcpp::QoS qos{queue_depth};
  const auto publishers = node_->get_publishers_info_by_topic(topic);
  if (publishers.empty()) {
    return qos;
  }
  bool is_any_best_effort = false;
  bool are_all_transient_local = true;
  for (const auto & publisher : publishers) {
    const auto & profile = publisher.qos_profile();
    is_any_best_effort |= profile.reliability() == rclcpp::ReliabilityPolicy::BestEffort;
    are_all_transient_local &= profile.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  }
  // A reliable subscription does not match a best effort publisher, and a transient local one
  // does not match a volatile publisher.
  if (is_any_best_effort) {
    qos.best_effort();
  }
  if (are_all_transient_local) {
    qos.transient_local();
  }
  return qos;
}

void EventLogOverlayDisplay::noteStamp(const std::optional<double> & stamp)
{
  if (stamp && *stamp > latest_stamp_) {
    latest_stamp_ = *stamp;
  }
}

double EventLogOverlayDisplay::now() const
{
  // The time of the data, so that the events of a recording have the times and the ages of the
  // recording. Without a stamp so far it is the time of the node.
  return latest_stamp_ > 0.0 ? latest_stamp_ : (node_ ? node_->now().seconds() : 0.0);
}

void EventLogOverlayDisplay::addEvent(
  const EventType type, const std::optional<double> & stamp, const std::string & detail)
{
  log_.add(type, stamp ? *stamp : now(), detail);
  requestRepaint();
}

void EventLogOverlayDisplay::requestRepaint()
{
  needs_repaint_ = true;
  queueRender();
}

void EventLogOverlayDisplay::updateOverlayGeometry()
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

void EventLogOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  handleMessages();
  if (
    isEnabled() && std::chrono::steady_clock::now() - last_maintenance_time_ > maintenance_period) {
    connectSources();
    // The events get older, which is drawn.
    needs_repaint_ |= log_.size() > 0;
  }
  if (!overlay_ || !needs_repaint_) {
    return;
  }

  EventLogStyle style;
  style.width = width_property_->getInt();
  style.rows = rows_property_->getInt();
  style.font_size = font_size_property_->getInt();
  style.background_alpha = background_alpha_property_->getFloat();
  style.fade_after = fade_after_property_->getFloat();
  style.now = now();

  const QSize size = measureEventLog(style).expandedTo(QSize(1, 1));
  if (size != overlay_size_) {
    overlay_size_ = size;
    overlay_->updateTextureSize(size.width(), size.height());
    updateOverlayGeometry();
  }
  if (!overlay_->isTextureReady()) {
    return;
  }
  needs_repaint_ = false;

  // The types that are turned off are hidden, also the events that were logged before.
  std::set<EventType> hidden;
  if (!planner_property_->getBool()) {
    hidden.insert(EventType::PLANNER);
  }
  if (!modifier_property_->getBool()) {
    hidden.insert(EventType::MODIFIER);
  }
  if (!optimizer_property_->getBool()) {
    hidden.insert(EventType::OPTIMIZER);
  }
  const auto events = log_.latest(static_cast<std::size_t>(style.rows), hidden);

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage image = buffer.getQImage(*overlay_);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawEventLog(painter, events, style);
}

}  // namespace autoware::event_log_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::event_log_overlay_rviz_plugin::EventLogOverlayDisplay, rviz_common::Display)
