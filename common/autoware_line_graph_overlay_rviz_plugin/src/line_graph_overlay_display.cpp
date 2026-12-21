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

#include "line_graph_overlay_display.hpp"

#include "line_graph_painter.hpp"

#include <QAbstractItemView>
#include <QComboBox>
#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <QStyle>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

constexpr int max_series_count = 8;
constexpr std::size_t max_sample_count = 200000;
constexpr auto maintenance_period = std::chrono::seconds(1);
// The graph is repainted at least this often so that the legend and property changes show promptly.
constexpr double max_repaint_period = 0.1;  // [s]
// The fields of a received message are collected at most this often, to keep the callback cheap.
constexpr auto field_scan_period = std::chrono::milliseconds(200);
constexpr std::size_t max_known_field_count = 2000;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

// Light colors that stay visible on the dark RViz background.
const std::vector<QColor> & seriesColors()
{
  static const std::vector<QColor> colors = {
    QColor(79, 195, 247),  QColor(255, 183, 77),  QColor(129, 199, 132), QColor(240, 98, 146),
    QColor(186, 104, 200), QColor(255, 241, 118), QColor(77, 208, 225),  QColor(224, 224, 224)};
  return colors;
}

/// @brief EditableEnumProperty whose drop-down list is wide enough to show long options in full.
///
/// Topic names and field paths are usually longer than the value column of the Displays panel,
/// and the default list elides them in the middle.
class WideEditableEnumProperty : public rviz_common::properties::EditableEnumProperty
{
public:
  using rviz_common::properties::EditableEnumProperty::EditableEnumProperty;

  QWidget * createEditor(QWidget * parent, const QStyleOptionViewItem & option) override
  {
    QWidget * editor = EditableEnumProperty::createEditor(parent, option);
    if (auto * combo_box = qobject_cast<QComboBox *>(editor)) {
      auto * view = combo_box->view();
      const int scroll_bar_width = combo_box->style()->pixelMetric(QStyle::PM_ScrollBarExtent);
      view->setMinimumWidth(view->sizeHintForColumn(0) + scroll_bar_width + 8);
    }
    return editor;
  }
};

rviz_common::properties::EnumProperty * createAxisProperty(
  const QString & description, rviz_common::properties::Property * parent)
{
  auto * property = new rviz_common::properties::EnumProperty("Axis", "Left", description, parent);
  property->addOption("Left", static_cast<int>(Axis::LEFT));
  property->addOption("Right", static_cast<int>(Axis::RIGHT));
  return property;
}

QString seriesName(const std::size_t index)
{
  return QString("Series %1").arg(index + 1);
}

/// @brief Returns the fully qualified topic name for the text typed into a Topic property.
std::string normalizeTopicName(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t");
  const std::string name = text.substr(first, last - first + 1);
  return name.front() == '/' ? name : "/" + name;
}
}  // namespace

LineGraphOverlayDisplay::LineGraphOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::StringProperty;

  title_property_ = new StringProperty(
    "Title", "", "Text shown above the graph. No room is taken for it if this is empty.", this);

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

  time_window_property_ =
    new FloatProperty("Time Window", 10.0, "Length of the time axis [s].", this);
  time_window_property_->setMin(0.1);

  fix_y_min_property_ = new BoolProperty(
    "Fix Y Min", false,
    "Use a fixed lower end of the left value axis. It follows the visible data if this is off.",
    this);
  fix_y_min_property_->setDisableChildrenIfFalse(true);
  y_min_property_ =
    new FloatProperty("Y Min", 0.0, "Lower end of the value axis.", fix_y_min_property_);
  fix_y_max_property_ = new BoolProperty(
    "Fix Y Max", false,
    "Use a fixed upper end of the left value axis. It follows the visible data if this is off.",
    this);
  fix_y_max_property_->setDisableChildrenIfFalse(true);
  y_max_property_ =
    new FloatProperty("Y Max", 1.0, "Upper end of the value axis.", fix_y_max_property_);

  // The right axis is only drawn if a series or a limit uses it.
  auto * right_axis_property = new rviz_common::properties::Property(
    "Right Axis", QVariant(),
    "Second value axis with a scale of its own, for lines of another unit or magnitude. It is "
    "shown when the Axis of a series or of a limit is set to Right.",
    this);
  fix_right_y_min_property_ = new BoolProperty(
    "Fix Y Min", false,
    "Use a fixed lower end of the right value axis. It follows the visible data if this is off.",
    right_axis_property);
  fix_right_y_min_property_->setDisableChildrenIfFalse(true);
  right_y_min_property_ = new FloatProperty(
    "Y Min", 0.0, "Lower end of the right value axis.", fix_right_y_min_property_);
  fix_right_y_max_property_ = new BoolProperty(
    "Fix Y Max", false,
    "Use a fixed upper end of the right value axis. It follows the visible data if this is off.",
    right_axis_property);
  fix_right_y_max_property_->setDisableChildrenIfFalse(true);
  right_y_max_property_ = new FloatProperty(
    "Y Max", 1.0, "Upper end of the right value axis.", fix_right_y_max_property_);

  upper_limit_ = createLimit("Upper Limit", 1.0, QColor(255, 82, 82));
  lower_limit_ = createLimit("Lower Limit", 0.0, QColor(255, 171, 64));

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.3, "Opacity of the dark backdrop. 0 shows only the lines and labels.",
    this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  line_width_property_ = new FloatProperty("Line Width", 2.0, "Width of the lines [px].", this);
  line_width_property_->setMin(0.5);
  line_width_property_->setMax(10.0);

  font_size_property_ =
    new IntProperty("Font Size", 12, "Size of the title and of the axis labels [px].", this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  show_legend_property_ = new BoolProperty(
    "Show Legend", true,
    "Show the label and the latest value of each line. The legend is drawn inside the graph, so "
    "it takes no room from it.",
    this);
  show_legend_property_->setDisableChildrenIfFalse(true);
  legend_font_size_property_ = new IntProperty(
    "Legend Font Size", 10,
    "Size of the legend and of the labels of the limit lines [px]. Set it to Font Size for a "
    "larger legend.",
    show_legend_property_);
  legend_font_size_property_->setMin(6);
  legend_font_size_property_->setMax(64);
  legend_position_property_ = new EnumProperty(
    "Legend Position", "Top Left", "Corner of the graph in which the legend is drawn.",
    show_legend_property_);
  legend_position_property_->addOption("Top Left", static_cast<int>(LegendPosition::TOP_LEFT));
  legend_position_property_->addOption("Top Right", static_cast<int>(LegendPosition::TOP_RIGHT));
  legend_position_property_->addOption(
    "Bottom Left", static_cast<int>(LegendPosition::BOTTOM_LEFT));
  legend_position_property_->addOption(
    "Bottom Right", static_cast<int>(LegendPosition::BOTTOM_RIGHT));

  series_count_property_ = new IntProperty(
    "Series Count", 1, "Number of lines in the graph.", this, SLOT(updateSeriesCount()), this);
  series_count_property_->setMin(1);
  series_count_property_->setMax(max_series_count);

  updateSeriesCount();
}

LineGraphOverlayDisplay::~LineGraphOverlayDisplay()
{
  sources_.clear();
  if (overlay_) {
    overlay_->hide();
  }
}

void LineGraphOverlayDisplay::load(const rviz_common::Config & config)
{
  // Property::load() only visits properties that already exist, and the series properties are
  // created from "Series Count".
  int series_count = 0;
  if (config.mapGetInt("Series Count", &series_count)) {
    series_count_property_->setInt(series_count);
  }
  rviz_common::Display::load(config);
}

void LineGraphOverlayDisplay::onInitialize()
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
    "LineGraphOverlay" + std::to_string(instance_count++));
  updateOverlayGeometry();
  overlay_->hide();
}

void LineGraphOverlayDisplay::onEnable()
{
  if (overlay_) {
    overlay_->show();
  }
  updateSeriesSources();
}

void LineGraphOverlayDisplay::onDisable()
{
  sources_.clear();
  for (const auto & series : series_) {
    clearSamples(*series);
  }
  if (overlay_) {
    overlay_->hide();
  }
}

void LineGraphOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  for (const auto & series : series_) {
    std::lock_guard<std::mutex> lock(series->mutex);
    series->samples.clear();
    series->last_value_valid = false;
  }
}

void LineGraphOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  if (!node_ || !overlay_ || !overlay_->isTextureReady()) {
    return;
  }

  // Topics may appear after RViz has started, so subscriptions are retried periodically.
  const auto wall_now = std::chrono::steady_clock::now();
  if (wall_now - last_maintenance_time_ >= maintenance_period) {
    last_maintenance_time_ = wall_now;
    subscribeSources();
    for (std::size_t i = 0; i < series_.size(); ++i) {
      updateStatus(*series_[i], i);
    }
  }

  // The graph scrolls by one pixel per `time_window / width`, and it does not change visibly in
  // less than that, so painting it on every frame would be wasted work for a long time window.
  const double time_window = time_window_property_->getFloat();
  const std::chrono::duration<double> repaint_period(
    std::min(time_window / std::max(overlay_->getTextureWidth(), 1u), max_repaint_period));
  if (wall_now - last_paint_time_ < repaint_period) {
    return;
  }
  last_paint_time_ = wall_now;

  const double now = node_->now().seconds();

  std::vector<GraphSeries> graph;
  graph.reserve(series_.size());
  for (const auto & series : series_) {
    GraphSeries graph_series;
    const QString label = series->label->getString();
    if (!label.isEmpty()) {
      graph_series.label = label;
    } else if (series->derivative->getBool()) {
      graph_series.label = QStringLiteral("d/dt ") + series->field->getString();
    } else {
      graph_series.label = series->field->getString();
    }
    graph_series.color = series->color->getColor();
    graph_series.axis = static_cast<Axis>(series->axis->getOptionInt());
    const double scale = series->scale->getFloat();
    {
      std::lock_guard<std::mutex> lock(series->mutex);
      auto & samples = series->samples;
      // One sample older than the window is kept so that the line reaches the left edge.
      while (samples.size() >= 2 && samples[1].time < now - time_window) {
        samples.pop_front();
      }
      graph_series.points.reserve(samples.size());
      for (const auto & sample : samples) {
        graph_series.points.emplace_back(sample.time - now, sample.value * scale);
      }
    }
    graph.push_back(std::move(graph_series));
  }

  GraphStyle style;
  style.title = title_property_->getString();
  style.time_window = time_window;
  style.background_alpha = background_alpha_property_->getFloat();
  style.line_width = line_width_property_->getFloat();
  style.font_size = font_size_property_->getInt();
  style.show_legend = show_legend_property_->getBool();
  style.legend_font_size = legend_font_size_property_->getInt();
  style.legend_position = static_cast<LegendPosition>(legend_position_property_->getOptionInt());
  for (const LimitProperties * limit : {&upper_limit_, &lower_limit_}) {
    if (limit->enabled->getBool()) {
      style.reference_lines.push_back(
        {limit->level->getFloat(), limit->label->getString(), limit->color->getColor(),
         static_cast<Axis>(limit->axis->getOptionInt())});
    }
  }
  if (fix_y_min_property_->getBool()) {
    style.y_min = y_min_property_->getFloat();
  }
  if (fix_y_max_property_->getBool()) {
    style.y_max = y_max_property_->getFloat();
  }
  if (fix_right_y_min_property_->getBool()) {
    style.right_y_min = right_y_min_property_->getFloat();
  }
  if (fix_right_y_max_property_->getBool()) {
    style.right_y_max = right_y_max_property_->getFloat();
  }

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage image = buffer.getQImage(*overlay_);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  drawLineGraph(painter, QRectF(0.0, 0.0, image.width(), image.height()), graph, style);
}

void LineGraphOverlayDisplay::updateOverlayGeometry()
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
  last_paint_time_ = {};
  queueRender();
}

void LineGraphOverlayDisplay::updateSeriesCount()
{
  const auto count =
    static_cast<std::size_t>(std::clamp(series_count_property_->getInt(), 1, max_series_count));

  while (series_.size() > count) {
    const auto series = series_.back();
    series_.pop_back();
    if (node_) {
      deleteStatus(seriesName(series_.size()));
    }
    delete series->group;  // also deletes the child properties
  }
  while (series_.size() < count) {
    series_.push_back(createSeries(series_.size()));
  }

  updateSeriesSources();
}

LineGraphOverlayDisplay::LimitProperties LineGraphOverlayDisplay::createLimit(
  const QString & name, const double level, const QColor & color)
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::ColorProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::StringProperty;

  LimitProperties limit;
  limit.enabled = new BoolProperty(
    name, false,
    "Draw a horizontal line at a value that the plotted values should respect. The value axis "
    "is extended to show the line unless that end of the axis is fixed.",
    this);
  limit.enabled->setDisableChildrenIfFalse(true);
  limit.level = new FloatProperty("Level", level, "Value of the line.", limit.enabled);
  limit.axis = createAxisProperty("Value axis that Level refers to.", limit.enabled);
  limit.label = new StringProperty(
    "Label", name, "Text shown at the right end of the line. It may be empty.", limit.enabled);
  limit.color = new ColorProperty("Color", color, "Color of the line.", limit.enabled);
  return limit;
}

std::shared_ptr<LineGraphOverlayDisplay::Series> LineGraphOverlayDisplay::createSeries(
  const std::size_t index)
{
  using rviz_common::properties::ColorProperty;
  using rviz_common::properties::EditableEnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::Property;
  using rviz_common::properties::StringProperty;

  // The first series plots the ego velocity so that a new display shows something right away.
  const bool is_first = index == 0;
  const auto & colors = seriesColors();

  auto series = std::make_shared<Series>();
  series->group = new Property(seriesName(index), QVariant(), "One line of the graph.", this);
  series->topic = new WideEditableEnumProperty(
    "Topic", is_first ? "/vehicle/status/velocity_status" : "",
    "Topic to plot. Any message type can be used.", series->group, SLOT(updateSeriesSources()),
    this);
  series->field = new WideEditableEnumProperty(
    "Field", is_first ? "longitudinal_velocity" : "",
    "Numeric field of the message, e.g. `twist.linear.x`, `data[0]` or "
    "`metric_array[name=obstacle_ttc/worst].value`. The list shows the fields received so far.",
    series->group, SLOT(updateSeriesSources()), this);
  series->axis = createAxisProperty(
    "Value axis that the line is plotted against. Use the right axis for a line of another unit "
    "or magnitude than the lines of the left axis.",
    series->group);
  series->derivative = new BoolProperty(
    "Derivative", false,
    "Plot the rate of change of the field per second instead of the field, e.g. the jerk for an "
    "acceleration. The time difference is taken from the stamp of the messages.",
    series->group, SLOT(updateSeriesSources()), this);
  series->derivative->setDisableChildrenIfFalse(true);
  series->derivative_window = new FloatProperty(
    "Window", 0.2,
    "Time span over which the rate of change is taken by the central difference, centered on "
    "each message [s]. A longer window gives a smoother line. The line ends half the window "
    "before the line of the field, because the rate at a message is only known once the messages "
    "after it have arrived. 0 takes the rate at a message from the messages next to it.",
    series->derivative, SLOT(updateSeriesSources()), this);
  series->derivative_window->setMin(0.0);
  // The values of the messages in the window are kept, so the window is limited.
  series->derivative_window->setMax(5.0);
  series->label = new StringProperty(
    "Label", "", "Text shown in the legend. The field is used if this is empty.", series->group);
  series->scale = new FloatProperty(
    "Scale", 1.0, "Factor applied to the value, e.g. 3.6 to show m/s as km/h.", series->group);
  series->color =
    new ColorProperty("Color", colors[index % colors.size()], "Color of the line.", series->group);

  connect(
    series->topic, &EditableEnumProperty::requestOptions, this,
    &LineGraphOverlayDisplay::fillTopicOptions);
  connect(
    series->field, &EditableEnumProperty::requestOptions, this,
    &LineGraphOverlayDisplay::fillFieldOptions);

  return series;
}

void LineGraphOverlayDisplay::updateSeriesSources()
{
  for (const auto & series : series_) {
    const std::string topic_name = normalizeTopicName(series->topic->getStdString());
    if (topic_name != series->topic_name) {
      series->topic_name = topic_name;
      clearSamples(*series);
    }

    const std::string field_text = series->field->getStdString();
    const bool is_derivative = series->derivative->getBool();
    const double rate_window = series->derivative_window->getFloat();
    std::lock_guard<std::mutex> lock(series->mutex);
    if (field_text != series->field_text || is_derivative != series->is_derivative) {
      series->field_text = field_text;
      series->path = parseFieldPath(field_text);
      series->is_derivative = is_derivative;
      series->rate_of_change.reset();
      series->samples.clear();
      series->last_value_valid = false;
    }
    series->rate_window = rate_window;
  }

  if (!node_) {
    return;
  }
  updateSources();
  subscribeSources();
  for (std::size_t i = 0; i < series_.size(); ++i) {
    updateStatus(*series_[i], i);
  }
}

void LineGraphOverlayDisplay::updateSources()
{
  std::map<std::string, std::vector<std::shared_ptr<Series>>> series_of_topic;
  if (isEnabled()) {
    for (const auto & series : series_) {
      if (!series->topic_name.empty()) {
        series_of_topic[series->topic_name].push_back(series);
      }
    }
  }

  // Destroying a source ends its subscription.
  for (auto it = sources_.begin(); it != sources_.end();) {
    it = series_of_topic.count(it->first) == 0 ? sources_.erase(it) : std::next(it);
  }
  for (auto & [topic_name, series] : series_of_topic) {
    auto & source = sources_[topic_name];
    if (!source) {
      source = std::make_shared<Source>();
    }
    std::lock_guard<std::mutex> lock(source->mutex);
    source->series = std::move(series);
  }
}

void LineGraphOverlayDisplay::subscribeSources()
{
  const bool is_any_waiting = std::any_of(
    sources_.begin(), sources_.end(), [](const auto & item) { return !item.second->subscription; });
  if (!is_any_waiting) {
    return;
  }

  // Querying the ROS graph is not cheap in a large system, so one result serves all sources.
  const TopicTypes topics = node_->get_topic_names_and_types();
  for (const auto & [topic_name, source] : sources_) {
    if (!source->subscription) {
      subscribe(topic_name, source, topics);
    }
  }
}

void LineGraphOverlayDisplay::subscribe(
  const std::string & topic_name, const std::shared_ptr<Source> & source_ptr,
  const TopicTypes & topics)
{
  Source & source = *source_ptr;
  const auto topic = topics.find(topic_name);
  if (topic == topics.end() || topic->second.empty()) {
    return;  // not advertised yet
  }
  const std::string & type = topic->second.front();
  if (type == source.failed_type) {
    return;
  }

  std::shared_ptr<MessageFieldReader> reader;
  try {
    reader = std::make_shared<MessageFieldReader>(type);
  } catch (const std::exception & e) {
    source.failed_type = type;
    source.error = "Cannot load the message type '" + type + "': " + e.what();
    return;
  }

  const std::weak_ptr<Source> weak_source = source_ptr;
  const auto clock = node_->get_clock();
  auto callback = [weak_source, reader,
                   clock](std::shared_ptr<rclcpp::SerializedMessage> serialized) {
    const auto source = weak_source.lock();
    if (!source) {
      return;
    }

    std::shared_ptr<const MessageFieldReader::Message> message;
    try {
      message = reader->deserialize(*serialized);
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(source->mutex);
      source->callback_error = e.what();
      return;
    }
    const double now = clock->now().seconds();
    // RViz runs the callbacks of the messages that arrived since the last frame in one go, so the
    // time of reception is the same for several messages and is no base for a rate of change.
    const double stamp = reader->readStamp(*message).value_or(now);

    std::lock_guard<std::mutex> lock(source->mutex);
    source->callback_error.clear();

    for (const auto & series : source->series) {
      std::lock_guard<std::mutex> series_lock(series->mutex);
      // A message without the value is stored as NaN so that the line is broken there.
      double value = std::numeric_limits<double>::quiet_NaN();
      if (series->path) {
        value = reader->read(*message, *series->path).value_or(value);
      }
      series->is_message_received = true;
      series->last_value_valid = std::isfinite(value);
      double time = now;
      if (series->is_derivative && std::isfinite(value)) {
        // The rate is the one of an earlier message, so it is placed at the time of that message.
        const auto rate = series->rate_of_change.update(stamp, value, now, series->rate_window);
        if (!rate) {
          continue;  // not known yet
        }
        time = rate->time;
        value = rate->rate;
      } else if (series->is_derivative) {
        // Without a value the rate starts over and the line is broken like the one of the field.
        series->rate_of_change.reset();
      }
      // The clock went back, e.g. a rosbag was restarted.
      if (!series->samples.empty() && time < series->samples.back().time) {
        series->samples.clear();
      }
      if (series->samples.size() >= max_sample_count) {
        series->samples.pop_front();
      }
      series->samples.push_back({time, value});
    }

    const auto wall_now = std::chrono::steady_clock::now();
    if (
      wall_now - source->last_field_scan_time >= field_scan_period &&
      source->known_fields.size() < max_known_field_count) {
      source->last_field_scan_time = wall_now;
      for (auto & field : reader->listNumericFields(message.get())) {
        source->known_fields.insert(std::move(field));
      }
    }
  };

  try {
    // Best effort is compatible with both reliable and best effort publishers.
    source.subscription = node_->create_generic_subscription(
      topic_name, type, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(), callback);
  } catch (const std::exception & e) {
    source.failed_type = type;
    source.error = "Cannot subscribe to '" + topic_name + "': " + e.what();
    return;
  }
  source.reader = reader;
  source.error.clear();
}

void LineGraphOverlayDisplay::clearSamples(Series & series)
{
  std::lock_guard<std::mutex> lock(series.mutex);
  series.samples.clear();
  series.rate_of_change.reset();
  series.is_message_received = false;
  series.last_value_valid = false;
}

void LineGraphOverlayDisplay::updateStatus(Series & series, const std::size_t index)
{
  const QString name = seriesName(index);

  if (series.topic_name.empty()) {
    setStatus(StatusProperty::Warn, name, "Topic is not set.");
    return;
  }
  const auto source_it = sources_.find(series.topic_name);
  if (source_it == sources_.end() || !source_it->second->subscription) {
    if (source_it == sources_.end() || source_it->second->error.empty()) {
      setStatus(
        StatusProperty::Warn, name,
        QString("Waiting for topic '%1'.").arg(QString::fromStdString(series.topic_name)));
    } else {
      setStatus(StatusProperty::Error, name, QString::fromStdString(source_it->second->error));
    }
    return;
  }
  Source & source = *source_it->second;

  const QString type = QString::fromStdString(source.reader->typeName());
  std::string callback_error;
  {
    std::lock_guard<std::mutex> lock(source.mutex);
    callback_error = source.callback_error;
  }
  std::lock_guard<std::mutex> lock(series.mutex);
  if (!callback_error.empty()) {
    setStatus(StatusProperty::Error, name, QString::fromStdString(callback_error));
  } else if (series.field_text.empty()) {
    setStatus(StatusProperty::Warn, name, "Field is not set. Pick one from the Field list.");
  } else if (!series.path) {
    setStatus(
      StatusProperty::Error, name,
      QString("Invalid field '%1'.").arg(QString::fromStdString(series.field_text)));
  } else if (!series.is_message_received) {
    setStatus(StatusProperty::Warn, name, QString("No message received yet (%1).").arg(type));
  } else if (!series.last_value_valid) {
    setStatus(
      StatusProperty::Warn, name,
      QString("'%1' is not a number in the latest message (%2).")
        .arg(QString::fromStdString(series.field_text), type));
  } else {
    setStatus(StatusProperty::Ok, name, type);
  }
}

void LineGraphOverlayDisplay::fillTopicOptions(
  rviz_common::properties::EditableEnumProperty * property)
{
  property->clearOptions();
  if (!node_) {
    return;
  }
  for (const auto & [name, types] : node_->get_topic_names_and_types()) {
    (void)types;
    property->addOptionStd(name);
  }
  property->sortOptions();
}

void LineGraphOverlayDisplay::fillFieldOptions(
  rviz_common::properties::EditableEnumProperty * property)
{
  property->clearOptions();
  for (const auto & series : series_) {
    if (series->field != property) {
      continue;
    }
    if (node_) {
      subscribeSources();
    }
    const auto source_it = sources_.find(series->topic_name);
    if (source_it == sources_.end() || !source_it->second->reader) {
      return;
    }
    Source & source = *source_it->second;

    std::vector<std::string> fields;
    {
      std::lock_guard<std::mutex> lock(source.mutex);
      fields.assign(source.known_fields.begin(), source.known_fields.end());
    }
    if (fields.empty()) {
      // Nothing was received yet, so only the structure of the message type can be shown.
      fields = source.reader->listNumericFields();
    }
    for (const auto & field : fields) {
      property->addOptionStd(field);
    }
    return;
  }
}

}  // namespace autoware::line_graph_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::line_graph_overlay_rviz_plugin::LineGraphOverlayDisplay, rviz_common::Display)
