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
#include <QImage>
#include <QPainter>
#include <QStyle>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <algorithm>
#include <cmath>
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
    new FloatProperty("Time Window", 20.0, "Length of the time axis [s].", this);
  time_window_property_->setMin(0.1);

  auto_y_range_property_ = new BoolProperty(
    "Auto Y Range", true, "Fit the value axis to the visible data.", this, SLOT(updateYRangeMode()),
    this);
  y_min_property_ =
    new FloatProperty("Y Min", 0.0, "Lower end of the value axis.", auto_y_range_property_);
  y_max_property_ =
    new FloatProperty("Y Max", 1.0, "Upper end of the value axis.", auto_y_range_property_);

  background_alpha_property_ = new FloatProperty(
    "Background Alpha", 0.3, "Opacity of the dark backdrop. 0 shows only the lines and labels.",
    this);
  background_alpha_property_->setMin(0.0);
  background_alpha_property_->setMax(1.0);

  line_width_property_ = new FloatProperty("Line Width", 2.0, "Width of the lines [px].", this);
  line_width_property_->setMin(0.5);
  line_width_property_->setMax(10.0);

  font_size_property_ = new IntProperty("Font Size", 12, "Size of the labels [px].", this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(64);

  series_count_property_ = new IntProperty(
    "Series Count", 1, "Number of lines in the graph.", this, SLOT(updateSeriesCount()), this);
  series_count_property_->setMin(1);
  series_count_property_->setMax(max_series_count);

  updateYRangeMode();
  updateSeriesCount();
}

LineGraphOverlayDisplay::~LineGraphOverlayDisplay()
{
  for (const auto & series : series_) {
    series->subscription.reset();
  }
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
  // translucent areas more opaque, so the instances of this display share a single call.
  static bool is_overlay_system_prepared = false;
  if (!is_overlay_system_prepared) {
    rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
    is_overlay_system_prepared = true;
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
  for (const auto & series : series_) {
    unsubscribe(*series);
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
    for (std::size_t i = 0; i < series_.size(); ++i) {
      if (!series_[i]->subscription) {
        subscribe(series_[i]);
      }
      updateStatus(*series_[i], i);
    }
  }

  const double now = node_->now().seconds();
  const double time_window = time_window_property_->getFloat();

  std::vector<GraphSeries> graph;
  graph.reserve(series_.size());
  for (const auto & series : series_) {
    GraphSeries graph_series;
    const QString label = series->label->getString();
    graph_series.label = label.isEmpty() ? series->field->getString() : label;
    graph_series.color = series->color->getColor();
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
  style.time_window = time_window;
  style.background_alpha = background_alpha_property_->getFloat();
  style.line_width = line_width_property_->getFloat();
  style.font_size = font_size_property_->getInt();
  style.auto_y_range = auto_y_range_property_->getBool();
  style.y_min = y_min_property_->getFloat();
  style.y_max = y_max_property_->getFloat();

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

  queueRender();
}

void LineGraphOverlayDisplay::updateYRangeMode()
{
  const bool is_auto = auto_y_range_property_->getBool();
  y_min_property_->setHidden(is_auto);
  y_max_property_->setHidden(is_auto);
}

void LineGraphOverlayDisplay::updateSeriesCount()
{
  const auto count =
    static_cast<std::size_t>(std::clamp(series_count_property_->getInt(), 1, max_series_count));

  while (series_.size() > count) {
    const auto series = series_.back();
    series_.pop_back();
    unsubscribe(*series);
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
  for (std::size_t i = 0; i < series_.size(); ++i) {
    const auto & series = series_[i];

    const std::string topic_name = normalizeTopicName(series->topic->getStdString());
    if (topic_name != series->topic_name) {
      unsubscribe(*series);
      series->topic_name = topic_name;
    }

    const std::string field_text = series->field->getStdString();
    {
      std::lock_guard<std::mutex> lock(series->mutex);
      if (field_text != series->field_text) {
        series->field_text = field_text;
        series->path = parseFieldPath(field_text);
        series->samples.clear();
        series->last_value_valid = false;
      }
    }

    if (!node_) {
      continue;
    }
    if (isEnabled() && !series->subscription) {
      subscribe(series);
    }
    updateStatus(*series, i);
  }
}

void LineGraphOverlayDisplay::subscribe(const std::shared_ptr<Series> & series)
{
  if (!node_ || series->topic_name.empty()) {
    return;
  }

  const auto topics = node_->get_topic_names_and_types();
  const auto topic = topics.find(series->topic_name);
  if (topic == topics.end() || topic->second.empty()) {
    return;  // not advertised yet
  }
  const std::string & type = topic->second.front();
  if (type == series->failed_type) {
    return;
  }

  std::shared_ptr<MessageFieldReader> reader;
  try {
    reader = std::make_shared<MessageFieldReader>(type);
  } catch (const std::exception & e) {
    series->failed_type = type;
    series->error = "Cannot load the message type '" + type + "': " + e.what();
    return;
  }

  const std::weak_ptr<Series> weak_series = series;
  const auto clock = node_->get_clock();
  auto callback = [weak_series, reader,
                   clock](std::shared_ptr<rclcpp::SerializedMessage> serialized) {
    const auto series = weak_series.lock();
    if (!series) {
      return;
    }

    std::shared_ptr<const MessageFieldReader::Message> message;
    try {
      message = reader->deserialize(*serialized);
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(series->mutex);
      series->callback_error = e.what();
      return;
    }
    const double now = clock->now().seconds();

    std::lock_guard<std::mutex> lock(series->mutex);
    // A message without the value is stored as NaN so that the line is broken there.
    double value = std::numeric_limits<double>::quiet_NaN();
    if (series->path) {
      value = reader->read(*message, *series->path).value_or(value);
    }
    // The clock went back, e.g. a rosbag was restarted.
    if (!series->samples.empty() && now < series->samples.back().time) {
      series->samples.clear();
    }
    if (series->samples.size() >= max_sample_count) {
      series->samples.pop_front();
    }
    series->samples.push_back({now, value});
    series->is_message_received = true;
    series->last_value_valid = std::isfinite(value);
    series->callback_error.clear();

    const auto wall_now = std::chrono::steady_clock::now();
    if (
      wall_now - series->last_field_scan_time >= field_scan_period &&
      series->known_fields.size() < max_known_field_count) {
      series->last_field_scan_time = wall_now;
      for (auto & field : reader->listNumericFields(message.get())) {
        series->known_fields.insert(std::move(field));
      }
    }
  };

  try {
    // Best effort is compatible with both reliable and best effort publishers.
    series->subscription = node_->create_generic_subscription(
      series->topic_name, type, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(), callback);
  } catch (const std::exception & e) {
    series->failed_type = type;
    series->error = "Cannot subscribe to '" + series->topic_name + "': " + e.what();
    return;
  }
  series->reader = reader;
  series->error.clear();
}

void LineGraphOverlayDisplay::unsubscribe(Series & series)
{
  series.subscription.reset();
  series.reader.reset();
  series.failed_type.clear();
  series.error.clear();

  std::lock_guard<std::mutex> lock(series.mutex);
  series.samples.clear();
  series.is_message_received = false;
  series.last_value_valid = false;
  series.callback_error.clear();
  series.known_fields.clear();
  series.last_field_scan_time = {};
}

void LineGraphOverlayDisplay::updateStatus(Series & series, const std::size_t index)
{
  const QString name = seriesName(index);

  if (series.topic_name.empty()) {
    setStatus(StatusProperty::Warn, name, "Topic is not set.");
    return;
  }
  if (!series.subscription) {
    if (series.error.empty()) {
      setStatus(
        StatusProperty::Warn, name,
        QString("Waiting for topic '%1'.").arg(QString::fromStdString(series.topic_name)));
    } else {
      setStatus(StatusProperty::Error, name, QString::fromStdString(series.error));
    }
    return;
  }

  const QString type = QString::fromStdString(series.reader->typeName());
  std::lock_guard<std::mutex> lock(series.mutex);
  if (!series.callback_error.empty()) {
    setStatus(StatusProperty::Error, name, QString::fromStdString(series.callback_error));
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
    if (isEnabled() && !series->subscription) {
      subscribe(series);
    }
    if (!series->reader) {
      return;
    }
    std::vector<std::string> fields;
    {
      std::lock_guard<std::mutex> lock(series->mutex);
      fields.assign(series->known_fields.begin(), series->known_fields.end());
    }
    if (fields.empty()) {
      // Nothing was received yet, so only the structure of the message type can be shown.
      fields = series->reader->listNumericFields();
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
