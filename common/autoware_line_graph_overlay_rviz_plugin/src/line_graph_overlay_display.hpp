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

#ifndef LINE_GRAPH_OVERLAY_DISPLAY_HPP_
#define LINE_GRAPH_OVERLAY_DISPLAY_HPP_

#ifndef Q_MOC_RUN
#include "message_field_reader.hpp"
#include "rate_of_change.hpp"

#include <QColor>
#include <QString>
#include <rclcpp/rclcpp.hpp>
#include <rviz_2d_overlay_plugins/overlay_utils.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#endif

#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief Overlays a scrolling line graph of numeric topic fields on the RViz 3D view.
///
/// Each series plots one field of one topic against ROS time. Topics of any message type can be
/// used because the fields are read through MessageFieldReader.
class LineGraphOverlayDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  LineGraphOverlayDisplay();
  ~LineGraphOverlayDisplay() override;

  /// @brief Creates the series properties stored in `config` before the base class loads them.
  void load(const rviz_common::Config & config) override;
  void update(float wall_dt, float ros_dt) override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateOverlayGeometry();
  void updateSeriesCount();
  /// @brief Applies the Topic and Field properties of every series (idempotent).
  void updateSeriesSources();
  void fillTopicOptions(rviz_common::properties::EditableEnumProperty * property);
  void fillFieldOptions(rviz_common::properties::EditableEnumProperty * property);

private:
  struct Sample
  {
    double time;   // ROS time of reception [s]
    double value;  // NaN if the message did not contain a number at the field
  };

  /// @brief Properties of a horizontal line that marks a limit of the plotted values.
  struct LimitProperties
  {
    rviz_common::properties::BoolProperty * enabled{nullptr};
    rviz_common::properties::FloatProperty * level{nullptr};
    rviz_common::properties::EnumProperty * axis{nullptr};
    rviz_common::properties::StringProperty * label{nullptr};
    rviz_common::properties::ColorProperty * color{nullptr};
  };

  struct Series
  {
    // Properties, owned by the property tree through `group`.
    rviz_common::properties::Property * group{nullptr};
    rviz_common::properties::EditableEnumProperty * topic{nullptr};
    rviz_common::properties::EditableEnumProperty * field{nullptr};
    rviz_common::properties::EnumProperty * axis{nullptr};
    rviz_common::properties::BoolProperty * derivative{nullptr};
    rviz_common::properties::FloatProperty * derivative_window{nullptr};
    rviz_common::properties::StringProperty * label{nullptr};
    rviz_common::properties::FloatProperty * scale{nullptr};
    rviz_common::properties::ColorProperty * color{nullptr};

    // Only touched from the GUI thread.
    std::string topic_name;  // topic the samples below were read from

    // Shared with the subscription callback.
    std::mutex mutex;
    std::string field_text;  // text `path` was parsed from
    std::optional<FieldPath> path;
    // If set, the rate of change of the field is plotted instead of the field.
    bool is_derivative{false};
    double rate_window{0.0};  // [s], time span over which the rate of change is taken
    RateOfChange rate_of_change;
    std::deque<Sample> samples;
    bool is_message_received{false};
    bool last_value_valid{false};
  };

  /// @brief One subscribed topic. It is shared by the series that plot its fields, so a message
  /// is received and deserialized once however many of its fields are plotted.
  struct Source
  {
    // Only touched from the GUI thread.
    std::string failed_type;  // message type whose type support could not be loaded
    std::string error;
    std::shared_ptr<MessageFieldReader> reader;
    rclcpp::GenericSubscription::SharedPtr subscription;

    // Shared with the subscription callback. This mutex is locked before Series::mutex, never the
    // other way around.
    std::mutex mutex;
    std::vector<std::shared_ptr<Series>> series;
    // Numeric fields seen on the topic so far. Some fields only exist in some messages, e.g. a
    // metric that is published only while it applies.
    std::set<std::string> known_fields;
    std::chrono::steady_clock::time_point last_field_scan_time{};
    std::string callback_error;
  };

  using TopicTypes = std::map<std::string, std::vector<std::string>>;

  LimitProperties createLimit(const QString & name, double level, const QColor & color);
  std::shared_ptr<Series> createSeries(std::size_t index);
  /// @brief Makes `sources_` match the topics of the series: one source per plotted topic.
  void updateSources();
  /// @brief Subscribes the sources whose topic is advertised by now. It is retried in update().
  void subscribeSources();
  void subscribe(
    const std::string & topic_name, const std::shared_ptr<Source> & source_ptr,
    const TopicTypes & topics);
  /// @brief Forgets what was received for the series.
  void clearSamples(Series & series);
  void updateStatus(Series & series, std::size_t index);

  rclcpp::Node::SharedPtr node_;
  rviz_2d_overlay_plugins::OverlayObject::SharedPtr overlay_;
  std::vector<std::shared_ptr<Series>> series_;
  std::map<std::string, std::shared_ptr<Source>> sources_;
  std::chrono::steady_clock::time_point last_maintenance_time_{};
  std::chrono::steady_clock::time_point last_paint_time_{};

  rviz_common::properties::StringProperty * title_property_;
  rviz_common::properties::EnumProperty * anchor_property_;
  rviz_common::properties::IntProperty * offset_x_property_;
  rviz_common::properties::IntProperty * offset_y_property_;
  rviz_common::properties::IntProperty * width_property_;
  rviz_common::properties::IntProperty * height_property_;
  rviz_common::properties::FloatProperty * time_window_property_;
  rviz_common::properties::FloatProperty * background_alpha_property_;
  rviz_common::properties::FloatProperty * line_width_property_;
  rviz_common::properties::IntProperty * font_size_property_;
  rviz_common::properties::BoolProperty * fix_y_min_property_;
  rviz_common::properties::FloatProperty * y_min_property_;
  rviz_common::properties::BoolProperty * fix_y_max_property_;
  rviz_common::properties::FloatProperty * y_max_property_;
  rviz_common::properties::BoolProperty * fix_right_y_min_property_;
  rviz_common::properties::FloatProperty * right_y_min_property_;
  rviz_common::properties::BoolProperty * fix_right_y_max_property_;
  rviz_common::properties::FloatProperty * right_y_max_property_;
  rviz_common::properties::BoolProperty * show_legend_property_;
  rviz_common::properties::IntProperty * legend_font_size_property_;
  rviz_common::properties::EnumProperty * legend_position_property_;
  LimitProperties upper_limit_;
  LimitProperties lower_limit_;
  rviz_common::properties::IntProperty * series_count_property_;
};

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // LINE_GRAPH_OVERLAY_DISPLAY_HPP_
