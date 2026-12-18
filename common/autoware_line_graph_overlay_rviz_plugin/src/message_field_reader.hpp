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

#ifndef MESSAGE_FIELD_READER_HPP_
#define MESSAGE_FIELD_READER_HPP_

#include <rclcpp/serialized_message.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief One step of a field path: a member name, optionally followed by an array selector.
struct FieldPathElement
{
  enum class Selector { NONE, INDEX, KEY };

  std::string member;
  Selector selector{Selector::NONE};
  /// Used by Selector::INDEX, e.g. `data[2]`.
  std::size_t index{0};
  /// Used by Selector::KEY, e.g. `metric_array[name=obstacle_ttc]` selects the first element whose
  /// string member `name` equals `obstacle_ttc`.
  std::string key_member;
  std::string key_value;
};

using FieldPath = std::vector<FieldPathElement>;

/// @brief Parses a field path such as `twist.linear.x`, `data[2]` or
/// `metric_array[name=obstacle_ttc].value`.
/// @return std::nullopt if the text is empty or malformed.
std::optional<FieldPath> parseFieldPath(const std::string & text);

/// @brief Converts a string to a number, independently of the process locale.
/// @return std::nullopt unless the whole string (ignoring surrounding spaces) is a number.
std::optional<double> parseNumber(const std::string & text);

/// @brief Reads numeric fields out of messages whose type is only known at runtime.
///
/// The message layout comes from the introspection type support of the message package, so the
/// plugin does not have to be built against the message it plots.
class MessageFieldReader
{
public:
  /// @brief A deserialized message of the reader's type.
  class Message;

  /// @param type_name Message type, e.g. `autoware_vehicle_msgs/msg/VelocityReport`.
  /// @throws std::runtime_error if the type support of `type_name` cannot be loaded.
  explicit MessageFieldReader(const std::string & type_name);

  /// @throws std::exception if `serialized` cannot be deserialized as the reader's type.
  std::shared_ptr<const Message> deserialize(const rclcpp::SerializedMessage & serialized) const;

  /// @brief Returns the value at `path` as a double.
  ///
  /// Integers and booleans are converted. A string is converted if it is entirely a number, which
  /// covers messages that carry values as text (e.g. `tier4_metric_msgs/msg/Metric`).
  /// @return std::nullopt if the path does not lead to a number in this message.
  std::optional<double> read(const Message & message, const FieldPath & path) const;

  /// @brief Lists field paths that hold a number.
  /// @param sample If given, array elements and numeric strings of this message are listed too,
  /// using a key selector where the element has a `name`/`key`/`label`/`id` string member.
  /// Without it only the static structure is listed and arrays are shown as `[0]`.
  std::vector<std::string> listNumericFields(const Message * sample = nullptr) const;

  /// @brief Returns the time stamp of the message in seconds.
  ///
  /// It is `header.stamp`, or `stamp` for a message without a header.
  /// @return std::nullopt if the message type has neither, or if the stamp is zero, which is what
  /// a publisher leaves behind when it does not fill the stamp in.
  std::optional<double> readStamp(const Message & message) const;

  const std::string & typeName() const { return type_name_; }

private:
  struct TypeSupport;

  std::string type_name_;
  std::shared_ptr<const TypeSupport> type_support_;
  // Both are set if the message type has a stamp.
  std::optional<FieldPath> stamp_sec_path_;
  std::optional<FieldPath> stamp_nanosec_path_;
};

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // MESSAGE_FIELD_READER_HPP_
