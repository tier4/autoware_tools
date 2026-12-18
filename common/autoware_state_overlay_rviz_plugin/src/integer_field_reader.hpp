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

#ifndef INTEGER_FIELD_READER_HPP_
#define INTEGER_FIELD_READER_HPP_

#include <rclcpp/serialized_message.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Reads one integer field of messages whose type is only known at runtime.
///
/// It lets the display show a state of a message package that it is not built against, so that the
/// package builds without it. The layout of the message comes from the introspection type support,
/// which has to be installed when the reader is created.
class IntegerFieldReader
{
public:
  /// @param type_name Message type, e.g. `lane_event_classifier_msgs/msg/DrivingFactor`.
  /// @param path Nested member names separated by dots, e.g. `driving_state.state`. Arrays are not
  /// supported.
  /// @throws std::runtime_error if the type support of `type_name` cannot be loaded, or if `path`
  /// does not lead to an integer or a boolean member.
  IntegerFieldReader(const std::string & type_name, const std::string & path);
  ~IntegerFieldReader();

  IntegerFieldReader(const IntegerFieldReader &) = delete;
  IntegerFieldReader & operator=(const IntegerFieldReader &) = delete;

  /// @return std::nullopt if `serialized` cannot be deserialized as the reader's type.
  std::optional<int64_t> read(const rclcpp::SerializedMessage & serialized) const;

private:
  struct Impl;
  std::unique_ptr<const Impl> impl_;
};

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // INTEGER_FIELD_READER_HPP_
