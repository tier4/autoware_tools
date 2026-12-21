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

#ifndef FLAG_READER_HPP_
#define FLAG_READER_HPP_

#include <rclcpp/serialized_message.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
{

/// @brief Reads the flags of messages whose type is only known at runtime, e.g. the override
/// report of a vehicle, which is of a type of its vehicle interface.
///
/// The flags are the fields that are a boolean or an 8 bit integer, also in nested messages,
/// which covers a `bool` and a status like `uint8 OFF = 0, ON = 1`. Fields in arrays are left out.
/// The layout of the message comes from the introspection type support of its package, so this
/// package does not have to be built against it.
class FlagReader
{
public:
  struct Sample
  {
    /// Whether each flag is on, i.e. not zero, in the order of fieldPaths().
    std::vector<bool> flags;
    /// `header.stamp`, or `stamp` for a message without a header, in seconds. std::nullopt if the
    /// type has neither, or if the stamp is zero, which is what a publisher leaves behind when it
    /// does not fill it in.
    std::optional<double> stamp;
  };

  /// @param type_name Message type, e.g. `std_msgs/msg/Bool`.
  /// @throws std::runtime_error if the type support of `type_name` cannot be loaded.
  explicit FlagReader(const std::string & type_name);
  ~FlagReader();

  /// @brief Paths of the flags, e.g. `brake_over_ride_status.data`.
  const std::vector<std::string> & fieldPaths() const;

  /// @return std::nullopt if `serialized` cannot be deserialized as the type of the reader.
  std::optional<Sample> read(const rclcpp::SerializedMessage & serialized) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace autoware::event_log_overlay_rviz_plugin

#endif  // FLAG_READER_HPP_
