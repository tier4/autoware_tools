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

#include "integer_field_reader.hpp"

#include <rclcpp/serialization.hpp>

#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <std_msgs/msg/header.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

namespace
{
using autoware::state_overlay_rviz_plugin::IntegerFieldReader;

template <class T>
rclcpp::SerializedMessage serialize(const T & message)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<T>().serialize_message(&message, &serialized);
  return serialized;
}
}  // namespace

TEST(IntegerFieldReader, ReadsMember)
{
  const IntegerFieldReader reader("autoware_vehicle_msgs/msg/ControlModeReport", "mode");
  autoware_vehicle_msgs::msg::ControlModeReport message;
  message.mode = autoware_vehicle_msgs::msg::ControlModeReport::MANUAL;

  const auto value = reader.read(serialize(message));
  ASSERT_TRUE(value);
  EXPECT_EQ(*value, autoware_vehicle_msgs::msg::ControlModeReport::MANUAL);
}

TEST(IntegerFieldReader, ReadsNestedMember)
{
  // Like `driving_state.state`, the member is in a nested message, here after a string.
  const IntegerFieldReader reader("std_msgs/msg/Header", "stamp.nanosec");
  std_msgs::msg::Header message;
  message.frame_id = "map";
  message.stamp.sec = 12;
  message.stamp.nanosec = 345;

  const auto value = reader.read(serialize(message));
  ASSERT_TRUE(value);
  EXPECT_EQ(*value, 345);
}

TEST(IntegerFieldReader, RejectsPathThatIsNotInteger)
{
  EXPECT_THROW(IntegerFieldReader("std_msgs/msg/Header", "frame_id"), std::runtime_error);
  EXPECT_THROW(IntegerFieldReader("std_msgs/msg/Header", "stamp"), std::runtime_error);
  EXPECT_THROW(IntegerFieldReader("std_msgs/msg/Header", "stamp.missing"), std::runtime_error);
}

TEST(IntegerFieldReader, ThrowsForUnknownType)
{
  EXPECT_ANY_THROW(IntegerFieldReader("not_a_package/msg/NotAType", "state"));
}
