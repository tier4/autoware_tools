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

#include "flag_reader.hpp"

#include <rclcpp/serialization.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware::event_log_overlay_rviz_plugin::FlagReader;

template <class Message>
rclcpp::SerializedMessage serialize(const Message & message)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Message>().serialize_message(&message, &serialized);
  return serialized;
}
}  // namespace

TEST(FlagReader, ReadsBool)
{
  const FlagReader reader("std_msgs/msg/Bool");
  ASSERT_EQ(reader.fieldPaths(), (std::vector<std::string>{"data"}));

  std_msgs::msg::Bool message;
  message.data = true;
  const auto on = reader.read(serialize(message));
  ASSERT_TRUE(on);
  EXPECT_EQ(on->flags, (std::vector<bool>{true}));
  // The type has no stamp.
  EXPECT_FALSE(on->stamp);

  message.data = false;
  EXPECT_EQ(reader.read(serialize(message))->flags, (std::vector<bool>{false}));
}

TEST(FlagReader, TakesEightBitIntegerAsFlag)
{
  // A status like `uint8 OFF = 0, ON = 1`.
  const FlagReader reader("std_msgs/msg/UInt8");
  ASSERT_EQ(reader.fieldPaths(), (std::vector<std::string>{"data"}));
  std_msgs::msg::UInt8 message;
  message.data = 0;
  EXPECT_EQ(reader.read(serialize(message))->flags, (std::vector<bool>{false}));
  message.data = 1;
  EXPECT_EQ(reader.read(serialize(message))->flags, (std::vector<bool>{true}));
  message.data = 200;
  EXPECT_EQ(reader.read(serialize(message))->flags, (std::vector<bool>{true}));
}

TEST(FlagReader, ReadsFlagsAndStampOfMessageWithSeveralFields)
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  const FlagReader reader("autoware_adapi_v1_msgs/msg/OperationModeState");
  // The flags in the order of the message. The stamp is not a flag.
  const std::vector<std::string> expected = {
    "mode",
    "is_autoware_control_enabled",
    "is_in_transition",
    "is_stop_mode_available",
    "is_autonomous_mode_available",
    "is_local_mode_available",
    "is_remote_mode_available"};
  ASSERT_EQ(reader.fieldPaths(), expected);

  OperationModeState message;
  message.stamp.sec = 1700000000;
  message.stamp.nanosec = 250000000;
  message.mode = OperationModeState::AUTONOMOUS;
  message.is_in_transition = true;
  message.is_remote_mode_available = true;
  const auto sample = reader.read(serialize(message));
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->flags, (std::vector<bool>{true, false, true, false, false, false, true}));
  ASSERT_TRUE(sample->stamp);
  EXPECT_DOUBLE_EQ(*sample->stamp, 1700000000.25);

  // A stamp that is not filled in is not a time.
  message.stamp = builtin_interfaces::msg::Time();
  EXPECT_FALSE(reader.read(serialize(message))->stamp);
}

TEST(FlagReader, ReadsStampOfHeader)
{
  // The header itself has a `stamp`, and no flag.
  const FlagReader reader("std_msgs/msg/Header");
  EXPECT_TRUE(reader.fieldPaths().empty());
  std_msgs::msg::Header message;
  message.stamp.sec = 12;
  message.stamp.nanosec = 500000000;
  message.frame_id = "map";
  const auto sample = reader.read(serialize(message));
  ASSERT_TRUE(sample);
  EXPECT_TRUE(sample->flags.empty());
  ASSERT_TRUE(sample->stamp);
  EXPECT_DOUBLE_EQ(*sample->stamp, 12.5);
}

TEST(FlagReader, HasNoFlagForOtherFields)
{
  EXPECT_TRUE(FlagReader("std_msgs/msg/String").fieldPaths().empty());
}

TEST(FlagReader, ThrowsForTypeThatIsNotInstalled)
{
  EXPECT_THROW(FlagReader("no_such_package/msg/NoSuchMessage"), std::runtime_error);
  EXPECT_THROW(FlagReader("std_msgs/msg/NoSuchMessage"), std::runtime_error);
}
