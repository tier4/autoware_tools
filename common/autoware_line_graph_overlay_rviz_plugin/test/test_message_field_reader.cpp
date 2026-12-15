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

#include "message_field_reader.hpp"

#include <rclcpp/serialization.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/header.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace
{
using autoware::line_graph_overlay_rviz_plugin::MessageFieldReader;
using autoware::line_graph_overlay_rviz_plugin::parseFieldPath;
using autoware::line_graph_overlay_rviz_plugin::parseNumber;
using Selector = autoware::line_graph_overlay_rviz_plugin::FieldPathElement::Selector;

template <class T>
std::shared_ptr<const MessageFieldReader::Message> roundTrip(
  const MessageFieldReader & reader, const T & message)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<T>().serialize_message(&message, &serialized);
  return reader.deserialize(serialized);
}

std::optional<double> read(
  const MessageFieldReader & reader, const MessageFieldReader::Message & message,
  const std::string & path)
{
  const auto parsed = parseFieldPath(path);
  return parsed ? reader.read(message, *parsed) : std::nullopt;
}

bool contains(const std::vector<std::string> & fields, const std::string & field)
{
  return std::find(fields.begin(), fields.end(), field) != fields.end();
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue key_value;
  key_value.key = key;
  key_value.value = value;
  return key_value;
}
}  // namespace

TEST(ParseFieldPath, AcceptsNestedMembersAndSelectors)
{
  const auto path = parseFieldPath(" metric_array[name=obstacle_ttc/worst.v2].values[3].value ");
  ASSERT_TRUE(path);
  ASSERT_EQ(path->size(), 3u);

  EXPECT_EQ(path->at(0).member, "metric_array");
  EXPECT_EQ(path->at(0).selector, Selector::KEY);
  EXPECT_EQ(path->at(0).key_member, "name");
  EXPECT_EQ(path->at(0).key_value, "obstacle_ttc/worst.v2");

  EXPECT_EQ(path->at(1).member, "values");
  EXPECT_EQ(path->at(1).selector, Selector::INDEX);
  EXPECT_EQ(path->at(1).index, 3u);

  EXPECT_EQ(path->at(2).member, "value");
  EXPECT_EQ(path->at(2).selector, Selector::NONE);
}

TEST(ParseFieldPath, RejectsMalformedText)
{
  for (const std::string text : {"", "  ", ".a", "a.", "a..b", "a[", "a[x]", "a[1]b", "a[=x]"}) {
    EXPECT_FALSE(parseFieldPath(text)) << "'" << text << "'";
  }
}

TEST(ParseNumber, ConvertsOnlyWholeNumericStrings)
{
  EXPECT_DOUBLE_EQ(parseNumber("1.5").value(), 1.5);
  EXPECT_DOUBLE_EQ(parseNumber(" 2 ").value(), 2.0);
  EXPECT_DOUBLE_EQ(parseNumber("+3").value(), 3.0);
  EXPECT_DOUBLE_EQ(parseNumber("-4e2").value(), -400.0);
  EXPECT_TRUE(std::isnan(parseNumber("nan").value()));
  EXPECT_FALSE(parseNumber(""));
  EXPECT_FALSE(parseNumber("stop"));
  EXPECT_FALSE(parseNumber("1.5m"));
}

TEST(MessageFieldReader, ReadsNestedMembers)
{
  const MessageFieldReader reader("geometry_msgs/msg/TwistStamped");
  geometry_msgs::msg::TwistStamped twist;
  twist.header.stamp.sec = 7;
  twist.header.frame_id = "base_link";
  twist.twist.linear.x = 1.5;
  twist.twist.angular.z = -0.25;
  const auto message = roundTrip(reader, twist);

  EXPECT_DOUBLE_EQ(read(reader, *message, "twist.linear.x").value(), 1.5);
  EXPECT_DOUBLE_EQ(read(reader, *message, "twist.angular.z").value(), -0.25);
  EXPECT_DOUBLE_EQ(read(reader, *message, "header.stamp.sec").value(), 7.0);

  EXPECT_FALSE(read(reader, *message, "twist.linear"));       // a message, not a value
  EXPECT_FALSE(read(reader, *message, "twist.linear.w"));     // unknown member
  EXPECT_FALSE(read(reader, *message, "twist.linear.x[0]"));  // not an array
  EXPECT_FALSE(read(reader, *message, "header.frame_id"));    // not numeric

  const auto fields = reader.listNumericFields();
  EXPECT_TRUE(contains(fields, "twist.linear.x"));
  EXPECT_TRUE(contains(fields, "header.stamp.nanosec"));
  EXPECT_FALSE(contains(fields, "header.frame_id"));
}

TEST(MessageFieldReader, ReadsNumberArrays)
{
  const MessageFieldReader reader("std_msgs/msg/Float32MultiArray");
  std_msgs::msg::Float32MultiArray array;
  array.data = {1.0f, 2.5f, 3.0f};
  const auto message = roundTrip(reader, array);

  EXPECT_DOUBLE_EQ(read(reader, *message, "data[1]").value(), 2.5);
  EXPECT_FALSE(read(reader, *message, "data[3]"));  // out of range
  EXPECT_FALSE(read(reader, *message, "data"));     // an index is required

  EXPECT_TRUE(contains(reader.listNumericFields(), "data[0]"));
  EXPECT_TRUE(contains(reader.listNumericFields(), "layout.dim[0].size"));

  const auto fields = reader.listNumericFields(message.get());
  EXPECT_TRUE(contains(fields, "data[2]"));
  EXPECT_FALSE(contains(fields, "data[3]"));
}

TEST(MessageFieldReader, ReadsKeyedElementsAndNumericStrings)
{
  const MessageFieldReader reader("diagnostic_msgs/msg/DiagnosticArray");
  diagnostic_msgs::msg::DiagnosticArray array;
  array.status.resize(2);
  array.status[0].name = "planning";
  array.status[0].level = 2;
  array.status[0].values = {keyValue("obstacle_ttc", "3.25"), keyValue("decision", "stop")};
  array.status[1].name = "other";
  array.status[1].values = {keyValue("obstacle_ttc/worst", "1.0")};
  const auto message = roundTrip(reader, array);

  const std::string ttc = "status[name=planning].values[key=obstacle_ttc].value";
  EXPECT_DOUBLE_EQ(read(reader, *message, ttc).value(), 3.25);
  EXPECT_DOUBLE_EQ(read(reader, *message, "status[1].values[0].value").value(), 1.0);
  EXPECT_DOUBLE_EQ(
    read(reader, *message, "status[name=other].values[key=obstacle_ttc/worst].value").value(), 1.0);
  EXPECT_DOUBLE_EQ(read(reader, *message, "status[name=planning].level").value(), 2.0);

  // text that is not a number, and elements that do not exist
  EXPECT_FALSE(read(reader, *message, "status[name=planning].values[key=decision].value"));
  EXPECT_FALSE(read(reader, *message, "status[name=missing].values[key=obstacle_ttc].value"));
  EXPECT_FALSE(read(reader, *message, "status[2].level"));

  const auto fields = reader.listNumericFields(message.get());
  EXPECT_TRUE(contains(fields, ttc));
  EXPECT_TRUE(contains(fields, "status[name=planning].level"));
  EXPECT_FALSE(contains(fields, "status[name=planning].values[key=decision].value"));
}

TEST(MessageFieldReader, ConvertsBooleans)
{
  const MessageFieldReader reader("std_msgs/msg/Bool");
  std_msgs::msg::Bool flag;
  flag.data = true;
  const auto message = roundTrip(reader, flag);

  EXPECT_DOUBLE_EQ(read(reader, *message, "data").value(), 1.0);
}

TEST(MessageFieldReader, ReadsStampOfHeader)
{
  const MessageFieldReader reader("geometry_msgs/msg/TwistStamped");
  geometry_msgs::msg::TwistStamped message;
  message.header.stamp.sec = 1700000000;
  message.header.stamp.nanosec = 250000000;

  const auto stamp = reader.readStamp(*roundTrip(reader, message));
  ASSERT_TRUE(stamp);
  EXPECT_NEAR(*stamp, 1700000000.25, 1e-6);
}

TEST(MessageFieldReader, ReadsStampOfMessageWithoutHeader)
{
  const MessageFieldReader reader("std_msgs/msg/Header");
  std_msgs::msg::Header message;
  message.stamp.sec = 12;
  message.stamp.nanosec = 500000000;

  const auto stamp = reader.readStamp(*roundTrip(reader, message));
  ASSERT_TRUE(stamp);
  EXPECT_NEAR(*stamp, 12.5, 1e-9);
}

TEST(MessageFieldReader, HasNoStampIfItIsMissingOrNotSet)
{
  const MessageFieldReader unstamped_reader("std_msgs/msg/Bool");
  EXPECT_FALSE(unstamped_reader.readStamp(*roundTrip(unstamped_reader, std_msgs::msg::Bool())));

  // A publisher that does not fill the stamp in leaves it at zero.
  const MessageFieldReader reader("geometry_msgs/msg/TwistStamped");
  EXPECT_FALSE(reader.readStamp(*roundTrip(reader, geometry_msgs::msg::TwistStamped())));
}

TEST(MessageFieldReader, ThrowsForUnknownTypes)
{
  EXPECT_THROW(MessageFieldReader("no_such_package/msg/Nope"), std::runtime_error);
  EXPECT_THROW(MessageFieldReader("std_msgs/msg/NoSuchMessage"), std::runtime_error);
}
