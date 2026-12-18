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
#include <rclcpp/typesupport_helpers.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include <rclcpp/version.h>

#include <cstddef>
#include <exception>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
using rosidl_typesupport_introspection_cpp::MessageMember;
using rosidl_typesupport_introspection_cpp::MessageMembers;

constexpr char serialization_identifier[] = "rosidl_typesupport_cpp";
constexpr char introspection_identifier[] = "rosidl_typesupport_introspection_cpp";

const rosidl_message_type_support_t * getTypeSupportHandle(
  const std::string & type_name, const std::string & identifier, rcpputils::SharedLibrary & library)
{
// rclcpp::get_typesupport_handle() is deprecated since Jazzy and its replacement is not available
// in Humble.
#if RCLCPP_VERSION_MAJOR >= 28
  return rclcpp::get_message_typesupport_handle(type_name, identifier, library);
#else
  return rclcpp::get_typesupport_handle(type_name, identifier, library);
#endif
}

const MessageMember * findMember(const MessageMembers & members, const std::string & name)
{
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    if (name == members.members_[i].name_) {
      return &members.members_[i];
    }
  }
  return nullptr;
}

bool isIntegerType(const uint8_t type_id)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  switch (type_id) {
    case ROS_TYPE_BOOLEAN:
    case ROS_TYPE_CHAR:
    case ROS_TYPE_OCTET:
    case ROS_TYPE_UINT8:
    case ROS_TYPE_INT8:
    case ROS_TYPE_UINT16:
    case ROS_TYPE_INT16:
    case ROS_TYPE_UINT32:
    case ROS_TYPE_INT32:
    case ROS_TYPE_UINT64:
    case ROS_TYPE_INT64:
      return true;
    default:
      return false;
  }
}

int64_t toInteger(const uint8_t type_id, const void * value)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  switch (type_id) {
    case ROS_TYPE_BOOLEAN:
      return *static_cast<const bool *>(value) ? 1 : 0;
    case ROS_TYPE_CHAR:
    case ROS_TYPE_OCTET:
    case ROS_TYPE_UINT8:
      return *static_cast<const uint8_t *>(value);
    case ROS_TYPE_INT8:
      return *static_cast<const int8_t *>(value);
    case ROS_TYPE_UINT16:
      return *static_cast<const uint16_t *>(value);
    case ROS_TYPE_INT16:
      return *static_cast<const int16_t *>(value);
    case ROS_TYPE_UINT32:
      return *static_cast<const uint32_t *>(value);
    case ROS_TYPE_INT32:
      return *static_cast<const int32_t *>(value);
    case ROS_TYPE_UINT64:
      return static_cast<int64_t>(*static_cast<const uint64_t *>(value));
    case ROS_TYPE_INT64:
      return *static_cast<const int64_t *>(value);
    default:
      return 0;  // isIntegerType() rules this out
  }
}

/// @brief A message of a type that is only known at runtime, allocated and initialized by its
/// type support.
class Message
{
public:
  explicit Message(const MessageMembers & members)
  : members_(members), data_(::operator new(members.size_of_))
  {
    try {
      members_.init_function(data_, rosidl_runtime_cpp::MessageInitialization::ALL);
    } catch (...) {
      ::operator delete(data_);
      throw;
    }
  }

  ~Message()
  {
    members_.fini_function(data_);
    ::operator delete(data_);
  }

  Message(const Message &) = delete;
  Message & operator=(const Message &) = delete;

  void * data() { return data_; }

private:
  const MessageMembers & members_;
  void * data_;
};
}  // namespace

struct IntegerFieldReader::Impl
{
  // The libraries own the handles below, so they are kept loaded as long as the reader lives.
  std::shared_ptr<rcpputils::SharedLibrary> serialization_library;
  std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
  const rosidl_message_type_support_t * serialization_handle{nullptr};
  const MessageMembers * members{nullptr};
  // Offset of the field from the start of the message, and its type.
  std::size_t offset{0};
  uint8_t type_id{0};
};

IntegerFieldReader::IntegerFieldReader(const std::string & type_name, const std::string & path)
{
  auto impl = std::make_unique<Impl>();
  impl->serialization_library =
    rclcpp::get_typesupport_library(type_name, serialization_identifier);
  impl->serialization_handle =
    getTypeSupportHandle(type_name, serialization_identifier, *impl->serialization_library);
  impl->introspection_library =
    rclcpp::get_typesupport_library(type_name, introspection_identifier);
  const auto * introspection_handle =
    getTypeSupportHandle(type_name, introspection_identifier, *impl->introspection_library);
  if (!impl->serialization_handle || !introspection_handle || !introspection_handle->data) {
    throw std::runtime_error("type support of '" + type_name + "' is not available");
  }
  impl->members = static_cast<const MessageMembers *>(introspection_handle->data);

  // The offsets of nested members add up, because a nested message is stored in place.
  const MessageMembers * members = impl->members;
  std::size_t start = 0;
  while (true) {
    const auto dot = path.find('.', start);
    const std::string name = path.substr(start, dot == std::string::npos ? dot : dot - start);
    const MessageMember * member = members ? findMember(*members, name) : nullptr;
    if (!member || member->is_array_) {
      throw std::runtime_error("'" + type_name + "' has no member '" + path + "'");
    }
    impl->offset += member->offset_;
    if (dot == std::string::npos) {
      if (!isIntegerType(member->type_id_)) {
        throw std::runtime_error("'" + path + "' of '" + type_name + "' is not an integer");
      }
      impl->type_id = member->type_id_;
      break;
    }
    if (member->type_id_ != rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE) {
      throw std::runtime_error("'" + type_name + "' has no member '" + path + "'");
    }
    members = static_cast<const MessageMembers *>(member->members_->data);
    start = dot + 1;
  }

  impl_ = std::move(impl);
}

IntegerFieldReader::~IntegerFieldReader() = default;

std::optional<int64_t> IntegerFieldReader::read(const rclcpp::SerializedMessage & serialized) const
{
  try {
    Message message(*impl_->members);
    const rclcpp::SerializationBase serialization(impl_->serialization_handle);
    serialization.deserialize_message(&serialized, message.data());
    return toInteger(impl_->type_id, static_cast<const uint8_t *>(message.data()) + impl_->offset);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

}  // namespace autoware::state_overlay_rviz_plugin
