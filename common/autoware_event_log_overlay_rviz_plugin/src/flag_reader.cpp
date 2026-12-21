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
#include <rclcpp/typesupport_helpers.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include <rclcpp/version.h>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::event_log_overlay_rviz_plugin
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

bool isFlagType(const uint8_t type_id)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  return type_id == ROS_TYPE_BOOLEAN || type_id == ROS_TYPE_OCTET || type_id == ROS_TYPE_UINT8 ||
         type_id == ROS_TYPE_INT8;
}

bool isOn(const uint8_t type_id, const void * value)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  if (type_id == ROS_TYPE_BOOLEAN) {
    return *static_cast<const bool *>(value);
  }
  return *static_cast<const uint8_t *>(value) != 0;
}

/// @brief A flag: where it is in the message, and its type.
struct Field
{
  std::size_t offset;
  uint8_t type_id;
};

/// @brief Where the seconds and the nanoseconds of a `builtin_interfaces/msg/Time` are.
struct StampField
{
  std::size_t sec_offset;
  std::size_t nanosec_offset;
};

const MessageMember * findMember(const MessageMembers & members, const std::string & name)
{
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    if (name == members.members_[i].name_) {
      return &members.members_[i];
    }
  }
  return nullptr;
}

const MessageMembers * nestedMembers(const MessageMember & member)
{
  if (
    member.type_id_ != rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE || member.is_array_ ||
    !member.members_) {
    return nullptr;
  }
  return static_cast<const MessageMembers *>(member.members_->data);
}

/// @brief Collects the flags of a message and of its nested messages, which are stored in place,
/// so that their offsets add up.
void collectFlags(
  const MessageMembers & members, const std::string & prefix, const std::size_t offset,
  std::vector<std::string> & paths, std::vector<Field> & fields)
{
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    const MessageMember & member = members.members_[i];
    if (member.is_array_) {
      continue;
    }
    const std::string path = prefix.empty() ? member.name_ : prefix + "." + member.name_;
    if (const auto * nested = nestedMembers(member)) {
      collectFlags(*nested, path, offset + member.offset_, paths, fields);
    } else if (isFlagType(member.type_id_)) {
      paths.push_back(path);
      fields.push_back({offset + member.offset_, member.type_id_});
    }
  }
}

/// @brief Finds a `builtin_interfaces/msg/Time` member of the name in a message.
std::optional<StampField> findStamp(
  const MessageMembers & members, const std::string & name, const std::size_t offset)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  const MessageMember * member = findMember(members, name);
  const MessageMembers * time = member ? nestedMembers(*member) : nullptr;
  if (!time) {
    return std::nullopt;
  }
  const MessageMember * sec = findMember(*time, "sec");
  const MessageMember * nanosec = findMember(*time, "nanosec");
  if (!sec || !nanosec || sec->type_id_ != ROS_TYPE_INT32 || nanosec->type_id_ != ROS_TYPE_UINT32) {
    return std::nullopt;
  }
  const std::size_t time_offset = offset + member->offset_;
  return StampField{time_offset + sec->offset_, time_offset + nanosec->offset_};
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

struct FlagReader::Impl
{
  // The libraries own the handles below, so they are kept loaded as long as the reader lives.
  std::shared_ptr<rcpputils::SharedLibrary> serialization_library;
  std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
  const rosidl_message_type_support_t * serialization_handle{nullptr};
  const MessageMembers * members{nullptr};
  std::vector<std::string> paths;
  std::vector<Field> fields;
  std::optional<StampField> stamp;
};

FlagReader::FlagReader(const std::string & type_name)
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

  collectFlags(*impl->members, "", 0, impl->paths, impl->fields);
  // The stamp of the header, or that of a message without a header.
  if (const MessageMember * header = findMember(*impl->members, "header")) {
    if (const auto * header_members = nestedMembers(*header)) {
      impl->stamp = findStamp(*header_members, "stamp", header->offset_);
    }
  }
  if (!impl->stamp) {
    impl->stamp = findStamp(*impl->members, "stamp", 0);
  }

  impl_ = std::move(impl);
}

FlagReader::~FlagReader() = default;

const std::vector<std::string> & FlagReader::fieldPaths() const
{
  return impl_->paths;
}

std::optional<FlagReader::Sample> FlagReader::read(
  const rclcpp::SerializedMessage & serialized) const
{
  try {
    Message message(*impl_->members);
    const rclcpp::SerializationBase serialization(impl_->serialization_handle);
    serialization.deserialize_message(&serialized, message.data());
    const auto * data = static_cast<const uint8_t *>(message.data());

    Sample sample;
    sample.flags.reserve(impl_->fields.size());
    for (const Field & field : impl_->fields) {
      sample.flags.push_back(isOn(field.type_id, data + field.offset));
    }
    if (impl_->stamp) {
      const int32_t sec = *reinterpret_cast<const int32_t *>(data + impl_->stamp->sec_offset);
      const uint32_t nanosec =
        *reinterpret_cast<const uint32_t *>(data + impl_->stamp->nanosec_offset);
      if (sec != 0 || nanosec != 0) {
        sample.stamp = static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9;
      }
    }
    return sample;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

}  // namespace autoware::event_log_overlay_rviz_plugin
