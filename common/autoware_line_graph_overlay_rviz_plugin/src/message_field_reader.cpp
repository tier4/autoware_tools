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
#include <rclcpp/typesupport_helpers.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include <rclcpp/version.h>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <memory>
#include <new>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::line_graph_overlay_rviz_plugin
{

namespace
{
using rosidl_typesupport_introspection_cpp::MessageMember;
using rosidl_typesupport_introspection_cpp::MessageMembers;

constexpr char serialization_identifier[] = "rosidl_typesupport_cpp";
constexpr char introspection_identifier[] = "rosidl_typesupport_introspection_cpp";

// Limits that keep the field list usable for deeply nested or very large messages.
constexpr int max_listing_depth = 8;
constexpr std::size_t max_listed_fields = 300;
constexpr std::size_t max_listed_array_elements = 50;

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

std::string trim(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t");
  return text.substr(first, last - first + 1);
}

bool isAllDigits(const std::string & text)
{
  return !text.empty() && text.find_first_not_of("0123456789") == std::string::npos;
}

const MessageMembers * subMembers(const MessageMember & member)
{
  return static_cast<const MessageMembers *>(member.members_->data);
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

const void * fieldAddress(const void * message, const MessageMember & member)
{
  return static_cast<const uint8_t *>(message) + member.offset_;
}

bool isNumericType(const uint8_t type_id)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  switch (type_id) {
    case ROS_TYPE_FLOAT:
    case ROS_TYPE_DOUBLE:
    case ROS_TYPE_LONG_DOUBLE:
    case ROS_TYPE_CHAR:
    case ROS_TYPE_BOOLEAN:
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

bool isStringType(const uint8_t type_id)
{
  return type_id == rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING;
}

bool isMessageType(const uint8_t type_id)
{
  return type_id == rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE;
}

/// @brief Converts a single (non-array) value of the given introspection type to double.
std::optional<double> scalarToDouble(const uint8_t type_id, const void * value)
{
  using namespace rosidl_typesupport_introspection_cpp;  // NOLINT
  switch (type_id) {
    case ROS_TYPE_FLOAT:
      return static_cast<double>(*static_cast<const float *>(value));
    case ROS_TYPE_DOUBLE:
      return *static_cast<const double *>(value);
    case ROS_TYPE_LONG_DOUBLE:
      return static_cast<double>(*static_cast<const long double *>(value));
    case ROS_TYPE_BOOLEAN:
      return *static_cast<const bool *>(value) ? 1.0 : 0.0;
    case ROS_TYPE_CHAR:
    case ROS_TYPE_OCTET:
    case ROS_TYPE_UINT8:
      return static_cast<double>(*static_cast<const uint8_t *>(value));
    case ROS_TYPE_INT8:
      return static_cast<double>(*static_cast<const int8_t *>(value));
    case ROS_TYPE_UINT16:
      return static_cast<double>(*static_cast<const uint16_t *>(value));
    case ROS_TYPE_INT16:
      return static_cast<double>(*static_cast<const int16_t *>(value));
    case ROS_TYPE_UINT32:
      return static_cast<double>(*static_cast<const uint32_t *>(value));
    case ROS_TYPE_INT32:
      return static_cast<double>(*static_cast<const int32_t *>(value));
    case ROS_TYPE_UINT64:
      return static_cast<double>(*static_cast<const uint64_t *>(value));
    case ROS_TYPE_INT64:
      return static_cast<double>(*static_cast<const int64_t *>(value));
    case ROS_TYPE_STRING:
      return parseNumber(*static_cast<const std::string *>(value));
    default:
      return std::nullopt;
  }
}

/// @brief Converts one item of an array/sequence of numbers or strings to double.
std::optional<double> arrayItemToDouble(
  const MessageMember & member, const void * field, const std::size_t index)
{
  // fetch_function copies the item out, which also works for std::vector<bool>.
  if (!member.fetch_function) {
    return std::nullopt;
  }
  if (isStringType(member.type_id_)) {
    std::string item;
    member.fetch_function(field, index, &item);
    return parseNumber(item);
  }
  if (!isNumericType(member.type_id_)) {
    return std::nullopt;
  }
  union {
    long double as_long_double;
    uint64_t as_uint64;
  } item{};
  member.fetch_function(field, index, &item);
  return scalarToDouble(member.type_id_, &item);
}

/// @brief Picks the string member that identifies an element of a message array, if any.
const MessageMember * findKeyMember(const MessageMembers & members)
{
  for (const char * name : {"name", "key", "label", "id"}) {
    const auto * member = findMember(members, name);
    if (member && !member->is_array_ && isStringType(member->type_id_)) {
      return member;
    }
  }
  return nullptr;
}

void collectNumericFields(
  const MessageMembers & members, const void * message, const std::string & prefix, const int depth,
  std::vector<std::string> & fields)
{
  if (depth > max_listing_depth) {
    return;
  }

  for (uint32_t i = 0; i < members.member_count_ && fields.size() < max_listed_fields; ++i) {
    const auto & member = members.members_[i];
    const std::string name = prefix + member.name_;
    const void * field = message ? fieldAddress(message, member) : nullptr;

    if (!member.is_array_) {
      if (isMessageType(member.type_id_)) {
        collectNumericFields(*subMembers(member), field, name + ".", depth + 1, fields);
      } else if (isNumericType(member.type_id_)) {
        fields.push_back(name);
      } else if (isStringType(member.type_id_) && field && scalarToDouble(member.type_id_, field)) {
        fields.push_back(name);
      }
      continue;
    }

    if (!field) {
      // Only the structure is known: show the first element as a template.
      if (isMessageType(member.type_id_)) {
        collectNumericFields(*subMembers(member), nullptr, name + "[0].", depth + 1, fields);
      } else if (isNumericType(member.type_id_)) {
        fields.push_back(name + "[0]");
      }
      continue;
    }

    if (!member.size_function) {
      continue;
    }
    const std::size_t size = std::min(member.size_function(field), max_listed_array_elements);

    if (isMessageType(member.type_id_)) {
      if (!member.get_const_function) {
        continue;
      }
      const auto & element_members = *subMembers(member);
      const auto * key_member = findKeyMember(element_members);
      std::set<std::string> used_keys;
      for (std::size_t j = 0; j < size; ++j) {
        const void * element = member.get_const_function(field, j);
        std::string selector = std::to_string(j);
        if (key_member) {
          const auto & key = *static_cast<const std::string *>(fieldAddress(element, *key_member));
          // Fall back to the index when the key cannot identify this element.
          const bool is_usable = !key.empty() && key.find(']') == std::string::npos &&
                                 trim(key) == key && used_keys.insert(key).second;
          if (is_usable) {
            selector = std::string(key_member->name_) + "=" + key;
          }
        }
        collectNumericFields(
          element_members, element, name + "[" + selector + "].", depth + 1, fields);
      }
      continue;
    }

    for (std::size_t j = 0; j < size && fields.size() < max_listed_fields; ++j) {
      if (arrayItemToDouble(member, field, j)) {
        fields.push_back(name + "[" + std::to_string(j) + "]");
      }
    }
  }
}
}  // namespace

std::optional<double> parseNumber(const std::string & text)
{
  std::string trimmed = trim(text);
  if (!trimmed.empty() && trimmed.front() == '+') {
    trimmed.erase(0, 1);
  }
  if (trimmed.empty()) {
    return std::nullopt;
  }

  // std::from_chars ignores the locale, unlike std::stod (Qt applies the system locale).
  double value = 0.0;
  const char * const end = trimmed.data() + trimmed.size();
  const auto result = std::from_chars(trimmed.data(), end, value);
  if (result.ec != std::errc() || result.ptr != end) {
    return std::nullopt;
  }
  return value;
}

std::optional<FieldPath> parseFieldPath(const std::string & text)
{
  const std::string path_text = trim(text);
  if (path_text.empty()) {
    return std::nullopt;
  }

  FieldPath path;
  std::size_t pos = 0;
  while (true) {
    FieldPathElement element;

    const auto member_end = path_text.find_first_of(".[", pos);
    element.member = path_text.substr(pos, member_end - pos);
    if (element.member.empty() || element.member.find(']') != std::string::npos) {
      return std::nullopt;
    }
    pos = member_end;

    if (pos != std::string::npos && path_text[pos] == '[') {
      // The selector is taken verbatim up to ']', so keys may contain '.' or '/'.
      const auto selector_end = path_text.find(']', pos);
      if (selector_end == std::string::npos) {
        return std::nullopt;
      }
      const std::string selector = path_text.substr(pos + 1, selector_end - pos - 1);
      const auto equal_pos = selector.find('=');
      if (equal_pos != std::string::npos) {
        element.selector = FieldPathElement::Selector::KEY;
        element.key_member = trim(selector.substr(0, equal_pos));
        element.key_value = selector.substr(equal_pos + 1);
        if (element.key_member.empty()) {
          return std::nullopt;
        }
      } else if (isAllDigits(selector) && selector.size() <= 9) {
        element.selector = FieldPathElement::Selector::INDEX;
        element.index = static_cast<std::size_t>(std::stoul(selector));
      } else {
        return std::nullopt;
      }
      pos = selector_end + 1;
      if (pos == path_text.size()) {
        pos = std::string::npos;
      } else if (path_text[pos] != '.') {
        return std::nullopt;
      }
    }

    path.push_back(std::move(element));
    if (pos == std::string::npos) {
      return path;
    }
    ++pos;  // skip '.'
  }
}

struct MessageFieldReader::TypeSupport
{
  // The libraries own the handles below, so they must stay loaded as long as any message lives.
  std::shared_ptr<rcpputils::SharedLibrary> serialization_library;
  std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
  const rosidl_message_type_support_t * serialization_handle{nullptr};
  const MessageMembers * members{nullptr};
};

class MessageFieldReader::Message
{
public:
  explicit Message(std::shared_ptr<const TypeSupport> type_support)
  : type_support_(std::move(type_support)), data_(::operator new(type_support_->members->size_of_))
  {
    try {
      type_support_->members->init_function(data_, rosidl_runtime_cpp::MessageInitialization::ALL);
    } catch (...) {
      ::operator delete(data_);
      throw;
    }
  }

  ~Message()
  {
    type_support_->members->fini_function(data_);
    ::operator delete(data_);
  }

  Message(const Message &) = delete;
  Message & operator=(const Message &) = delete;

  void * data() { return data_; }
  const void * data() const { return data_; }

private:
  std::shared_ptr<const TypeSupport> type_support_;
  void * data_;
};

MessageFieldReader::MessageFieldReader(const std::string & type_name) : type_name_(type_name)
{
  auto type_support = std::make_shared<TypeSupport>();

  type_support->serialization_library =
    rclcpp::get_typesupport_library(type_name, serialization_identifier);
  type_support->serialization_handle =
    getTypeSupportHandle(type_name, serialization_identifier, *type_support->serialization_library);

  type_support->introspection_library =
    rclcpp::get_typesupport_library(type_name, introspection_identifier);
  const auto * introspection_handle =
    getTypeSupportHandle(type_name, introspection_identifier, *type_support->introspection_library);

  if (!type_support->serialization_handle || !introspection_handle || !introspection_handle->data) {
    throw std::runtime_error("type support of '" + type_name + "' is not available");
  }
  type_support->members = static_cast<const MessageMembers *>(introspection_handle->data);

  type_support_ = std::move(type_support);

  const std::vector<std::string> fields = listNumericFields();
  const auto has_field = [&fields](const std::string & field) {
    return std::find(fields.begin(), fields.end(), field) != fields.end();
  };
  for (const std::string stamp : {"header.stamp", "stamp"}) {
    if (has_field(stamp + ".sec") && has_field(stamp + ".nanosec")) {
      stamp_sec_path_ = parseFieldPath(stamp + ".sec");
      stamp_nanosec_path_ = parseFieldPath(stamp + ".nanosec");
      break;
    }
  }
}

std::shared_ptr<const MessageFieldReader::Message> MessageFieldReader::deserialize(
  const rclcpp::SerializedMessage & serialized) const
{
  auto message = std::make_shared<Message>(type_support_);
  const rclcpp::SerializationBase serialization(type_support_->serialization_handle);
  serialization.deserialize_message(&serialized, message->data());
  return message;
}

std::optional<double> MessageFieldReader::read(
  const Message & message, const FieldPath & path) const
{
  using Selector = FieldPathElement::Selector;

  const MessageMembers * members = type_support_->members;
  const void * data = message.data();

  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto & element = path[i];
    const bool is_last = i + 1 == path.size();

    const MessageMember * member = findMember(*members, element.member);
    if (!member) {
      return std::nullopt;
    }
    const void * field = fieldAddress(data, *member);

    if (!member->is_array_) {
      if (element.selector != Selector::NONE) {
        return std::nullopt;
      }
      if (isMessageType(member->type_id_)) {
        members = subMembers(*member);
        data = field;
        continue;
      }
      return is_last ? scalarToDouble(member->type_id_, field) : std::nullopt;
    }

    if (element.selector == Selector::NONE || !member->size_function) {
      return std::nullopt;
    }
    const std::size_t size = member->size_function(field);

    if (!isMessageType(member->type_id_)) {
      if (!is_last || element.selector != Selector::INDEX || element.index >= size) {
        return std::nullopt;
      }
      return arrayItemToDouble(*member, field, element.index);
    }

    if (!member->get_const_function) {
      return std::nullopt;
    }
    const MessageMembers * element_members = subMembers(*member);
    const void * selected = nullptr;
    if (element.selector == Selector::INDEX) {
      if (element.index < size) {
        selected = member->get_const_function(field, element.index);
      }
    } else {
      const MessageMember * key_member = findMember(*element_members, element.key_member);
      if (!key_member || key_member->is_array_ || !isStringType(key_member->type_id_)) {
        return std::nullopt;
      }
      for (std::size_t j = 0; j < size; ++j) {
        const void * candidate = member->get_const_function(field, j);
        const auto & key = *static_cast<const std::string *>(fieldAddress(candidate, *key_member));
        if (key == element.key_value) {
          selected = candidate;
          break;
        }
      }
    }
    if (!selected) {
      return std::nullopt;
    }
    members = element_members;
    data = selected;
  }

  // The path ended on a message, not on a value.
  return std::nullopt;
}

std::optional<double> MessageFieldReader::readStamp(const Message & message) const
{
  if (!stamp_sec_path_ || !stamp_nanosec_path_) {
    return std::nullopt;
  }
  const auto sec = read(message, *stamp_sec_path_);
  const auto nanosec = read(message, *stamp_nanosec_path_);
  if (!sec || !nanosec || (*sec == 0.0 && *nanosec == 0.0)) {
    return std::nullopt;
  }
  return *sec + *nanosec * 1e-9;
}

std::vector<std::string> MessageFieldReader::listNumericFields(const Message * sample) const
{
  std::vector<std::string> fields;
  collectNumericFields(*type_support_->members, sample ? sample->data() : nullptr, "", 0, fields);
  return fields;
}

}  // namespace autoware::line_graph_overlay_rviz_plugin
