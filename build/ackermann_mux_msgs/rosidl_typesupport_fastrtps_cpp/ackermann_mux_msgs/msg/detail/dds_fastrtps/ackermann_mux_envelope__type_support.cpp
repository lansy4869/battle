// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__type_support.cpp.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__rosidl_typesupport_fastrtps_cpp.hpp"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_fastrtps_cpp/identifier.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_fastrtps_cpp/wstring_conversion.hpp"
#include "fastcdr/Cdr.h"


// forward declaration of message dependencies and their conversion functions
namespace ackermann_msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const ackermann_msgs::msg::AckermannDriveStamped &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  ackermann_msgs::msg::AckermannDriveStamped &);
size_t get_serialized_size(
  const ackermann_msgs::msg::AckermannDriveStamped &,
  size_t current_alignment);
size_t
max_serialized_size_AckermannDriveStamped(
  bool & full_bounded,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace ackermann_msgs

namespace unique_identifier_msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const unique_identifier_msgs::msg::UUID &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  unique_identifier_msgs::msg::UUID &);
size_t get_serialized_size(
  const unique_identifier_msgs::msg::UUID &,
  size_t current_alignment);
size_t
max_serialized_size_UUID(
  bool & full_bounded,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace unique_identifier_msgs

namespace unique_identifier_msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const unique_identifier_msgs::msg::UUID &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  unique_identifier_msgs::msg::UUID &);
size_t get_serialized_size(
  const unique_identifier_msgs::msg::UUID &,
  size_t current_alignment);
size_t
max_serialized_size_UUID(
  bool & full_bounded,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace unique_identifier_msgs

namespace builtin_interfaces
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const builtin_interfaces::msg::Time &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  builtin_interfaces::msg::Time &);
size_t get_serialized_size(
  const builtin_interfaces::msg::Time &,
  size_t current_alignment);
size_t
max_serialized_size_Time(
  bool & full_bounded,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace builtin_interfaces


namespace ackermann_mux_msgs
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_ackermann_mux_msgs
cdr_serialize(
  const ackermann_mux_msgs::msg::AckermannMuxEnvelope & ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Member: command
  ackermann_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.command,
    cdr);
  // Member: mux_instance_id
  unique_identifier_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.mux_instance_id,
    cdr);
  // Member: watchdog_instance_id
  unique_identifier_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.watchdog_instance_id,
    cdr);
  // Member: source_name
  cdr << ros_message.source_name;
  // Member: source_topic
  cdr << ros_message.source_topic;
  // Member: priority
  cdr << ros_message.priority;
  // Member: source_sequence
  cdr << ros_message.source_sequence;
  // Member: selection_sequence
  cdr << ros_message.selection_sequence;
  // Member: apply_sequence
  cdr << ros_message.apply_sequence;
  // Member: source_receive_steady_ns
  cdr << ros_message.source_receive_steady_ns;
  // Member: source_deadline_steady_ns
  cdr << ros_message.source_deadline_steady_ns;
  // Member: selection_steady_ns
  cdr << ros_message.selection_steady_ns;
  // Member: apply_publish_ros_stamp
  builtin_interfaces::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.apply_publish_ros_stamp,
    cdr);
  // Member: apply_publish_steady_ns
  cdr << ros_message.apply_publish_steady_ns;
  // Member: watchdog_stop
  cdr << (ros_message.watchdog_stop ? true : false);
  return true;
}

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_ackermann_mux_msgs
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  ackermann_mux_msgs::msg::AckermannMuxEnvelope & ros_message)
{
  // Member: command
  ackermann_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.command);

  // Member: mux_instance_id
  unique_identifier_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.mux_instance_id);

  // Member: watchdog_instance_id
  unique_identifier_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.watchdog_instance_id);

  // Member: source_name
  cdr >> ros_message.source_name;

  // Member: source_topic
  cdr >> ros_message.source_topic;

  // Member: priority
  cdr >> ros_message.priority;

  // Member: source_sequence
  cdr >> ros_message.source_sequence;

  // Member: selection_sequence
  cdr >> ros_message.selection_sequence;

  // Member: apply_sequence
  cdr >> ros_message.apply_sequence;

  // Member: source_receive_steady_ns
  cdr >> ros_message.source_receive_steady_ns;

  // Member: source_deadline_steady_ns
  cdr >> ros_message.source_deadline_steady_ns;

  // Member: selection_steady_ns
  cdr >> ros_message.selection_steady_ns;

  // Member: apply_publish_ros_stamp
  builtin_interfaces::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.apply_publish_ros_stamp);

  // Member: apply_publish_steady_ns
  cdr >> ros_message.apply_publish_steady_ns;

  // Member: watchdog_stop
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.watchdog_stop = tmp ? true : false;
  }

  return true;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_ackermann_mux_msgs
get_serialized_size(
  const ackermann_mux_msgs::msg::AckermannMuxEnvelope & ros_message,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Member: command

  current_alignment +=
    ackermann_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.command, current_alignment);
  // Member: mux_instance_id

  current_alignment +=
    unique_identifier_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.mux_instance_id, current_alignment);
  // Member: watchdog_instance_id

  current_alignment +=
    unique_identifier_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.watchdog_instance_id, current_alignment);
  // Member: source_name
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message.source_name.size() + 1);
  // Member: source_topic
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message.source_topic.size() + 1);
  // Member: priority
  {
    size_t item_size = sizeof(ros_message.priority);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: source_sequence
  {
    size_t item_size = sizeof(ros_message.source_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: selection_sequence
  {
    size_t item_size = sizeof(ros_message.selection_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: apply_sequence
  {
    size_t item_size = sizeof(ros_message.apply_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: source_receive_steady_ns
  {
    size_t item_size = sizeof(ros_message.source_receive_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: source_deadline_steady_ns
  {
    size_t item_size = sizeof(ros_message.source_deadline_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: selection_steady_ns
  {
    size_t item_size = sizeof(ros_message.selection_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: apply_publish_ros_stamp

  current_alignment +=
    builtin_interfaces::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.apply_publish_ros_stamp, current_alignment);
  // Member: apply_publish_steady_ns
  {
    size_t item_size = sizeof(ros_message.apply_publish_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: watchdog_stop
  {
    size_t item_size = sizeof(ros_message.watchdog_stop);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_ackermann_mux_msgs
max_serialized_size_AckermannMuxEnvelope(
  bool & full_bounded,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;
  (void)full_bounded;


  // Member: command
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        ackermann_msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_AckermannDriveStamped(
        full_bounded, current_alignment);
    }
  }

  // Member: mux_instance_id
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        unique_identifier_msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_UUID(
        full_bounded, current_alignment);
    }
  }

  // Member: watchdog_instance_id
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        unique_identifier_msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_UUID(
        full_bounded, current_alignment);
    }
  }

  // Member: source_name
  {
    size_t array_size = 1;

    full_bounded = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Member: source_topic
  {
    size_t array_size = 1;

    full_bounded = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Member: priority
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: source_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: selection_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: apply_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: source_receive_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: source_deadline_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: selection_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: apply_publish_ros_stamp
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        builtin_interfaces::msg::typesupport_fastrtps_cpp::max_serialized_size_Time(
        full_bounded, current_alignment);
    }
  }

  // Member: apply_publish_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: watchdog_stop
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint8_t);
  }

  return current_alignment - initial_alignment;
}

static bool _AckermannMuxEnvelope__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  auto typed_message =
    static_cast<const ackermann_mux_msgs::msg::AckermannMuxEnvelope *>(
    untyped_ros_message);
  return cdr_serialize(*typed_message, cdr);
}

static bool _AckermannMuxEnvelope__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  auto typed_message =
    static_cast<ackermann_mux_msgs::msg::AckermannMuxEnvelope *>(
    untyped_ros_message);
  return cdr_deserialize(cdr, *typed_message);
}

static uint32_t _AckermannMuxEnvelope__get_serialized_size(
  const void * untyped_ros_message)
{
  auto typed_message =
    static_cast<const ackermann_mux_msgs::msg::AckermannMuxEnvelope *>(
    untyped_ros_message);
  return static_cast<uint32_t>(get_serialized_size(*typed_message, 0));
}

static size_t _AckermannMuxEnvelope__max_serialized_size(bool & full_bounded)
{
  return max_serialized_size_AckermannMuxEnvelope(full_bounded, 0);
}

static message_type_support_callbacks_t _AckermannMuxEnvelope__callbacks = {
  "ackermann_mux_msgs::msg",
  "AckermannMuxEnvelope",
  _AckermannMuxEnvelope__cdr_serialize,
  _AckermannMuxEnvelope__cdr_deserialize,
  _AckermannMuxEnvelope__get_serialized_size,
  _AckermannMuxEnvelope__max_serialized_size
};

static rosidl_message_type_support_t _AckermannMuxEnvelope__handle = {
  rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
  &_AckermannMuxEnvelope__callbacks,
  get_message_typesupport_handle_function,
};

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace ackermann_mux_msgs

namespace rosidl_typesupport_fastrtps_cpp
{

template<>
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_EXPORT_ackermann_mux_msgs
const rosidl_message_type_support_t *
get_message_type_support_handle<ackermann_mux_msgs::msg::AckermannMuxEnvelope>()
{
  return &ackermann_mux_msgs::msg::typesupport_fastrtps_cpp::_AckermannMuxEnvelope__handle;
}

}  // namespace rosidl_typesupport_fastrtps_cpp

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, ackermann_mux_msgs, msg, AckermannMuxEnvelope)() {
  return &ackermann_mux_msgs::msg::typesupport_fastrtps_cpp::_AckermannMuxEnvelope__handle;
}

#ifdef __cplusplus
}
#endif
