// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "ackermann_mux_msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__functions.h"  // command
#include "builtin_interfaces/msg/detail/time__functions.h"  // apply_publish_ros_stamp
#include "rosidl_runtime_c/string.h"  // source_name, source_topic
#include "rosidl_runtime_c/string_functions.h"  // source_name, source_topic
#include "unique_identifier_msgs/msg/detail/uuid__functions.h"  // mux_instance_id, watchdog_instance_id

// forward declare type support functions
ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t get_serialized_size_ackermann_msgs__msg__AckermannDriveStamped(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t max_serialized_size_ackermann_msgs__msg__AckermannDriveStamped(
  bool & full_bounded,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, ackermann_msgs, msg, AckermannDriveStamped)();
ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t get_serialized_size_builtin_interfaces__msg__Time(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t max_serialized_size_builtin_interfaces__msg__Time(
  bool & full_bounded,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, builtin_interfaces, msg, Time)();
ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t get_serialized_size_unique_identifier_msgs__msg__UUID(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
size_t max_serialized_size_unique_identifier_msgs__msg__UUID(
  bool & full_bounded,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_ackermann_mux_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, unique_identifier_msgs, msg, UUID)();


using _AckermannMuxEnvelope__ros_msg_type = ackermann_mux_msgs__msg__AckermannMuxEnvelope;

static bool _AckermannMuxEnvelope__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _AckermannMuxEnvelope__ros_msg_type * ros_message = static_cast<const _AckermannMuxEnvelope__ros_msg_type *>(untyped_ros_message);
  // Field name: command
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, ackermann_msgs, msg, AckermannDriveStamped
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->command, cdr))
    {
      return false;
    }
  }

  // Field name: mux_instance_id
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, unique_identifier_msgs, msg, UUID
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->mux_instance_id, cdr))
    {
      return false;
    }
  }

  // Field name: watchdog_instance_id
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, unique_identifier_msgs, msg, UUID
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->watchdog_instance_id, cdr))
    {
      return false;
    }
  }

  // Field name: source_name
  {
    const rosidl_runtime_c__String * str = &ros_message->source_name;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: source_topic
  {
    const rosidl_runtime_c__String * str = &ros_message->source_topic;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: priority
  {
    cdr << ros_message->priority;
  }

  // Field name: source_sequence
  {
    cdr << ros_message->source_sequence;
  }

  // Field name: selection_sequence
  {
    cdr << ros_message->selection_sequence;
  }

  // Field name: apply_sequence
  {
    cdr << ros_message->apply_sequence;
  }

  // Field name: source_receive_steady_ns
  {
    cdr << ros_message->source_receive_steady_ns;
  }

  // Field name: source_deadline_steady_ns
  {
    cdr << ros_message->source_deadline_steady_ns;
  }

  // Field name: selection_steady_ns
  {
    cdr << ros_message->selection_steady_ns;
  }

  // Field name: apply_publish_ros_stamp
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, builtin_interfaces, msg, Time
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->apply_publish_ros_stamp, cdr))
    {
      return false;
    }
  }

  // Field name: apply_publish_steady_ns
  {
    cdr << ros_message->apply_publish_steady_ns;
  }

  // Field name: watchdog_stop
  {
    cdr << (ros_message->watchdog_stop ? true : false);
  }

  return true;
}

static bool _AckermannMuxEnvelope__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _AckermannMuxEnvelope__ros_msg_type * ros_message = static_cast<_AckermannMuxEnvelope__ros_msg_type *>(untyped_ros_message);
  // Field name: command
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, ackermann_msgs, msg, AckermannDriveStamped
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->command))
    {
      return false;
    }
  }

  // Field name: mux_instance_id
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, unique_identifier_msgs, msg, UUID
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->mux_instance_id))
    {
      return false;
    }
  }

  // Field name: watchdog_instance_id
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, unique_identifier_msgs, msg, UUID
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->watchdog_instance_id))
    {
      return false;
    }
  }

  // Field name: source_name
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->source_name.data) {
      rosidl_runtime_c__String__init(&ros_message->source_name);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->source_name,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'source_name'\n");
      return false;
    }
  }

  // Field name: source_topic
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->source_topic.data) {
      rosidl_runtime_c__String__init(&ros_message->source_topic);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->source_topic,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'source_topic'\n");
      return false;
    }
  }

  // Field name: priority
  {
    cdr >> ros_message->priority;
  }

  // Field name: source_sequence
  {
    cdr >> ros_message->source_sequence;
  }

  // Field name: selection_sequence
  {
    cdr >> ros_message->selection_sequence;
  }

  // Field name: apply_sequence
  {
    cdr >> ros_message->apply_sequence;
  }

  // Field name: source_receive_steady_ns
  {
    cdr >> ros_message->source_receive_steady_ns;
  }

  // Field name: source_deadline_steady_ns
  {
    cdr >> ros_message->source_deadline_steady_ns;
  }

  // Field name: selection_steady_ns
  {
    cdr >> ros_message->selection_steady_ns;
  }

  // Field name: apply_publish_ros_stamp
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, builtin_interfaces, msg, Time
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->apply_publish_ros_stamp))
    {
      return false;
    }
  }

  // Field name: apply_publish_steady_ns
  {
    cdr >> ros_message->apply_publish_steady_ns;
  }

  // Field name: watchdog_stop
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->watchdog_stop = tmp ? true : false;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_ackermann_mux_msgs
size_t get_serialized_size_ackermann_mux_msgs__msg__AckermannMuxEnvelope(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _AckermannMuxEnvelope__ros_msg_type * ros_message = static_cast<const _AckermannMuxEnvelope__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name command

  current_alignment += get_serialized_size_ackermann_msgs__msg__AckermannDriveStamped(
    &(ros_message->command), current_alignment);
  // field.name mux_instance_id

  current_alignment += get_serialized_size_unique_identifier_msgs__msg__UUID(
    &(ros_message->mux_instance_id), current_alignment);
  // field.name watchdog_instance_id

  current_alignment += get_serialized_size_unique_identifier_msgs__msg__UUID(
    &(ros_message->watchdog_instance_id), current_alignment);
  // field.name source_name
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->source_name.size + 1);
  // field.name source_topic
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->source_topic.size + 1);
  // field.name priority
  {
    size_t item_size = sizeof(ros_message->priority);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name source_sequence
  {
    size_t item_size = sizeof(ros_message->source_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name selection_sequence
  {
    size_t item_size = sizeof(ros_message->selection_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name apply_sequence
  {
    size_t item_size = sizeof(ros_message->apply_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name source_receive_steady_ns
  {
    size_t item_size = sizeof(ros_message->source_receive_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name source_deadline_steady_ns
  {
    size_t item_size = sizeof(ros_message->source_deadline_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name selection_steady_ns
  {
    size_t item_size = sizeof(ros_message->selection_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name apply_publish_ros_stamp

  current_alignment += get_serialized_size_builtin_interfaces__msg__Time(
    &(ros_message->apply_publish_ros_stamp), current_alignment);
  // field.name apply_publish_steady_ns
  {
    size_t item_size = sizeof(ros_message->apply_publish_steady_ns);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name watchdog_stop
  {
    size_t item_size = sizeof(ros_message->watchdog_stop);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _AckermannMuxEnvelope__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_ackermann_mux_msgs__msg__AckermannMuxEnvelope(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_ackermann_mux_msgs
size_t max_serialized_size_ackermann_mux_msgs__msg__AckermannMuxEnvelope(
  bool & full_bounded,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;
  (void)full_bounded;

  // member: command
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        max_serialized_size_ackermann_msgs__msg__AckermannDriveStamped(
        full_bounded, current_alignment);
    }
  }
  // member: mux_instance_id
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        max_serialized_size_unique_identifier_msgs__msg__UUID(
        full_bounded, current_alignment);
    }
  }
  // member: watchdog_instance_id
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        max_serialized_size_unique_identifier_msgs__msg__UUID(
        full_bounded, current_alignment);
    }
  }
  // member: source_name
  {
    size_t array_size = 1;

    full_bounded = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }
  // member: source_topic
  {
    size_t array_size = 1;

    full_bounded = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }
  // member: priority
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: source_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: selection_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: apply_sequence
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: source_receive_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: source_deadline_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: selection_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: apply_publish_ros_stamp
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        max_serialized_size_builtin_interfaces__msg__Time(
        full_bounded, current_alignment);
    }
  }
  // member: apply_publish_steady_ns
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: watchdog_stop
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint8_t);
  }

  return current_alignment - initial_alignment;
}

static size_t _AckermannMuxEnvelope__max_serialized_size(bool & full_bounded)
{
  return max_serialized_size_ackermann_mux_msgs__msg__AckermannMuxEnvelope(
    full_bounded, 0);
}


static message_type_support_callbacks_t __callbacks_AckermannMuxEnvelope = {
  "ackermann_mux_msgs::msg",
  "AckermannMuxEnvelope",
  _AckermannMuxEnvelope__cdr_serialize,
  _AckermannMuxEnvelope__cdr_deserialize,
  _AckermannMuxEnvelope__get_serialized_size,
  _AckermannMuxEnvelope__max_serialized_size
};

static rosidl_message_type_support_t _AckermannMuxEnvelope__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_AckermannMuxEnvelope,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, ackermann_mux_msgs, msg, AckermannMuxEnvelope)() {
  return &_AckermannMuxEnvelope__type_support;
}

#if defined(__cplusplus)
}
#endif
