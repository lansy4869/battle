// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__rosidl_typesupport_introspection_c.h"
#include "ackermann_mux_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__functions.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.h"


// Include directives for member types
// Member `command`
#include "ackermann_msgs/msg/ackermann_drive_stamped.h"
// Member `command`
#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__rosidl_typesupport_introspection_c.h"
// Member `mux_instance_id`
// Member `watchdog_instance_id`
#include "unique_identifier_msgs/msg/uuid.h"
// Member `mux_instance_id`
// Member `watchdog_instance_id`
#include "unique_identifier_msgs/msg/detail/uuid__rosidl_typesupport_introspection_c.h"
// Member `source_name`
// Member `source_topic`
#include "rosidl_runtime_c/string_functions.h"
// Member `apply_publish_ros_stamp`
#include "builtin_interfaces/msg/time.h"
// Member `apply_publish_ros_stamp`
#include "builtin_interfaces/msg/detail/time__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(message_memory);
}

void AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_fini_function(void * message_memory)
{
  ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array[15] = {
  {
    "command",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, command),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "mux_instance_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, mux_instance_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "watchdog_instance_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, watchdog_instance_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_name",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, source_name),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_topic",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, source_topic),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "priority",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT8,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, priority),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_sequence",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, source_sequence),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "selection_sequence",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, selection_sequence),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "apply_sequence",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, apply_sequence),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_receive_steady_ns",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, source_receive_steady_ns),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_deadline_steady_ns",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, source_deadline_steady_ns),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "selection_steady_ns",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, selection_steady_ns),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "apply_publish_ros_stamp",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, apply_publish_ros_stamp),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "apply_publish_steady_ns",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, apply_publish_steady_ns),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "watchdog_stop",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(ackermann_mux_msgs__msg__AckermannMuxEnvelope, watchdog_stop),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_members = {
  "ackermann_mux_msgs__msg",  // message namespace
  "AckermannMuxEnvelope",  // message name
  15,  // number of fields
  sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope),
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array,  // message members
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_init_function,  // function to initialize message memory (memory has to be allocated)
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_type_support_handle = {
  0,
  &AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_ackermann_mux_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, ackermann_mux_msgs, msg, AckermannMuxEnvelope)() {
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, ackermann_msgs, msg, AckermannDriveStamped)();
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, unique_identifier_msgs, msg, UUID)();
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array[2].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, unique_identifier_msgs, msg, UUID)();
  AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_member_array[12].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, builtin_interfaces, msg, Time)();
  if (!AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_type_support_handle.typesupport_identifier) {
    AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &AckermannMuxEnvelope__rosidl_typesupport_introspection_c__AckermannMuxEnvelope_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
