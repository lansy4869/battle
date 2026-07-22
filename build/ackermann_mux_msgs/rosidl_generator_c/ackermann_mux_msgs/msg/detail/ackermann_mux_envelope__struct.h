// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_H_
#define ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'command'
#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__struct.h"
// Member 'mux_instance_id'
// Member 'watchdog_instance_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'source_name'
// Member 'source_topic'
#include "rosidl_runtime_c/string.h"
// Member 'apply_publish_ros_stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

// Struct defined in msg/AckermannMuxEnvelope in the package ackermann_mux_msgs.
typedef struct ackermann_mux_msgs__msg__AckermannMuxEnvelope
{
  ackermann_msgs__msg__AckermannDriveStamped command;
  unique_identifier_msgs__msg__UUID mux_instance_id;
  unique_identifier_msgs__msg__UUID watchdog_instance_id;
  rosidl_runtime_c__String source_name;
  rosidl_runtime_c__String source_topic;
  uint8_t priority;
  uint64_t source_sequence;
  uint64_t selection_sequence;
  uint64_t apply_sequence;
  int64_t source_receive_steady_ns;
  int64_t source_deadline_steady_ns;
  int64_t selection_steady_ns;
  builtin_interfaces__msg__Time apply_publish_ros_stamp;
  int64_t apply_publish_steady_ns;
  bool watchdog_stop;
} ackermann_mux_msgs__msg__AckermannMuxEnvelope;

// Struct for a sequence of ackermann_mux_msgs__msg__AckermannMuxEnvelope.
typedef struct ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence
{
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_H_
