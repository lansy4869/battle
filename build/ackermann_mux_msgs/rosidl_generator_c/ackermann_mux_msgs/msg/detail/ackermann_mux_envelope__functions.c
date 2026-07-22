// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `command`
#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__functions.h"
// Member `mux_instance_id`
// Member `watchdog_instance_id`
#include "unique_identifier_msgs/msg/detail/uuid__functions.h"
// Member `source_name`
// Member `source_topic`
#include "rosidl_runtime_c/string_functions.h"
// Member `apply_publish_ros_stamp`
#include "builtin_interfaces/msg/detail/time__functions.h"

bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg)
{
  if (!msg) {
    return false;
  }
  // command
  if (!ackermann_msgs__msg__AckermannDriveStamped__init(&msg->command)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // mux_instance_id
  if (!unique_identifier_msgs__msg__UUID__init(&msg->mux_instance_id)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // watchdog_instance_id
  if (!unique_identifier_msgs__msg__UUID__init(&msg->watchdog_instance_id)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // source_name
  if (!rosidl_runtime_c__String__init(&msg->source_name)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // source_topic
  if (!rosidl_runtime_c__String__init(&msg->source_topic)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // priority
  // source_sequence
  // selection_sequence
  // apply_sequence
  // source_receive_steady_ns
  // source_deadline_steady_ns
  // selection_steady_ns
  // apply_publish_ros_stamp
  if (!builtin_interfaces__msg__Time__init(&msg->apply_publish_ros_stamp)) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
    return false;
  }
  // apply_publish_steady_ns
  // watchdog_stop
  return true;
}

void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg)
{
  if (!msg) {
    return;
  }
  // command
  ackermann_msgs__msg__AckermannDriveStamped__fini(&msg->command);
  // mux_instance_id
  unique_identifier_msgs__msg__UUID__fini(&msg->mux_instance_id);
  // watchdog_instance_id
  unique_identifier_msgs__msg__UUID__fini(&msg->watchdog_instance_id);
  // source_name
  rosidl_runtime_c__String__fini(&msg->source_name);
  // source_topic
  rosidl_runtime_c__String__fini(&msg->source_topic);
  // priority
  // source_sequence
  // selection_sequence
  // apply_sequence
  // source_receive_steady_ns
  // source_deadline_steady_ns
  // selection_steady_ns
  // apply_publish_ros_stamp
  builtin_interfaces__msg__Time__fini(&msg->apply_publish_ros_stamp);
  // apply_publish_steady_ns
  // watchdog_stop
}

bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__are_equal(const ackermann_mux_msgs__msg__AckermannMuxEnvelope * lhs, const ackermann_mux_msgs__msg__AckermannMuxEnvelope * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // command
  if (!ackermann_msgs__msg__AckermannDriveStamped__are_equal(
      &(lhs->command), &(rhs->command)))
  {
    return false;
  }
  // mux_instance_id
  if (!unique_identifier_msgs__msg__UUID__are_equal(
      &(lhs->mux_instance_id), &(rhs->mux_instance_id)))
  {
    return false;
  }
  // watchdog_instance_id
  if (!unique_identifier_msgs__msg__UUID__are_equal(
      &(lhs->watchdog_instance_id), &(rhs->watchdog_instance_id)))
  {
    return false;
  }
  // source_name
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source_name), &(rhs->source_name)))
  {
    return false;
  }
  // source_topic
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source_topic), &(rhs->source_topic)))
  {
    return false;
  }
  // priority
  if (lhs->priority != rhs->priority) {
    return false;
  }
  // source_sequence
  if (lhs->source_sequence != rhs->source_sequence) {
    return false;
  }
  // selection_sequence
  if (lhs->selection_sequence != rhs->selection_sequence) {
    return false;
  }
  // apply_sequence
  if (lhs->apply_sequence != rhs->apply_sequence) {
    return false;
  }
  // source_receive_steady_ns
  if (lhs->source_receive_steady_ns != rhs->source_receive_steady_ns) {
    return false;
  }
  // source_deadline_steady_ns
  if (lhs->source_deadline_steady_ns != rhs->source_deadline_steady_ns) {
    return false;
  }
  // selection_steady_ns
  if (lhs->selection_steady_ns != rhs->selection_steady_ns) {
    return false;
  }
  // apply_publish_ros_stamp
  if (!builtin_interfaces__msg__Time__are_equal(
      &(lhs->apply_publish_ros_stamp), &(rhs->apply_publish_ros_stamp)))
  {
    return false;
  }
  // apply_publish_steady_ns
  if (lhs->apply_publish_steady_ns != rhs->apply_publish_steady_ns) {
    return false;
  }
  // watchdog_stop
  if (lhs->watchdog_stop != rhs->watchdog_stop) {
    return false;
  }
  return true;
}

bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__copy(
  const ackermann_mux_msgs__msg__AckermannMuxEnvelope * input,
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * output)
{
  if (!input || !output) {
    return false;
  }
  // command
  if (!ackermann_msgs__msg__AckermannDriveStamped__copy(
      &(input->command), &(output->command)))
  {
    return false;
  }
  // mux_instance_id
  if (!unique_identifier_msgs__msg__UUID__copy(
      &(input->mux_instance_id), &(output->mux_instance_id)))
  {
    return false;
  }
  // watchdog_instance_id
  if (!unique_identifier_msgs__msg__UUID__copy(
      &(input->watchdog_instance_id), &(output->watchdog_instance_id)))
  {
    return false;
  }
  // source_name
  if (!rosidl_runtime_c__String__copy(
      &(input->source_name), &(output->source_name)))
  {
    return false;
  }
  // source_topic
  if (!rosidl_runtime_c__String__copy(
      &(input->source_topic), &(output->source_topic)))
  {
    return false;
  }
  // priority
  output->priority = input->priority;
  // source_sequence
  output->source_sequence = input->source_sequence;
  // selection_sequence
  output->selection_sequence = input->selection_sequence;
  // apply_sequence
  output->apply_sequence = input->apply_sequence;
  // source_receive_steady_ns
  output->source_receive_steady_ns = input->source_receive_steady_ns;
  // source_deadline_steady_ns
  output->source_deadline_steady_ns = input->source_deadline_steady_ns;
  // selection_steady_ns
  output->selection_steady_ns = input->selection_steady_ns;
  // apply_publish_ros_stamp
  if (!builtin_interfaces__msg__Time__copy(
      &(input->apply_publish_ros_stamp), &(output->apply_publish_ros_stamp)))
  {
    return false;
  }
  // apply_publish_steady_ns
  output->apply_publish_steady_ns = input->apply_publish_steady_ns;
  // watchdog_stop
  output->watchdog_stop = input->watchdog_stop;
  return true;
}

ackermann_mux_msgs__msg__AckermannMuxEnvelope *
ackermann_mux_msgs__msg__AckermannMuxEnvelope__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg = (ackermann_mux_msgs__msg__AckermannMuxEnvelope *)allocator.allocate(sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope));
  bool success = ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__destroy(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__init(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * data = NULL;

  if (size) {
    data = (ackermann_mux_msgs__msg__AckermannMuxEnvelope *)allocator.zero_allocate(size, sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__fini(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence *
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array = (ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence *)allocator.allocate(sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__destroy(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__are_equal(const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * lhs, const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!ackermann_mux_msgs__msg__AckermannMuxEnvelope__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__copy(
  const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * input,
  ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(ackermann_mux_msgs__msg__AckermannMuxEnvelope);
    ackermann_mux_msgs__msg__AckermannMuxEnvelope * data =
      (ackermann_mux_msgs__msg__AckermannMuxEnvelope *)realloc(output->data, allocation_size);
    if (!data) {
      return false;
    }
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(&data[i])) {
        /* free currently allocated and return false */
        for (; i-- > output->capacity; ) {
          ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(&data[i]);
        }
        free(data);
        return false;
      }
    }
    output->data = data;
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!ackermann_mux_msgs__msg__AckermannMuxEnvelope__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
