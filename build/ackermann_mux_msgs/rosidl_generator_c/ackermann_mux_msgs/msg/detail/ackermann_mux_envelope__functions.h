// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__FUNCTIONS_H_
#define ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "ackermann_mux_msgs/msg/rosidl_generator_c__visibility_control.h"

#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.h"

/// Initialize msg/AckermannMuxEnvelope message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope
 * )) before or use
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__init(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg);

/// Finalize msg/AckermannMuxEnvelope message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg);

/// Create msg/AckermannMuxEnvelope message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
ackermann_mux_msgs__msg__AckermannMuxEnvelope *
ackermann_mux_msgs__msg__AckermannMuxEnvelope__create();

/// Destroy msg/AckermannMuxEnvelope message.
/**
 * It calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__destroy(ackermann_mux_msgs__msg__AckermannMuxEnvelope * msg);

/// Check for msg/AckermannMuxEnvelope message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__are_equal(const ackermann_mux_msgs__msg__AckermannMuxEnvelope * lhs, const ackermann_mux_msgs__msg__AckermannMuxEnvelope * rhs);

/// Copy a msg/AckermannMuxEnvelope message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__copy(
  const ackermann_mux_msgs__msg__AckermannMuxEnvelope * input,
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * output);

/// Initialize array of msg/AckermannMuxEnvelope messages.
/**
 * It allocates the memory for the number of elements and calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__init(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array, size_t size);

/// Finalize array of msg/AckermannMuxEnvelope messages.
/**
 * It calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__fini(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array);

/// Create array of msg/AckermannMuxEnvelope messages.
/**
 * It allocates the memory for the array and calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence *
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__create(size_t size);

/// Destroy array of msg/AckermannMuxEnvelope messages.
/**
 * It calls
 * ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
void
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__destroy(ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * array);

/// Check for msg/AckermannMuxEnvelope message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__are_equal(const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * lhs, const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * rhs);

/// Copy an array of msg/AckermannMuxEnvelope messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_ackermann_mux_msgs
bool
ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence__copy(
  const ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * input,
  ackermann_mux_msgs__msg__AckermannMuxEnvelope__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__FUNCTIONS_H_
