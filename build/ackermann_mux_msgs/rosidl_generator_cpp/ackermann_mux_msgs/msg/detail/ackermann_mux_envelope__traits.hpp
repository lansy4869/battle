// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__TRAITS_HPP_
#define ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__TRAITS_HPP_

#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.hpp"
#include <rosidl_runtime_cpp/traits.hpp>
#include <stdint.h>
#include <type_traits>

// Include directives for member types
// Member 'command'
#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__traits.hpp"
// Member 'mux_instance_id'
// Member 'watchdog_instance_id'
#include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"
// Member 'apply_publish_ros_stamp'
#include "builtin_interfaces/msg/detail/time__traits.hpp"

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<ackermann_mux_msgs::msg::AckermannMuxEnvelope>()
{
  return "ackermann_mux_msgs::msg::AckermannMuxEnvelope";
}

template<>
inline const char * name<ackermann_mux_msgs::msg::AckermannMuxEnvelope>()
{
  return "ackermann_mux_msgs/msg/AckermannMuxEnvelope";
}

template<>
struct has_fixed_size<ackermann_mux_msgs::msg::AckermannMuxEnvelope>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<ackermann_mux_msgs::msg::AckermannMuxEnvelope>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<ackermann_mux_msgs::msg::AckermannMuxEnvelope>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__TRAITS_HPP_
