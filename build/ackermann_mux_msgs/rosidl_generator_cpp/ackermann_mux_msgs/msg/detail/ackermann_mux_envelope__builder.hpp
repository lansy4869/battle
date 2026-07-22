// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__BUILDER_HPP_
#define ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__BUILDER_HPP_

#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.hpp"
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <algorithm>
#include <utility>


namespace ackermann_mux_msgs
{

namespace msg
{

namespace builder
{

class Init_AckermannMuxEnvelope_watchdog_stop
{
public:
  explicit Init_AckermannMuxEnvelope_watchdog_stop(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope watchdog_stop(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_watchdog_stop_type arg)
  {
    msg_.watchdog_stop = std::move(arg);
    return std::move(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_apply_publish_steady_ns
{
public:
  explicit Init_AckermannMuxEnvelope_apply_publish_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_watchdog_stop apply_publish_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_apply_publish_steady_ns_type arg)
  {
    msg_.apply_publish_steady_ns = std::move(arg);
    return Init_AckermannMuxEnvelope_watchdog_stop(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_apply_publish_ros_stamp
{
public:
  explicit Init_AckermannMuxEnvelope_apply_publish_ros_stamp(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_apply_publish_steady_ns apply_publish_ros_stamp(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_apply_publish_ros_stamp_type arg)
  {
    msg_.apply_publish_ros_stamp = std::move(arg);
    return Init_AckermannMuxEnvelope_apply_publish_steady_ns(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_selection_steady_ns
{
public:
  explicit Init_AckermannMuxEnvelope_selection_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_apply_publish_ros_stamp selection_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_selection_steady_ns_type arg)
  {
    msg_.selection_steady_ns = std::move(arg);
    return Init_AckermannMuxEnvelope_apply_publish_ros_stamp(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_source_deadline_steady_ns
{
public:
  explicit Init_AckermannMuxEnvelope_source_deadline_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_selection_steady_ns source_deadline_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_source_deadline_steady_ns_type arg)
  {
    msg_.source_deadline_steady_ns = std::move(arg);
    return Init_AckermannMuxEnvelope_selection_steady_ns(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_source_receive_steady_ns
{
public:
  explicit Init_AckermannMuxEnvelope_source_receive_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_source_deadline_steady_ns source_receive_steady_ns(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_source_receive_steady_ns_type arg)
  {
    msg_.source_receive_steady_ns = std::move(arg);
    return Init_AckermannMuxEnvelope_source_deadline_steady_ns(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_apply_sequence
{
public:
  explicit Init_AckermannMuxEnvelope_apply_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_source_receive_steady_ns apply_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_apply_sequence_type arg)
  {
    msg_.apply_sequence = std::move(arg);
    return Init_AckermannMuxEnvelope_source_receive_steady_ns(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_selection_sequence
{
public:
  explicit Init_AckermannMuxEnvelope_selection_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_apply_sequence selection_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_selection_sequence_type arg)
  {
    msg_.selection_sequence = std::move(arg);
    return Init_AckermannMuxEnvelope_apply_sequence(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_source_sequence
{
public:
  explicit Init_AckermannMuxEnvelope_source_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_selection_sequence source_sequence(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_source_sequence_type arg)
  {
    msg_.source_sequence = std::move(arg);
    return Init_AckermannMuxEnvelope_selection_sequence(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_priority
{
public:
  explicit Init_AckermannMuxEnvelope_priority(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_source_sequence priority(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_priority_type arg)
  {
    msg_.priority = std::move(arg);
    return Init_AckermannMuxEnvelope_source_sequence(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_source_topic
{
public:
  explicit Init_AckermannMuxEnvelope_source_topic(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_priority source_topic(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_source_topic_type arg)
  {
    msg_.source_topic = std::move(arg);
    return Init_AckermannMuxEnvelope_priority(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_source_name
{
public:
  explicit Init_AckermannMuxEnvelope_source_name(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_source_topic source_name(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_source_name_type arg)
  {
    msg_.source_name = std::move(arg);
    return Init_AckermannMuxEnvelope_source_topic(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_watchdog_instance_id
{
public:
  explicit Init_AckermannMuxEnvelope_watchdog_instance_id(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_source_name watchdog_instance_id(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_watchdog_instance_id_type arg)
  {
    msg_.watchdog_instance_id = std::move(arg);
    return Init_AckermannMuxEnvelope_source_name(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_mux_instance_id
{
public:
  explicit Init_AckermannMuxEnvelope_mux_instance_id(::ackermann_mux_msgs::msg::AckermannMuxEnvelope & msg)
  : msg_(msg)
  {}
  Init_AckermannMuxEnvelope_watchdog_instance_id mux_instance_id(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_mux_instance_id_type arg)
  {
    msg_.mux_instance_id = std::move(arg);
    return Init_AckermannMuxEnvelope_watchdog_instance_id(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

class Init_AckermannMuxEnvelope_command
{
public:
  Init_AckermannMuxEnvelope_command()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AckermannMuxEnvelope_mux_instance_id command(::ackermann_mux_msgs::msg::AckermannMuxEnvelope::_command_type arg)
  {
    msg_.command = std::move(arg);
    return Init_AckermannMuxEnvelope_mux_instance_id(msg_);
  }

private:
  ::ackermann_mux_msgs::msg::AckermannMuxEnvelope msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::ackermann_mux_msgs::msg::AckermannMuxEnvelope>()
{
  return ackermann_mux_msgs::msg::builder::Init_AckermannMuxEnvelope_command();
}

}  // namespace ackermann_mux_msgs

#endif  // ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__BUILDER_HPP_
