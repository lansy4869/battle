// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_HPP_
#define ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_HPP_

#include <rosidl_runtime_cpp/bounded_vector.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>


// Include directives for member types
// Member 'command'
#include "ackermann_msgs/msg/detail/ackermann_drive_stamped__struct.hpp"
// Member 'mux_instance_id'
// Member 'watchdog_instance_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.hpp"
// Member 'apply_publish_ros_stamp'
#include "builtin_interfaces/msg/detail/time__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__ackermann_mux_msgs__msg__AckermannMuxEnvelope __attribute__((deprecated))
#else
# define DEPRECATED__ackermann_mux_msgs__msg__AckermannMuxEnvelope __declspec(deprecated)
#endif

namespace ackermann_mux_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct AckermannMuxEnvelope_
{
  using Type = AckermannMuxEnvelope_<ContainerAllocator>;

  explicit AckermannMuxEnvelope_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : command(_init),
    mux_instance_id(_init),
    watchdog_instance_id(_init),
    apply_publish_ros_stamp(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source_name = "";
      this->source_topic = "";
      this->priority = 0;
      this->source_sequence = 0ull;
      this->selection_sequence = 0ull;
      this->apply_sequence = 0ull;
      this->source_receive_steady_ns = 0ll;
      this->source_deadline_steady_ns = 0ll;
      this->selection_steady_ns = 0ll;
      this->apply_publish_steady_ns = 0ll;
      this->watchdog_stop = false;
    }
  }

  explicit AckermannMuxEnvelope_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : command(_alloc, _init),
    mux_instance_id(_alloc, _init),
    watchdog_instance_id(_alloc, _init),
    source_name(_alloc),
    source_topic(_alloc),
    apply_publish_ros_stamp(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source_name = "";
      this->source_topic = "";
      this->priority = 0;
      this->source_sequence = 0ull;
      this->selection_sequence = 0ull;
      this->apply_sequence = 0ull;
      this->source_receive_steady_ns = 0ll;
      this->source_deadline_steady_ns = 0ll;
      this->selection_steady_ns = 0ll;
      this->apply_publish_steady_ns = 0ll;
      this->watchdog_stop = false;
    }
  }

  // field types and members
  using _command_type =
    ackermann_msgs::msg::AckermannDriveStamped_<ContainerAllocator>;
  _command_type command;
  using _mux_instance_id_type =
    unique_identifier_msgs::msg::UUID_<ContainerAllocator>;
  _mux_instance_id_type mux_instance_id;
  using _watchdog_instance_id_type =
    unique_identifier_msgs::msg::UUID_<ContainerAllocator>;
  _watchdog_instance_id_type watchdog_instance_id;
  using _source_name_type =
    std::basic_string<char, std::char_traits<char>, typename ContainerAllocator::template rebind<char>::other>;
  _source_name_type source_name;
  using _source_topic_type =
    std::basic_string<char, std::char_traits<char>, typename ContainerAllocator::template rebind<char>::other>;
  _source_topic_type source_topic;
  using _priority_type =
    uint8_t;
  _priority_type priority;
  using _source_sequence_type =
    uint64_t;
  _source_sequence_type source_sequence;
  using _selection_sequence_type =
    uint64_t;
  _selection_sequence_type selection_sequence;
  using _apply_sequence_type =
    uint64_t;
  _apply_sequence_type apply_sequence;
  using _source_receive_steady_ns_type =
    int64_t;
  _source_receive_steady_ns_type source_receive_steady_ns;
  using _source_deadline_steady_ns_type =
    int64_t;
  _source_deadline_steady_ns_type source_deadline_steady_ns;
  using _selection_steady_ns_type =
    int64_t;
  _selection_steady_ns_type selection_steady_ns;
  using _apply_publish_ros_stamp_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _apply_publish_ros_stamp_type apply_publish_ros_stamp;
  using _apply_publish_steady_ns_type =
    int64_t;
  _apply_publish_steady_ns_type apply_publish_steady_ns;
  using _watchdog_stop_type =
    bool;
  _watchdog_stop_type watchdog_stop;

  // setters for named parameter idiom
  Type & set__command(
    const ackermann_msgs::msg::AckermannDriveStamped_<ContainerAllocator> & _arg)
  {
    this->command = _arg;
    return *this;
  }
  Type & set__mux_instance_id(
    const unique_identifier_msgs::msg::UUID_<ContainerAllocator> & _arg)
  {
    this->mux_instance_id = _arg;
    return *this;
  }
  Type & set__watchdog_instance_id(
    const unique_identifier_msgs::msg::UUID_<ContainerAllocator> & _arg)
  {
    this->watchdog_instance_id = _arg;
    return *this;
  }
  Type & set__source_name(
    const std::basic_string<char, std::char_traits<char>, typename ContainerAllocator::template rebind<char>::other> & _arg)
  {
    this->source_name = _arg;
    return *this;
  }
  Type & set__source_topic(
    const std::basic_string<char, std::char_traits<char>, typename ContainerAllocator::template rebind<char>::other> & _arg)
  {
    this->source_topic = _arg;
    return *this;
  }
  Type & set__priority(
    const uint8_t & _arg)
  {
    this->priority = _arg;
    return *this;
  }
  Type & set__source_sequence(
    const uint64_t & _arg)
  {
    this->source_sequence = _arg;
    return *this;
  }
  Type & set__selection_sequence(
    const uint64_t & _arg)
  {
    this->selection_sequence = _arg;
    return *this;
  }
  Type & set__apply_sequence(
    const uint64_t & _arg)
  {
    this->apply_sequence = _arg;
    return *this;
  }
  Type & set__source_receive_steady_ns(
    const int64_t & _arg)
  {
    this->source_receive_steady_ns = _arg;
    return *this;
  }
  Type & set__source_deadline_steady_ns(
    const int64_t & _arg)
  {
    this->source_deadline_steady_ns = _arg;
    return *this;
  }
  Type & set__selection_steady_ns(
    const int64_t & _arg)
  {
    this->selection_steady_ns = _arg;
    return *this;
  }
  Type & set__apply_publish_ros_stamp(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->apply_publish_ros_stamp = _arg;
    return *this;
  }
  Type & set__apply_publish_steady_ns(
    const int64_t & _arg)
  {
    this->apply_publish_steady_ns = _arg;
    return *this;
  }
  Type & set__watchdog_stop(
    const bool & _arg)
  {
    this->watchdog_stop = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> *;
  using ConstRawPtr =
    const ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__ackermann_mux_msgs__msg__AckermannMuxEnvelope
    std::shared_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__ackermann_mux_msgs__msg__AckermannMuxEnvelope
    std::shared_ptr<ackermann_mux_msgs::msg::AckermannMuxEnvelope_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const AckermannMuxEnvelope_ & other) const
  {
    if (this->command != other.command) {
      return false;
    }
    if (this->mux_instance_id != other.mux_instance_id) {
      return false;
    }
    if (this->watchdog_instance_id != other.watchdog_instance_id) {
      return false;
    }
    if (this->source_name != other.source_name) {
      return false;
    }
    if (this->source_topic != other.source_topic) {
      return false;
    }
    if (this->priority != other.priority) {
      return false;
    }
    if (this->source_sequence != other.source_sequence) {
      return false;
    }
    if (this->selection_sequence != other.selection_sequence) {
      return false;
    }
    if (this->apply_sequence != other.apply_sequence) {
      return false;
    }
    if (this->source_receive_steady_ns != other.source_receive_steady_ns) {
      return false;
    }
    if (this->source_deadline_steady_ns != other.source_deadline_steady_ns) {
      return false;
    }
    if (this->selection_steady_ns != other.selection_steady_ns) {
      return false;
    }
    if (this->apply_publish_ros_stamp != other.apply_publish_ros_stamp) {
      return false;
    }
    if (this->apply_publish_steady_ns != other.apply_publish_steady_ns) {
      return false;
    }
    if (this->watchdog_stop != other.watchdog_stop) {
      return false;
    }
    return true;
  }
  bool operator!=(const AckermannMuxEnvelope_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct AckermannMuxEnvelope_

// alias to use template instance with default allocator
using AckermannMuxEnvelope =
  ackermann_mux_msgs::msg::AckermannMuxEnvelope_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace ackermann_mux_msgs

#endif  // ACKERMANN_MUX_MSGS__MSG__DETAIL__ACKERMANN_MUX_ENVELOPE__STRUCT_HPP_
