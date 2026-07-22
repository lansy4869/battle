// Copyright 2020 PAL Robotics S.L.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the PAL Robotics S.L. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*
 * @author Enrique Fernandez
 * @author Siegfried Gevatter
 * @author Jeremie Deray
 * @author Hongrui Zheng
 */

#include <ackermann_mux/ackermann_mux.hpp>
#include <ackermann_mux/topic_handle.hpp>
#include <ackermann_mux/ackermann_mux_diagnostics.hpp>
#include <ackermann_mux/ackermann_mux_diagnostics_status.hpp>
#include <ackermann_mux/utils.hpp>
#include <ackermann_mux/params_helpers.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <random>
#include <stdexcept>
#include <list>
#include <memory>
#include <string>

/**
 * @brief hasIncreasedAbsVelocity Check if the absolute velocity has increased
 * in any of the components: linear (abs(x)) or angular (abs(yaw))
 * @param old_drive Old velocity
 * @param new_drive New velocity
 * @return true is any of the absolute velocity components has increased
 */
bool hasIncreasedAbsVelocity(
  const ackermann_msgs::msg::AckermannDriveStamped & old_drive,
  const ackermann_msgs::msg::AckermannDriveStamped & new_drive)
{
  const auto old_linear_x = std::abs(old_drive.drive.speed);
  const auto new_linear_x = std::abs(new_drive.drive.speed);

  // const auto old_angular_z = std::abs(old_drive.drive.angular.z);
  // const auto new_angular_z = std::abs(new_drive.drive.angular.z);

  // return (old_linear_x < new_linear_x) || (old_angular_z < new_angular_z);
  return old_linear_x < new_linear_x;
}

namespace ackermann_mux
{
// see e.g. https://stackoverflow.com/a/40691657
constexpr std::chrono::duration<int64_t> AckermannMux::DIAGNOSTICS_PERIOD;

AckermannMux::AckermannMux()
: Node("ackermann_mux", "",
    rclcpp::NodeOptions().allow_undeclared_parameters(
      true).automatically_declare_parameters_from_overrides(true))
{
}

void AckermannMux::init()
{
  if (this->has_parameter("navigation_stop_timeout")) {
    navigation_stop_timeout_s_ = this->get_parameter(
      "navigation_stop_timeout").as_double();
  } else {
    navigation_stop_timeout_s_ = this->declare_parameter<double>(
      "navigation_stop_timeout", 0.30);
  }
  if (this->has_parameter("stop_schedule_margin")) {
    stop_schedule_margin_s_ = this->get_parameter(
      "stop_schedule_margin").as_double();
  } else {
    stop_schedule_margin_s_ = this->declare_parameter<double>(
      "stop_schedule_margin", 0.010);
  }
  if (navigation_stop_timeout_s_ <= stop_schedule_margin_s_) {
    throw std::runtime_error("navigation_stop_timeout must exceed stop_schedule_margin");
  }
  const auto envelope_topic = this->has_parameter("envelope_topic") ?
    this->get_parameter("envelope_topic").as_string() :
    this->declare_parameter<std::string>("envelope_topic", "/safety/mux_envelope");
  const auto selection_topic = this->has_parameter("selection_topic") ?
    this->get_parameter("selection_topic").as_string() :
    this->declare_parameter<std::string>("selection_topic", "/safety/mux_selection");
  selection_status_name_ = this->has_parameter("selection_status_name") ?
    this->get_parameter("selection_status_name").as_string() :
    this->declare_parameter<std::string>(
    "selection_status_name", "safety/mux_selection");

  std::random_device random;
  for (auto & byte : mux_instance_id_.uuid) {
    byte = static_cast<uint8_t>(random());
  }
  // UUID v4 variant/version bits make logs and tooling recognize the value.
  mux_instance_id_.uuid[6] = static_cast<uint8_t>((mux_instance_id_.uuid[6] & 0x0fU) | 0x40U);
  mux_instance_id_.uuid[8] = static_cast<uint8_t>((mux_instance_id_.uuid[8] & 0x3fU) | 0x80U);

  /// Get topics and locks:
  velocity_hs_ = std::make_shared<velocity_topic_container>();
  lock_hs_ = std::make_shared<lock_topic_container>();
  getTopicHandles("topics", *velocity_hs_);
  getTopicHandles("locks", *lock_hs_);

  /// Publisher for output topic:
  cmd_pub_ =
    this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
    "ackermann_cmd",
    rclcpp::QoS(rclcpp::KeepLast(1)));
  envelope_pub_ = this->create_publisher<ackermann_mux_msgs::msg::AckermannMuxEnvelope>(
    envelope_topic,
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
  selection_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    selection_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

  /// Diagnostics:
  diagnostics_ = std::make_shared<diagnostics_type>(this);
  status_ = std::make_shared<status_type>();
  status_->velocity_hs = velocity_hs_;
  status_->lock_hs = lock_hs_;

  diagnostics_timer_ = this->create_wall_timer(
    DIAGNOSTICS_PERIOD, [this]() -> void {
      updateDiagnostics();
    });
  arbitration_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&AckermannMux::checkSourceTransition, this));
}

int64_t AckermannMux::steadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void AckermannMux::updateDiagnostics()
{
  status_->priority = getLockPriority();
  diagnostics_->updateStatus(status_);
}

void AckermannMux::handleVelocity(
  VelocityTopicHandle & handle,
  const ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr &)
{
  auto * best = bestVelocity();
  if (best == &handle) {
    publishSelected(handle);
  }
}

VelocityTopicHandle * AckermannMux::bestVelocity()
{
  const auto lock_priority = getLockPriority();
  VelocityTopicHandle * best = nullptr;
  for (auto & handle : *velocity_hs_) {
    if (handle.isMasked(lock_priority) || !handle.hasMessage()) {
      continue;
    }
    if (best == nullptr || handle.getPriority() > best->getPriority()) {
      best = &handle;
    }
  }
  return best;
}

void AckermannMux::checkSourceTransition()
{
  auto * best = bestVelocity();
  if (best == nullptr) {
    active_source_.clear();
    return;
  }
  if (best->getName() != active_source_) {
    // Only a transition republishes a cached command. The normal active source
    // remains callback-driven, preserving the upstream command cadence.
    publishSelected(*best);
  }
}

void AckermannMux::publishSelected(VelocityTopicHandle & handle)
{
  const int64_t selection_ns = steadyNowNs();
  const int64_t margin_ns = static_cast<int64_t>(stop_schedule_margin_s_ * 1.0e9);
  double executable_timeout_s = navigation_stop_timeout_s_;
  if (handle.getName().find("teleop") != std::string::npos ||
    handle.getName().find("joystick") != std::string::npos)
  {
    executable_timeout_s = std::min(executable_timeout_s, handle.getTimeout().seconds());
  }

  ackermann_mux_msgs::msg::AckermannMuxEnvelope envelope;
  envelope.command = handle.getMessage();
  envelope.mux_instance_id = mux_instance_id_;
  // watchdog/apply fields deliberately remain their all-zero message defaults.
  envelope.source_name = handle.getName();
  envelope.source_topic = handle.getTopic();
  envelope.priority = static_cast<uint8_t>(handle.getPriority());
  envelope.source_sequence = handle.getSourceSequence();
  envelope.selection_sequence = ++selection_sequence_;
  envelope.source_receive_steady_ns = handle.getReceiveSteadyNs();
  envelope.source_deadline_steady_ns = handle.getReceiveSteadyNs() +
    static_cast<int64_t>(executable_timeout_s * 1.0e9) - margin_ns;
  envelope.selection_steady_ns = selection_ns;

  if (envelope.source_receive_steady_ns > selection_ns ||
    selection_ns >= envelope.source_deadline_steady_ns)
  {
    active_source_.clear();
    return;
  }

  last_cmd_ = envelope.command;
  active_source_ = handle.getName();
  cmd_pub_->publish(envelope.command);
  envelope_pub_->publish(envelope);
  publishSelectionDiagnostic(envelope);
}

void AckermannMux::publishSelectionDiagnostic(
  const ackermann_mux_msgs::msg::AckermannMuxEnvelope & envelope)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = this->now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.name = selection_status_name_;
  status.message = envelope.source_name;
  status.hardware_id = "ackermann_mux";
  const auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = value;
      status.values.push_back(item);
    };
  add("source_name", envelope.source_name);
  add("source_topic", envelope.source_topic);
  add("priority", std::to_string(envelope.priority));
  add("source_sequence", std::to_string(envelope.source_sequence));
  add("selection_sequence", std::to_string(envelope.selection_sequence));
  add("deadline_steady_ns", std::to_string(envelope.source_deadline_steady_ns));
  array.status.push_back(status);
  selection_pub_->publish(array);
}

template<typename T>
void AckermannMux::getTopicHandles(const std::string & param_name, std::list<T> & topic_hs)
{
  RCLCPP_DEBUG(get_logger(), "getTopicHandles: %s", param_name.c_str());

  rcl_interfaces::msg::ListParametersResult list = list_parameters({param_name}, 10);

  try {
    for (auto prefix : list.prefixes) {
      RCLCPP_DEBUG(get_logger(), "Prefix: %s", prefix.c_str());

      std::string topic;
      double timeout = 0;
      int priority = 0;

      auto nh = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});

      fetch_param(nh, prefix + ".topic", topic);
      fetch_param(nh, prefix + ".timeout", timeout);
      fetch_param(nh, prefix + ".priority", priority);

      RCLCPP_DEBUG(get_logger(), "Retrieved topic: %s", topic.c_str());
      RCLCPP_DEBUG(get_logger(), "Listed prefix: %.2f", timeout);
      RCLCPP_DEBUG(get_logger(), "Listed prefix: %d", priority);

      const auto separator = prefix.find_last_of('.');
      const std::string name = separator == std::string::npos ?
        prefix : prefix.substr(separator + 1);
      topic_hs.emplace_back(name, topic, std::chrono::duration<double>(timeout), priority, this);
    }
  } catch (const ParamsHelperException & e) {
    RCLCPP_FATAL(get_logger(), "Error parsing params '%s':\n\t%s", param_name.c_str(), e.what());
    throw e;
  }
}

int AckermannMux::getLockPriority()
{
  LockTopicHandle::priority_type priority = 0;

  /// max_element on the priority of lock topic handles satisfying
  /// that is locked:
  for (const auto & lock_h : *lock_hs_) {
    if (lock_h.isLocked()) {
      auto tmp = lock_h.getPriority();
      if (priority < tmp) {
        priority = tmp;
      }
    }
  }

  RCLCPP_DEBUG(get_logger(), "Priority = %d.", static_cast<int>(priority));

  return priority;
}

bool AckermannMux::hasPriority(const VelocityTopicHandle & ackermann)
{
  const auto * best = bestVelocity();
  return best != nullptr && best->getName() == ackermann.getName();
}

}  // namespace ackermann_mux
