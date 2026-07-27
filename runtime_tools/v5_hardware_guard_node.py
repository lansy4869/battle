#!/usr/bin/env python3
"""Raised-wheel-only ROS guard for the frozen Mapless-RH hybrid v5."""

import signal
import threading
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from v5_hardware_guard_core import (
    Candidate,
    GuardConfig,
    GuardInputs,
    evaluate_guard,
)


class V5HardwareGuard(Node):
    def __init__(self):
        super().__init__("v5_hardware_guard")
        self.declare_parameter("candidate_topic", "/drive_v5_shadow")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("joy_topic", "/joy")
        self.declare_parameter("output_topic", "/drive")
        self.declare_parameter("deadman_button", 5)
        self.declare_parameter("deadman_hold_s", 0.50)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("candidate_timeout_s", 0.20)
        self.declare_parameter("scan_timeout_s", 0.20)
        self.declare_parameter("odom_timeout_s", 0.20)
        self.declare_parameter("joy_timeout_s", 0.20)
        self.declare_parameter("max_speed_mps", 0.30)
        self.declare_parameter("max_steering_rad", 0.22)

        self._config = GuardConfig(
            candidate_timeout_s=float(
                self.get_parameter("candidate_timeout_s").value
            ),
            scan_timeout_s=float(self.get_parameter("scan_timeout_s").value),
            odom_timeout_s=float(self.get_parameter("odom_timeout_s").value),
            joy_timeout_s=float(self.get_parameter("joy_timeout_s").value),
            max_speed_mps=float(self.get_parameter("max_speed_mps").value),
            max_steering_rad=float(self.get_parameter("max_steering_rad").value),
        )
        self._deadman_button = int(self.get_parameter("deadman_button").value)
        self._deadman_hold_s = float(self.get_parameter("deadman_hold_s").value)

        self._candidate = None
        self._candidate_received_s = None
        self._scan_received_s = None
        self._odom_received_s = None
        self._joy_received_s = None
        self._deadman_pressed = False
        self._deadman_since_s = None
        self._armed = False
        self._last_reason = None

        self._drive_pub = self.create_publisher(
            AckermannDriveStamped,
            str(self.get_parameter("output_topic").value),
            10,
        )
        self._armed_pub = self.create_publisher(
            Bool,
            "/v5_hardware_guard/armed",
            10,
        )
        self._status_pub = self.create_publisher(
            String,
            "/v5_hardware_guard/status",
            10,
        )
        self.create_subscription(
            AckermannDriveStamped,
            str(self.get_parameter("candidate_topic").value),
            self._candidate_callback,
            10,
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._scan_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._odom_callback,
            10,
        )
        self.create_subscription(
            Joy,
            str(self.get_parameter("joy_topic").value),
            self._joy_callback,
            10,
        )
        self.create_service(
            SetBool,
            "/v5_hardware_guard/arm",
            self._arm_callback,
        )

        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / max(rate_hz, 1.0), self._timer_callback)
        self.get_logger().warn(
            "Raised-wheel guard DISARMED: hold Joy button %d, then arm. "
            "Hard limits speed=%.3f m/s steer=%.3f rad."
            % (
                self._deadman_button,
                self._config.max_speed_mps,
                self._config.max_steering_rad,
            )
        )

    @staticmethod
    def _now_s():
        return time.monotonic()

    def _candidate_callback(self, msg):
        self._candidate = Candidate(
            speed_mps=float(msg.drive.speed),
            steering_rad=float(msg.drive.steering_angle),
        )
        self._candidate_received_s = self._now_s()

    def _scan_callback(self, _msg):
        self._scan_received_s = self._now_s()

    def _odom_callback(self, _msg):
        self._odom_received_s = self._now_s()

    def _joy_callback(self, msg):
        now_s = self._now_s()
        self._joy_received_s = now_s
        pressed = (
            self._deadman_button >= 0
            and self._deadman_button < len(msg.buttons)
            and bool(msg.buttons[self._deadman_button])
        )
        if pressed and not self._deadman_pressed:
            self._deadman_since_s = now_s
        elif not pressed:
            self._deadman_since_s = None
        self._deadman_pressed = pressed

    def _inputs(self):
        return GuardInputs(
            now_s=self._now_s(),
            candidate=self._candidate,
            candidate_received_s=self._candidate_received_s,
            scan_received_s=self._scan_received_s,
            odom_received_s=self._odom_received_s,
            joy_received_s=self._joy_received_s,
            deadman_pressed=self._deadman_pressed,
        )

    def _arm_callback(self, request, response):
        if not request.data:
            self._armed = False
            self.publish_stop_burst(count=5, interval_s=0.01)
            response.success = True
            response.message = "disarmed_and_zeroed"
            return response

        now_s = self._now_s()
        held_s = (
            0.0
            if self._deadman_since_s is None
            else now_s - self._deadman_since_s
        )
        readiness = evaluate_guard(True, self._inputs(), self._config)
        if held_s < self._deadman_hold_s:
            response.success = False
            response.message = "deadman_not_held_long_enough"
            return response
        if not readiness.allow:
            response.success = False
            response.message = readiness.reason
            return response

        self._armed = True
        response.success = True
        response.message = "armed_raised_wheel_only"
        self.get_logger().warn("ARMED for raised-wheel test")
        return response

    def _publish(self, speed_mps, steering_rad):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.speed = float(speed_mps)
        msg.drive.steering_angle = float(steering_rad)
        self._drive_pub.publish(msg)

    def _publish_state(self, reason):
        armed_msg = Bool()
        armed_msg.data = bool(self._armed)
        self._armed_pub.publish(armed_msg)
        status_msg = String()
        status_msg.data = str(reason)
        self._status_pub.publish(status_msg)

    def _timer_callback(self):
        decision = evaluate_guard(self._armed, self._inputs(), self._config)
        if self._armed and not decision.allow:
            self._armed = False
            self.get_logger().error("Guard tripped and latched DISARMED: %s" % decision.reason)
            decision = evaluate_guard(False, self._inputs(), self._config)
        self._publish(decision.speed_mps, decision.steering_rad)
        self._publish_state(decision.reason)
        if decision.reason != self._last_reason:
            self.get_logger().info("Guard state: %s" % decision.reason)
            self._last_reason = decision.reason

    def publish_stop_burst(self, count=10, interval_s=0.02):
        self._armed = False
        for _ in range(max(1, int(count))):
            self._publish(0.0, 0.0)
            time.sleep(max(0.0, float(interval_s)))


def main(args=None):
    rclpy.init(args=args)
    stop_requested = threading.Event()
    node = V5HardwareGuard()

    def request_stop(_signum, _frame):
        stop_requested.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stop_requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.publish_stop_burst(count=20, interval_s=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
