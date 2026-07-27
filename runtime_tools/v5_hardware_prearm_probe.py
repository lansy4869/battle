#!/usr/bin/env python3
"""Same-domain pre-arm evidence probe for the raised-wheel v5 chain."""

import argparse
import json
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy, LaserScan, PointCloud2
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64, String
from vesc_msgs.msg import VescStateStamped


class PrearmProbe(Node):
    def __init__(self):
        super().__init__("v5_hardware_prearm_probe")
        self.counts = {
            "candidate": 0,
            "adaptive_debug": 0,
            "front_clearance": 0,
            "raw_cloud": 0,
            "obstacle_cloud": 0,
            "scan": 0,
            "odom": 0,
            "joy": 0,
            "guard_command": 0,
            "guard_status": 0,
            "guard_armed": 0,
            "motor_erpm_command": 0,
            "servo_command": 0,
            "vesc_telemetry": 0,
        }
        self.max_abs_guard_speed = 0.0
        self.max_abs_guard_steering = 0.0
        self.max_abs_motor_erpm_command = 0.0
        self.max_abs_vesc_speed_erpm = 0.0
        self.servo_min = math.inf
        self.servo_max = -math.inf
        self.non_finite_count = 0
        self.armed_true_count = 0
        self.deadman_pressed_count = 0
        self.status_values = set()
        self.vesc_fault_codes = set()
        self.vesc_voltage_min = math.inf
        self.candidate_speed_min = math.inf
        self.candidate_speed_max = -math.inf
        self.candidate_positive_count = 0
        self.scan_range_min = math.inf
        self.scan_range_min_angle_rad = math.nan
        self.scan_front_min = math.inf
        self.scan_near_025_count = 0
        self.scan_near_025_angle_min_rad = math.inf
        self.scan_near_025_angle_max_rad = -math.inf
        self.adaptive_final_speed_min = math.inf
        self.adaptive_final_speed_max = -math.inf
        self.adaptive_minimum_clearance_min = math.inf
        self.adaptive_front_clearance_min = math.inf
        self.adaptive_reason_codes = set()
        self.adaptive_emergency_count = 0
        self.front_clearance_min = math.inf

        self.create_subscription(
            AckermannDriveStamped,
            "/drive_v5_shadow",
            self._candidate,
            10,
        )
        self.create_subscription(
            Float32MultiArray,
            "/battle_fast2/adaptive_speed_debug",
            self._adaptive_debug,
            10,
        )
        self.create_subscription(
            Float32,
            "/battle_fast2/front_clearance_m",
            self._front_clearance,
            10,
        )
        self.create_subscription(
            PointCloud2,
            "/livox/lidar/pointcloud",
            self._raw_cloud,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2,
            "/segmentation/obstacle",
            self._obstacle_cloud,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan,
            "/scan",
            self._scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(Joy, "/joy", self._joy, 10)
        self.create_subscription(
            AckermannDriveStamped,
            "/v5_hw/ackermann_cmd",
            self._guard_command,
            10,
        )
        self.create_subscription(
            String,
            "/v5_hardware_guard/status",
            self._guard_status,
            10,
        )
        self.create_subscription(
            Bool,
            "/v5_hardware_guard/armed",
            self._guard_armed,
            10,
        )
        self.create_subscription(
            Float64,
            "/v5_hw/commands/motor/speed",
            self._motor_erpm,
            10,
        )
        self.create_subscription(
            Float64,
            "/v5_hw/commands/servo/position",
            self._servo,
            10,
        )
        self.create_subscription(
            VescStateStamped,
            "/v5_hw/sensors/core",
            self._vesc,
            10,
        )

    def _finite(self, *values):
        if not all(math.isfinite(float(value)) for value in values):
            self.non_finite_count += 1
            return False
        return True

    def _candidate(self, msg):
        self.counts["candidate"] += 1
        speed = float(msg.drive.speed)
        if self._finite(speed, msg.drive.steering_angle):
            self.candidate_speed_min = min(self.candidate_speed_min, speed)
            self.candidate_speed_max = max(self.candidate_speed_max, speed)
            if speed > 1.0e-6:
                self.candidate_positive_count += 1

    def _adaptive_debug(self, msg):
        self.counts["adaptive_debug"] += 1
        values = [float(value) for value in msg.data]
        if len(values) < 17:
            return
        if math.isfinite(values[8]):
            self.adaptive_final_speed_min = min(
                self.adaptive_final_speed_min,
                values[8],
            )
            self.adaptive_final_speed_max = max(
                self.adaptive_final_speed_max,
                values[8],
            )
        if math.isfinite(values[10]):
            self.adaptive_minimum_clearance_min = min(
                self.adaptive_minimum_clearance_min,
                values[10],
            )
        if math.isfinite(values[11]):
            self.adaptive_front_clearance_min = min(
                self.adaptive_front_clearance_min,
                values[11],
            )
        if math.isfinite(values[13]):
            self.adaptive_reason_codes.add(values[13])
        if values[16] > 0.5:
            self.adaptive_emergency_count += 1

    def _front_clearance(self, msg):
        self.counts["front_clearance"] += 1
        value = float(msg.data)
        if self._finite(value):
            self.front_clearance_min = min(self.front_clearance_min, value)

    def _raw_cloud(self, msg):
        self.counts["raw_cloud"] += 1
        if int(msg.width) <= 0:
            self.non_finite_count += 1

    def _obstacle_cloud(self, msg):
        self.counts["obstacle_cloud"] += 1
        if int(msg.width) <= 0:
            self.non_finite_count += 1

    def _scan(self, msg):
        self.counts["scan"] += 1
        self._finite(msg.angle_min, msg.angle_max, msg.angle_increment)
        front_ranges = []
        for index, value in enumerate(msg.ranges):
            angle = float(msg.angle_min) + index * float(msg.angle_increment)
            numeric = float(value)
            if not math.isfinite(numeric) or numeric <= 0.0:
                continue
            if numeric < self.scan_range_min:
                self.scan_range_min = numeric
                self.scan_range_min_angle_rad = angle
            if numeric <= 0.25:
                self.scan_near_025_count += 1
                self.scan_near_025_angle_min_rad = min(
                    self.scan_near_025_angle_min_rad,
                    angle,
                )
                self.scan_near_025_angle_max_rad = max(
                    self.scan_near_025_angle_max_rad,
                    angle,
                )
            if abs(angle) <= math.radians(6.0):
                front_ranges.append(numeric)
        if front_ranges:
            self.scan_front_min = min(self.scan_front_min, min(front_ranges))

    def _odom(self, msg):
        self.counts["odom"] += 1
        self._finite(
            msg.twist.twist.linear.x,
            msg.twist.twist.angular.z,
        )

    def _joy(self, msg):
        self.counts["joy"] += 1
        if len(msg.buttons) > 5 and bool(msg.buttons[5]):
            self.deadman_pressed_count += 1

    def _guard_command(self, msg):
        self.counts["guard_command"] += 1
        speed = float(msg.drive.speed)
        steering = float(msg.drive.steering_angle)
        if self._finite(speed, steering):
            self.max_abs_guard_speed = max(self.max_abs_guard_speed, abs(speed))
            self.max_abs_guard_steering = max(
                self.max_abs_guard_steering,
                abs(steering),
            )

    def _guard_status(self, msg):
        self.counts["guard_status"] += 1
        self.status_values.add(str(msg.data))

    def _guard_armed(self, msg):
        self.counts["guard_armed"] += 1
        if bool(msg.data):
            self.armed_true_count += 1

    def _motor_erpm(self, msg):
        self.counts["motor_erpm_command"] += 1
        value = float(msg.data)
        if self._finite(value):
            self.max_abs_motor_erpm_command = max(
                self.max_abs_motor_erpm_command,
                abs(value),
            )

    def _servo(self, msg):
        self.counts["servo_command"] += 1
        value = float(msg.data)
        if self._finite(value):
            self.servo_min = min(self.servo_min, value)
            self.servo_max = max(self.servo_max, value)

    def _vesc(self, msg):
        self.counts["vesc_telemetry"] += 1
        speed = float(msg.state.speed)
        voltage = float(msg.state.voltage_input)
        if self._finite(speed, voltage):
            self.max_abs_vesc_speed_erpm = max(
                self.max_abs_vesc_speed_erpm,
                abs(speed),
            )
            self.vesc_voltage_min = min(self.vesc_voltage_min, voltage)
        self.vesc_fault_codes.add(int(msg.state.fault_code))

    def _endpoint_nodes(self, topic, publishers):
        try:
            if publishers:
                infos = self.get_publishers_info_by_topic(topic)
            else:
                infos = self.get_subscriptions_info_by_topic(topic)
        except (AttributeError, RuntimeError):
            return []
        return sorted(
            {
                str(info.node_name)
                for info in infos
                if str(info.node_name) != "v5_hardware_prearm_probe"
            }
        )

    def report(self, phase):
        topology = {}
        for topic in (
            "/drive_v5_shadow",
            "/v5_hw/ackermann_cmd",
            "/v5_hw/commands/motor/speed",
            "/v5_hw/commands/servo/position",
            "/commands/motor/speed",
            "/drive",
        ):
            topology[topic] = {
                "publishers": self._endpoint_nodes(topic, True),
                "subscriptions": self._endpoint_nodes(topic, False),
            }

        if phase == "sensor":
            required_streams = (
                "candidate",
                "raw_cloud",
                "scan",
                "joy",
                "guard_command",
                "guard_status",
                "guard_armed",
            )
        else:
            required_streams = (
                "candidate",
                "raw_cloud",
                "scan",
                "odom",
                "joy",
                "guard_command",
                "guard_status",
                "guard_armed",
                "motor_erpm_command",
                "servo_command",
                "vesc_telemetry",
            )

        checks = {
            "all_required_streams_present": all(
                self.counts[name] > 0 for name in required_streams
            ),
            "guard_remained_disarmed": (
                self.armed_true_count == 0
                and self.status_values == {"disarmed"}
            ),
            "guard_output_zero": (
                self.max_abs_guard_speed <= 1.0e-9
                and self.max_abs_guard_steering <= 1.0e-9
            ),
            "candidate_positive_speed_stable": (
                self.counts["candidate"] > 0
                and self.candidate_positive_count
                / float(self.counts["candidate"])
                >= 0.95
            ),
            "motor_erpm_command_zero": (
                self.max_abs_motor_erpm_command <= 1.0e-9
            ),
            "servo_command_bounded": (
                math.isfinite(self.servo_min)
                and math.isfinite(self.servo_max)
                and 0.15 <= self.servo_min <= self.servo_max <= 0.85
            ),
            "all_values_finite": self.non_finite_count == 0,
            "candidate_topology": (
                topology["/drive_v5_shadow"]["publishers"] == ["wall_following2"]
                and topology["/drive_v5_shadow"]["subscriptions"]
                == ["v5_hardware_guard"]
            ),
            "no_global_motor_bypass": (
                topology["/commands/motor/speed"]["publishers"] == []
                and topology["/drive"]["publishers"] == []
            ),
        }
        if phase == "sensor":
            checks["guard_topology"] = (
                topology["/v5_hw/ackermann_cmd"]["publishers"]
                == ["v5_hardware_guard"]
                and topology["/v5_hw/ackermann_cmd"]["subscriptions"] == []
            )
            checks["motor_topology"] = (
                topology["/v5_hw/commands/motor/speed"]["publishers"] == []
                and topology["/v5_hw/commands/motor/speed"]["subscriptions"]
                == []
            )
            checks["servo_command_bounded"] = True
        else:
            checks["guard_topology"] = (
                topology["/v5_hw/ackermann_cmd"]["publishers"]
                == ["v5_hardware_guard"]
                and topology["/v5_hw/ackermann_cmd"]["subscriptions"]
                == ["ackermann_to_vesc_node"]
            )
            checks["motor_topology"] = (
                topology["/v5_hw/commands/motor/speed"]["publishers"]
                == ["ackermann_to_vesc_node"]
                and topology["/v5_hw/commands/motor/speed"]["subscriptions"]
                == ["vesc_driver"]
            )
        if phase == "full":
            checks.update(
                {
                    "vesc_stationary": self.max_abs_vesc_speed_erpm <= 100.0,
                    "vesc_no_fault": self.vesc_fault_codes == {0},
                    "vesc_powered": self.vesc_voltage_min > 5.0,
                }
            )
        return {
            "phase": phase,
            "verdict": "PASS" if all(checks.values()) else "FAIL",
            "checks": checks,
            "counts": self.counts,
            "candidate_speed_min_mps": self.candidate_speed_min,
            "candidate_speed_max_mps": self.candidate_speed_max,
            "candidate_positive_count": self.candidate_positive_count,
            "candidate_positive_rate": (
                0.0
                if self.counts["candidate"] == 0
                else self.candidate_positive_count
                / float(self.counts["candidate"])
            ),
            "scan_range_min_m": self.scan_range_min,
            "scan_range_min_angle_rad": self.scan_range_min_angle_rad,
            "scan_front_min_m": self.scan_front_min,
            "scan_near_025_count": self.scan_near_025_count,
            "scan_near_025_angle_min_rad": self.scan_near_025_angle_min_rad,
            "scan_near_025_angle_max_rad": self.scan_near_025_angle_max_rad,
            "adaptive_final_speed_min_mps": self.adaptive_final_speed_min,
            "adaptive_final_speed_max_mps": self.adaptive_final_speed_max,
            "adaptive_minimum_clearance_min_m": (
                self.adaptive_minimum_clearance_min
            ),
            "adaptive_front_clearance_min_m": self.adaptive_front_clearance_min,
            "adaptive_reason_codes": sorted(self.adaptive_reason_codes),
            "adaptive_emergency_count": self.adaptive_emergency_count,
            "front_clearance_min_m": self.front_clearance_min,
            "armed_true_count": self.armed_true_count,
            "deadman_pressed_count": self.deadman_pressed_count,
            "status_values": sorted(self.status_values),
            "max_abs_guard_speed_mps": self.max_abs_guard_speed,
            "max_abs_guard_steering_rad": self.max_abs_guard_steering,
            "max_abs_motor_erpm_command": self.max_abs_motor_erpm_command,
            "max_abs_vesc_speed_erpm": self.max_abs_vesc_speed_erpm,
            "vesc_voltage_min_v": self.vesc_voltage_min,
            "vesc_fault_codes": sorted(self.vesc_fault_codes),
            "servo_command_min": self.servo_min,
            "servo_command_max": self.servo_max,
            "non_finite_count": self.non_finite_count,
            "topology": topology,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=4.0)
    parser.add_argument(
        "--phase",
        choices=("sensor", "full"),
        default="full",
    )
    parsed = parser.parse_args()

    rclpy.init()
    node = PrearmProbe()
    deadline = time.monotonic() + max(0.5, parsed.duration)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        report = node.report(parsed.phase)
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0 if report["verdict"] == "PASS" else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
