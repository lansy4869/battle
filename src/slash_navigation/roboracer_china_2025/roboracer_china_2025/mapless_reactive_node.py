# Copyright 2026 jetson
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS 2 wrapper for deterministic mapless reactive planning."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import SetBool

from .mapless_reactive import MaplessReactivePlanner, PlannerConfig


def _finite(value, fallback=0.0):
    value = float(value)
    return value if math.isfinite(value) else float(fallback)


class MaplessReactiveNode(Node):
    def __init__(self):
        super().__init__('mapless_reactive_node')
        defaults = PlannerConfig()
        parameter_defaults = {
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'imu_topic': '/livox/imu',
            'drive_topic': '/drive',
            'armed_on_start': False,
            'scan_timeout_s': 0.25,
            'odom_timeout_s': 0.25,
            'imu_timeout_s': 0.10,
            'startup_fresh_frames': 5,
            'cautious_duration_s': 1.0,
            'fault_latch_s': 1.0,
            'no_return_cap': defaults.no_return_cap,
            'sensor_x': defaults.sensor_x,
            'sensor_y': defaults.sensor_y,
            'sensor_yaw': defaults.sensor_yaw,
            'maximum_invalid_fraction': defaults.maximum_invalid_fraction,
            'minimum_hit_fraction': defaults.minimum_hit_fraction,
            'inflation_radius': defaults.inflation_radius,
            'disparity_jump': defaults.disparity_jump,
            'collision_fov': defaults.collision_fov,
            'wheelbase': defaults.wheelbase,
            'steering_min': defaults.steering_min,
            'steering_max': defaults.steering_max,
            'steering_samples': defaults.steering_samples,
            'footprint_rear': defaults.footprint_rear,
            'footprint_front': defaults.footprint_front,
            'footprint_half_width': defaults.footprint_half_width,
            'path_step': defaults.path_step,
            'steering_slew': defaults.steering_slew,
            'hard_stop_distance': defaults.hard_stop_distance,
            'speed_cap': defaults.speed_cap,
            'reactive_speed_cap': defaults.reactive_speed_cap,
            'cautious_speed_cap': defaults.cautious_speed_cap,
            'acceleration_slew': defaults.acceleration_slew,
            'visibility_margin': defaults.visibility_margin,
            'soft_ttc': defaults.soft_ttc,
            'hard_ttc': defaults.hard_ttc,
            'lateral_acceleration': defaults.lateral_acceleration,
        }
        for name, value in parameter_defaults.items():
            self.declare_parameter(name, value)

        config_names = [
            'no_return_cap', 'sensor_x', 'sensor_y', 'sensor_yaw',
            'maximum_invalid_fraction', 'minimum_hit_fraction',
            'inflation_radius', 'disparity_jump', 'collision_fov', 'wheelbase',
            'steering_min', 'steering_max', 'steering_samples',
            'footprint_rear', 'footprint_front',
            'footprint_half_width', 'path_step', 'steering_slew',
            'hard_stop_distance', 'speed_cap', 'reactive_speed_cap',
            'cautious_speed_cap', 'acceleration_slew',
            'visibility_margin', 'soft_ttc', 'hard_ttc',
            'lateral_acceleration']
        config_values = {
            name: self.get_parameter(name).value for name in config_names}
        self.planner = MaplessReactivePlanner(PlannerConfig(**config_values))

        self.scan_timeout = float(self.get_parameter('scan_timeout_s').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout_s').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_s').value)
        self.fresh_required = int(
            self.get_parameter('startup_fresh_frames').value)
        self.cautious_duration = float(
            self.get_parameter('cautious_duration_s').value)
        self.fault_latch_duration = float(
            self.get_parameter('fault_latch_s').value)
        if self.fresh_required < 1:
            raise ValueError('startup_fresh_frames must be positive')

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            str(self.get_parameter('drive_topic').value), 1)
        self.status_pub = self.create_publisher(
            DiagnosticArray, '/mapless_reactive/status', 10)
        self.create_subscription(
            LaserScan, str(self.get_parameter('scan_topic').value),
            self._scan_callback, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value),
            self._odom_callback, qos_profile_sensor_data)
        self.create_subscription(
            Imu, str(self.get_parameter('imu_topic').value),
            self._imu_callback, qos_profile_sensor_data)
        self.arm_service = self.create_service(
            SetBool, '/mapless_reactive/arm', self._arm_callback)
        self.health_timer = self.create_timer(0.05, self._health_tick)
        self.status_timer = self.create_timer(0.5, self._publish_status)

        self.armed = bool(self.get_parameter('armed_on_start').value)
        self.scan_arrival = None
        self.odom_arrival = None
        self.imu_arrival = None
        self.measured_speed = 0.0
        self.yaw_rate = None
        self.fresh_scan_count = 0
        self.fresh_odom_count = 0
        self.armed_since = None
        self.last_plan_time = None
        self.last_nonzero_publish = None
        self.fault_since = None
        self.fault_latched = False
        self.state = 'DISARMED' if not self.armed else 'WAITING_FRESH_DATA'
        self.reason = 'startup_disarmed' if not self.armed else 'startup'
        self.last_result = None
        self.last_compute_ms = 0.0
        self.maximum_compute_ms = 0.0
        self._publish_zero('startup')
        self.get_logger().info(
            'Slash-MARC started %s; arm service: /mapless_reactive/arm' %
            ('ARMED' if self.armed else 'DISARMED'))

    @staticmethod
    def _now():
        return time.monotonic()

    def _age(self, stamp):
        return math.inf if stamp is None else max(0.0, self._now() - stamp)

    def _odom_callback(self, message):
        now = self._now()
        speed = _finite(message.twist.twist.linear.x)
        self.measured_speed = speed
        self.odom_arrival = now
        self.fresh_odom_count = min(
            self.fresh_required, self.fresh_odom_count + 1)

    def _imu_callback(self, message):
        value = float(message.angular_velocity.z)
        if math.isfinite(value) and abs(value) > 1.0e-8:
            self.yaw_rate = value
            self.imu_arrival = self._now()

    def _healthy_for_motion(self):
        if self._age(self.scan_arrival) > self.scan_timeout:
            return False, 'scan_stale'
        if self._age(self.odom_arrival) > self.odom_timeout:
            return False, 'odom_stale'
        if (self.fresh_scan_count < self.fresh_required or
                self.fresh_odom_count < self.fresh_required):
            return False, 'fresh_handshake'
        return True, ''

    def _scan_callback(self, message):
        now = self._now()
        dt = 0.10 if self.last_plan_time is None else max(
            1.0e-3, min(0.25, now - self.last_plan_time))
        self.last_plan_time = now
        self.scan_arrival = now
        self.fresh_scan_count = min(
            self.fresh_required, self.fresh_scan_count + 1)
        if not self.armed or self.fault_latched:
            self._publish_zero(
                'fault_latched' if self.fault_latched else 'disarmed')
            return
        healthy, reason = self._healthy_for_motion()
        if not healthy:
            self._note_fault(reason)
            self._publish_zero(reason)
            return

        if self.armed_since is None:
            self.armed_since = now
        cautious = now - self.armed_since < self.cautious_duration
        yaw_rate = (self.yaw_rate if self._age(self.imu_arrival) <=
                    self.imu_timeout else None)
        started = time.perf_counter()
        result = self.planner.plan(
            message.ranges, message.angle_min, message.angle_increment,
            message.range_min, message.range_max, self.measured_speed, dt,
            cautious=cautious, yaw_rate=yaw_rate)
        self.last_compute_ms = (time.perf_counter() - started) * 1000.0
        self.maximum_compute_ms = max(
            self.maximum_compute_ms, self.last_compute_ms)
        self.last_result = result
        if result.speed <= 0.0:
            self._note_fault(result.reason)
        else:
            self.fault_since = None
        if self.fault_latched:
            self.state = 'STOPPED_FAULT'
        else:
            self.state = (
                'CAUTIOUS' if cautious and result.speed > 0.0 else
                ('RUN_CORRIDOR' if result.mode == 'corridor' else
                 ('RUN_REACTIVE' if result.mode == 'reactive' else
                  'STOPPED')))
        self.reason = result.reason
        self._publish_command(result.steering, result.speed)

    def _note_fault(self, reason):
        now = self._now()
        if self.fault_since is None:
            self.fault_since = now
        if now - self.fault_since >= self.fault_latch_duration:
            self.fault_latched = True
            self.armed = False
            self.state = 'STOPPED_FAULT'
            self.reason = reason

    def _publish_command(self, steering, speed):
        command = AckermannDriveStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.drive.steering_angle = _finite(steering)
        command.drive.speed = max(0.0, _finite(speed))
        self.drive_pub.publish(command)
        if command.drive.speed > 0.0:
            self.last_nonzero_publish = self._now()

    def _publish_zero(self, reason):
        self.reason = reason
        steering = (0.0 if self.last_result is None else
                    self.last_result.steering)
        self._publish_command(steering, 0.0)

    def _health_tick(self):
        if not self.armed or self.fault_latched:
            self._publish_zero(
                'fault_latched' if self.fault_latched else 'disarmed')
            return
        healthy, reason = self._healthy_for_motion()
        if not healthy:
            self._note_fault(reason)
            self._publish_zero(reason)

    def _arm_callback(self, request, response):
        if not request.data:
            self.armed = False
            self.fault_latched = False
            self.fault_since = None
            self.armed_since = None
            self.state = 'DISARMED'
            self.reason = 'manual_disarm'
            self.planner.reset()
            self._publish_zero(self.reason)
            response.success = True
            response.message = 'disarmed; zero command published'
            return response

        healthy, reason = self._healthy_for_motion()
        if not healthy:
            response.success = False
            response.message = 'cannot arm: %s' % reason
            return response
        self.planner.reset()
        self.armed = True
        self.fault_latched = False
        self.fault_since = None
        self.armed_since = self._now()
        self.state = 'CAUTIOUS'
        self.reason = 'armed'
        response.success = True
        response.message = 'armed in cautious mode'
        return response

    def _publish_status(self):
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name = 'mapless_reactive/planner'
        status.hardware_id = 'slash_marc'
        status.level = (DiagnosticStatus.OK if self.armed and
                        not self.fault_latched else DiagnosticStatus.WARN)
        status.message = self.state
        result = self.last_result
        values = {
            'armed': str(self.armed).lower(),
            'fault_latched': str(self.fault_latched).lower(),
            'state': self.state,
            'reason': self.reason,
            'scan_age_s': '%.4f' % self._age(self.scan_arrival),
            'odom_age_s': '%.4f' % self._age(self.odom_arrival),
            'imu_age_s': '%.4f' % self._age(self.imu_arrival),
            'measured_speed_mps': '%.4f' % self.measured_speed,
            'compute_ms': '%.3f' % self.last_compute_ms,
            'maximum_compute_ms': '%.3f' % self.maximum_compute_ms,
            'mode': '' if result is None else result.mode,
            'command_speed_mps': '0.0' if result is None else
                                 '%.4f' % result.speed,
            'steering_rad': '0.0' if result is None else
                            '%.4f' % result.steering,
            'free_distance_m': '0.0' if result is None else
                               '%.4f' % result.free_distance,
            'corridor_confidence': '0.0' if result is None else
                                   '%.4f' % result.corridor_confidence,
        }
        status.values = [KeyValue(key=key, value=value)
                         for key, value in values.items()]
        array.status = [status]
        self.status_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = MaplessReactiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero('shutdown')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
