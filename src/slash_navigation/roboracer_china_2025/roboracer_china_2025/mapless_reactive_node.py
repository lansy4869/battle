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
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data

from ackermann_msgs.msg import AckermannDriveStamped
from ackermann_mux_msgs.msg import AckermannMuxEnvelope
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import SetBool

from .mapless_reactive import MaplessReactivePlanner, PlannerConfig
from .mapless_reactive.applied_feedback import AppliedFeedbackGate


def _finite(value, fallback=0.0):
    value = float(value)
    return value if math.isfinite(value) else float(fallback)


class MaplessReactiveNode(Node):
    def __init__(self):
        super().__init__('mapless_reactive_node')
        defaults = PlannerConfig()
        parameter_defaults = {
            'direction_mode': defaults.direction_mode,
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'imu_topic': '/livox/imu',
            'drive_topic': '/drive',
            'applied_topic': '/safety/applied_envelope',
            'planner_source_name': 'mapless_reactive',
            'armed_on_start': False,
            'scan_timeout_s': 0.25,
            'odom_timeout_s': 0.25,
            'applied_timeout_s': 0.25,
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
            'speed_samples': defaults.speed_samples,
            'joint_horizon_s': defaults.joint_horizon_s,
            'speed_cap': defaults.speed_cap,
            'nominal_speed_cap': defaults.nominal_speed_cap,
            'reactive_speed_cap': defaults.reactive_speed_cap,
            'cautious_speed_cap': defaults.cautious_speed_cap,
            'confidence_blend_low': defaults.confidence_blend_low,
            'confidence_blend_high': defaults.confidence_blend_high,
            'acceleration_slew': defaults.acceleration_slew,
            'visibility_margin': defaults.visibility_margin,
            'soft_ttc': defaults.soft_ttc,
            'hard_ttc': defaults.hard_ttc,
            'lateral_acceleration': defaults.lateral_acceleration,
            'control_delay_s': defaults.control_delay_s,
            'braking_deceleration': defaults.braking_deceleration,
            'fast_min_confidence': defaults.fast_min_confidence,
            'fast_max_heading': defaults.fast_max_heading,
            'fast_max_curvature': defaults.fast_max_curvature,
            'fast_min_clearance': defaults.fast_min_clearance,
            'fast_enter_frames': defaults.fast_enter_frames,
            'recovery_speed_threshold': defaults.recovery_speed_threshold,
            'heading_slew_rate': defaults.heading_slew_rate,
            'creep_release_frames': defaults.creep_release_frames,
            'yaw_rate_preview_s': defaults.yaw_rate_preview_s,
            'yaw_residual_soft': defaults.yaw_residual_soft,
            'yaw_residual_hard': defaults.yaw_residual_hard,
            'absolute_speed_grid': defaults.absolute_speed_grid,
            'normalized_progress_weight': (
                defaults.normalized_progress_weight),
            'latched_fast_permit': defaults.latched_fast_permit,
            'gap_heading_fov': defaults.gap_heading_fov,
            'corridor_minimum_blend': defaults.corridor_minimum_blend,
            'corridor_support_threshold': defaults.corridor_support_threshold,
            'single_boundary_confidence': defaults.single_boundary_confidence,
            'cue_conflict_threshold': defaults.cue_conflict_threshold,
            'creep_min_distance': defaults.creep_min_distance,
            'creep_speed_cap': defaults.creep_speed_cap,
            'cue_maneuver_damping_start': (
                defaults.cue_maneuver_damping_start),
            'cue_maneuver_damping_end': defaults.cue_maneuver_damping_end,
            'cue_maneuver_clear_frames': defaults.cue_maneuver_clear_frames,
            'nominal_corridor_half_width': (
                defaults.nominal_corridor_half_width),
            'single_boundary_corridor_weight': (
                defaults.single_boundary_corridor_weight),
            'yaw_damping_weight': defaults.yaw_damping_weight,
            'clearance_score_weight': defaults.clearance_score_weight,
            'compound_recovery_enabled': (
                defaults.compound_recovery_enabled),
            'compound_switch_distance': defaults.compound_switch_distance,
            'compound_horizon': defaults.compound_horizon,
            'compound_first_samples': defaults.compound_first_samples,
            'compound_second_samples': defaults.compound_second_samples,
        }
        for name, value in parameter_defaults.items():
            self.declare_parameter(name, value)

        config_names = [
            'direction_mode', 'no_return_cap',
            'sensor_x', 'sensor_y', 'sensor_yaw',
            'maximum_invalid_fraction', 'minimum_hit_fraction',
            'inflation_radius', 'disparity_jump', 'collision_fov', 'wheelbase',
            'steering_min', 'steering_max', 'steering_samples',
            'footprint_rear', 'footprint_front',
            'footprint_half_width', 'path_step', 'steering_slew',
            'hard_stop_distance', 'speed_samples', 'joint_horizon_s',
            'speed_cap', 'nominal_speed_cap', 'reactive_speed_cap',
            'cautious_speed_cap', 'confidence_blend_low',
            'confidence_blend_high', 'acceleration_slew',
            'visibility_margin', 'soft_ttc', 'hard_ttc',
            'lateral_acceleration', 'control_delay_s',
            'braking_deceleration', 'fast_min_confidence',
            'fast_max_heading', 'fast_max_curvature',
            'fast_min_clearance', 'fast_enter_frames',
            'recovery_speed_threshold',
            'heading_slew_rate', 'creep_release_frames',
            'yaw_rate_preview_s', 'yaw_residual_soft',
            'yaw_residual_hard', 'absolute_speed_grid',
            'normalized_progress_weight', 'latched_fast_permit',
            'gap_heading_fov',
            'corridor_minimum_blend', 'corridor_support_threshold']
        config_names.extend([
            'single_boundary_confidence', 'cue_conflict_threshold',
            'creep_min_distance', 'creep_speed_cap',
            'cue_maneuver_damping_start', 'cue_maneuver_damping_end',
            'cue_maneuver_clear_frames', 'nominal_corridor_half_width'])
        config_names.append('single_boundary_corridor_weight')
        config_names.append('yaw_damping_weight')
        config_names.append('clearance_score_weight')
        config_names.extend([
            'compound_recovery_enabled', 'compound_switch_distance',
            'compound_horizon', 'compound_first_samples',
            'compound_second_samples'])
        config_values = {
            name: self.get_parameter(name).value for name in config_names}
        self.planner = MaplessReactivePlanner(PlannerConfig(**config_values))

        self.scan_timeout = float(self.get_parameter('scan_timeout_s').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout_s').value)
        self.applied_timeout = float(
            self.get_parameter('applied_timeout_s').value)
        self.planner_source_name = str(
            self.get_parameter('planner_source_name').value)
        self.drive_topic = str(self.get_parameter('drive_topic').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_s').value)
        self.fresh_required = int(
            self.get_parameter('startup_fresh_frames').value)
        self.cautious_duration = float(
            self.get_parameter('cautious_duration_s').value)
        self.fault_latch_duration = float(
            self.get_parameter('fault_latch_s').value)
        if self.fresh_required < 1:
            raise ValueError('startup_fresh_frames must be positive')
        if (not self.planner_source_name or not self.drive_topic or
                not math.isfinite(self.applied_timeout) or
                self.applied_timeout <= 0.0):
            raise ValueError('invalid applied-feedback parameters')

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.drive_topic, 1)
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
        reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(
            AckermannMuxEnvelope,
            str(self.get_parameter('applied_topic').value),
            self._applied_callback, reliable)
        self.arm_service = self.create_service(
            SetBool, '/mapless_reactive/arm', self._arm_callback)
        self.health_timer = self.create_timer(0.05, self._health_tick)
        self.status_timer = self.create_timer(0.5, self._publish_status)

        self.armed = bool(self.get_parameter('armed_on_start').value)
        self.scan_arrival = None
        self.odom_arrival = None
        self.imu_arrival = None
        self.applied_arrival = None
        self.measured_speed = 0.0
        self.yaw_rate = None
        self.planner_selected = False
        self.applied_gate = AppliedFeedbackGate(
            self.planner_source_name, self.drive_topic)
        self.applied_block_reason = 'startup_handshake'
        self.last_applied_source = ''
        self.last_applied_speed = 0.0
        self.last_applied_steering = 0.0
        self.fresh_scan_count = 0
        self.fresh_odom_count = 0
        self.armed_since = None
        self.last_plan_time = None
        self.last_nonzero_publish = None
        self.fault_since = None
        self.fault_latched = False
        self.first_fault_reason = ''
        self.last_fault_reason = ''
        self.latched_fault_reason = ''
        self.fault_latched_at = None
        self.state = 'DISARMED' if not self.armed else 'WAITING_FRESH_DATA'
        self.reason = 'startup_disarmed' if not self.armed else 'startup'
        self.last_result = None
        self.last_command_steering = 0.0
        self.last_published_speed = 0.0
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
        speed = float(message.twist.twist.linear.x)
        if not math.isfinite(speed):
            self.measured_speed = 0.0
            self.odom_arrival = None
            self.fresh_odom_count = 0
            if self.armed:
                self._note_fault('invalid_odom')
                self._publish_zero('invalid_odom')
            return
        self.measured_speed = speed
        self.odom_arrival = now
        self.fresh_odom_count = min(
            self.fresh_required, self.fresh_odom_count + 1)

    def _imu_callback(self, message):
        value = float(message.angular_velocity.z)
        if math.isfinite(value):
            self.yaw_rate = value
            self.imu_arrival = self._now()

    def _applied_callback(self, message):
        drive = message.command.drive
        steering = float(drive.steering_angle)
        speed = float(drive.speed)
        decision = self.applied_gate.observe(
            bytes(message.watchdog_instance_id.uuid),
            message.apply_sequence, message.apply_publish_steady_ns,
            message.watchdog_stop, message.source_name,
            message.source_topic, (
                drive.steering_angle, drive.steering_angle_velocity,
                drive.speed, drive.acceleration, drive.jerk))
        if not decision.accepted:
            if decision.reason in (
                    'replayed_applied_feedback',
                    'stale_applied_feedback'):
                return
            self.applied_arrival = None
            self.planner_selected = False
            self.applied_block_reason = decision.reason
            self.planner.reset(steering=self.last_command_steering)
            if self.armed:
                self._note_fault(decision.reason)
                self._publish_zero(decision.reason)
            return

        self.applied_arrival = self._now()
        self.last_applied_source = str(message.source_name)
        self.last_applied_speed = max(0.0, speed)
        self.last_applied_steering = steering
        self.planner_selected = not decision.blocked
        self.applied_block_reason = (
            decision.reason if decision.blocked else '')

        if decision.blocked:
            self.planner.reset(steering=steering)
            self.last_command_steering = self.planner.lattice.previous_steering
            if decision.reason == 'planner_overridden':
                self.fault_since = None
            elif decision.fault and self.armed:
                self._note_fault(decision.reason)
            if self.armed:
                self._publish_zero(decision.reason)
            return

        if decision.reacquired:
            self.planner.reset(steering=steering)
            self.last_command_steering = self.planner.lattice.previous_steering
            self.fault_since = None
            if self.armed:
                self.armed_since = self._now()
                self.state = 'CAUTIOUS'
                self.reason = decision.reason

    def _healthy_for_motion(self):
        if self._age(self.scan_arrival) > self.scan_timeout:
            return False, 'scan_stale'
        if self._age(self.odom_arrival) > self.odom_timeout:
            return False, 'odom_stale'
        if self._age(self.applied_arrival) > self.applied_timeout:
            return False, 'applied_feedback_stale'
        if not self.planner_selected:
            return False, self.applied_block_reason or 'applied_handshake'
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
            if reason != 'planner_overridden':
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
            self.first_fault_reason = str(reason)
        self.last_fault_reason = str(reason)
        if now - self.fault_since >= self.fault_latch_duration:
            self.fault_latched = True
            self.armed = False
            self.state = 'STOPPED_FAULT'
            self.latched_fault_reason = str(reason)
            self.fault_latched_at = now
            self.reason = self.latched_fault_reason

    def _publish_command(self, steering, speed):
        command = AckermannDriveStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.drive.steering_angle = _finite(steering)
        command.drive.speed = max(0.0, _finite(speed))
        self.last_command_steering = command.drive.steering_angle
        self.last_published_speed = command.drive.speed
        self.drive_pub.publish(command)
        if command.drive.speed > 0.0:
            self.last_nonzero_publish = self._now()

    def _publish_zero(self, reason):
        if self.fault_latched and reason == 'fault_latched':
            reason = self.latched_fault_reason or reason
        self.reason = reason
        if self.fault_latched:
            self.state = 'STOPPED_FAULT'
        elif self.armed:
            self.state = ('OVERRIDDEN' if
                          self.applied_block_reason == 'planner_overridden'
                          else 'STOPPED')
        steering = self.last_command_steering
        self.planner.stop(steering=steering)
        self._publish_command(steering, 0.0)

    def _health_tick(self):
        if not self.armed or self.fault_latched:
            self._publish_zero(
                'fault_latched' if self.fault_latched else 'disarmed')
            return
        healthy, reason = self._healthy_for_motion()
        if not healthy:
            if reason != 'planner_overridden':
                self._note_fault(reason)
            self._publish_zero(reason)

    def _arm_callback(self, request, response):
        if not request.data:
            self.armed = False
            self.fault_latched = False
            self.fault_since = None
            self.first_fault_reason = ''
            self.last_fault_reason = ''
            self.latched_fault_reason = ''
            self.fault_latched_at = None
            self.armed_since = None
            self.state = 'DISARMED'
            self.reason = 'manual_disarm'
            self.planner.reset(steering=self.last_command_steering)
            self._publish_zero(self.reason)
            response.success = True
            response.message = 'disarmed; zero command published'
            return response

        healthy, reason = self._healthy_for_motion()
        if not healthy:
            response.success = False
            response.message = 'cannot arm: %s' % reason
            return response
        self.planner.reset(steering=self.last_command_steering)
        self.armed = True
        self.fault_latched = False
        self.fault_since = None
        self.first_fault_reason = ''
        self.last_fault_reason = ''
        self.latched_fault_reason = ''
        self.fault_latched_at = None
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
        if self.fault_latched:
            status.level = DiagnosticStatus.ERROR
        elif (self.armed and self.planner_selected and
              self.last_published_speed > 0.0):
            status.level = DiagnosticStatus.OK
        else:
            status.level = DiagnosticStatus.WARN
        status.message = self.state
        result = self.last_result
        values = {
            'armed': str(self.armed).lower(),
            'fault_latched': str(self.fault_latched).lower(),
            'first_fault_reason': self.first_fault_reason,
            'last_fault_reason': self.last_fault_reason,
            'latched_fault_reason': self.latched_fault_reason,
            'fault_latch_age_s': '%.4f' % self._age(
                self.fault_latched_at),
            'state': self.state,
            'reason': self.reason,
            'scan_age_s': '%.4f' % self._age(self.scan_arrival),
            'odom_age_s': '%.4f' % self._age(self.odom_arrival),
            'imu_age_s': '%.4f' % self._age(self.imu_arrival),
            'applied_age_s': '%.4f' % self._age(self.applied_arrival),
            'measured_speed_mps': '%.4f' % self.measured_speed,
            'compute_ms': '%.3f' % self.last_compute_ms,
            'maximum_compute_ms': '%.3f' % self.maximum_compute_ms,
            'mode': '' if result is None else result.mode,
            'planner_selected': str(self.planner_selected).lower(),
            'applied_block_reason': self.applied_block_reason,
            'applied_source': self.last_applied_source,
            'applied_speed_mps': '%.4f' % self.last_applied_speed,
            'applied_steering_rad': '%.4f' % self.last_applied_steering,
            'command_speed_mps': '%.4f' % self.last_published_speed,
            'planned_speed_mps': '0.0' if result is None else
                                 '%.4f' % result.speed,
            'speed_limit_mps': '0.0' if result is None else
                               '%.4f' % result.speed_limit,
            'steering_rad': '0.0' if result is None else
                            '%.4f' % result.steering,
            'joint_score': '' if result is None else
                           '%.4f' % result.joint_score,
            'fast_cap_active': 'false' if result is None else
                               str(result.fast_cap_active).lower(),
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
