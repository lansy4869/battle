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

"""Independent post-mux, steady-clock command watchdog."""

from copy import deepcopy
import math
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.qos import ReliabilityPolicy

from ackermann_msgs.msg import AckermannDriveStamped
from ackermann_mux_msgs.msg import AckermannMuxEnvelope
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


ZERO_UUID = bytes(16)


def _uuid_bytes(message):
    return bytes(message.uuid)


def _set_uuid(message, value):
    message.uuid = list(value)


def _command_finite(command):
    drive = command.drive
    return all(math.isfinite(float(value)) for value in (
        drive.steering_angle, drive.steering_angle_velocity,
        drive.speed, drive.acceleration, drive.jerk))


class CommandWatchdog(Node):
    """Validate atomic envelopes and enforce an unextendable steady deadline."""

    def __init__(self):
        super().__init__('command_watchdog_node')
        self.declare_parameter('input_topic', '/safety/mux_envelope')
        self.declare_parameter('output_topic', '/ackermann_cmd')
        self.declare_parameter(
            'applied_topic', '/safety/applied_envelope')
        self.declare_parameter('stop_timeout_s', 0.30)
        self.declare_parameter('stop_schedule_margin_s', 0.010)
        self.declare_parameter('release_fresh_message_count', 3)
        self.declare_parameter('stop_hold_rate_hz', 20.0)
        self.declare_parameter('maximum_source_timeout_s', 0.35)

        self.stop_timeout = float(
            self.get_parameter('stop_timeout_s').value)
        self.schedule_margin = float(
            self.get_parameter('stop_schedule_margin_s').value)
        self.release_count = int(
            self.get_parameter('release_fresh_message_count').value)
        self.maximum_source_timeout = float(
            self.get_parameter('maximum_source_timeout_s').value)
        if (self.stop_timeout <= self.schedule_margin or
                self.release_count < 1):
            raise ValueError('invalid watchdog deadline parameters')

        reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.command_pub = self.create_publisher(
            AckermannDriveStamped,
            str(self.get_parameter('output_topic').value), reliable)
        self.applied_pub = self.create_publisher(
            AckermannMuxEnvelope,
            str(self.get_parameter('applied_topic').value), reliable)
        self.status_pub = self.create_publisher(
            DiagnosticArray, '/safety/watchdog_status', 10)
        self.envelope_sub = self.create_subscription(
            AckermannMuxEnvelope,
            str(self.get_parameter('input_topic').value),
            self._on_envelope, reliable)

        self.instance_id = uuid.uuid4().bytes
        self.apply_sequence = 0
        self._lock = threading.RLock()
        self._one_shot = None
        self._generation = 0
        self._active_mux_id = None
        self._pending_mux_id = None
        self._pending_sequence = None
        self._handshake = 0
        self._last_selection_sequence = None
        self._last_valid_envelope = None
        self._last_command = AckermannDriveStamped()
        self._stopped = True
        self._fault = 'startup_handshake'
        self._first_stop_lateness_ns = 0
        hold_rate = float(self.get_parameter('stop_hold_rate_hz').value)
        self.hold_timer = self.create_timer(
            1.0 / hold_rate, self._hold_stop)
        self.status_timer = self.create_timer(0.5, self._publish_status)
        self.start_timer = self.create_timer(0.01, self._startup_stop_once)
        self._startup_published = False

        self.get_logger().info(
            'Command watchdog started fail-locked; UUID=%s' %
            uuid.UUID(bytes=self.instance_id))

    @staticmethod
    def _steady_ns():
        return time.monotonic_ns()

    def _startup_stop_once(self):
        if not self._startup_published:
            with self._lock:
                self._publish_stop_locked('startup_handshake')
            self._startup_published = True

    def _sentinels_clean(self, envelope):
        stamp = envelope.apply_publish_ros_stamp
        return (
            _uuid_bytes(envelope.watchdog_instance_id) == ZERO_UUID and
            int(envelope.apply_sequence) == 0 and
            int(stamp.sec) == 0 and int(stamp.nanosec) == 0 and
            int(envelope.apply_publish_steady_ns) == 0 and
            not envelope.watchdog_stop)

    def _valid_envelope(self, envelope, now_ns):
        if not self._sentinels_clean(envelope):
            return False, 'polluted_mux_fields'
        if not _command_finite(envelope.command):
            return False, 'nonfinite_command'
        mux_id = _uuid_bytes(envelope.mux_instance_id)
        if mux_id == ZERO_UUID:
            return False, 'zero_mux_uuid'
        receive = int(envelope.source_receive_steady_ns)
        selection = int(envelope.selection_steady_ns)
        deadline = int(envelope.source_deadline_steady_ns)
        max_span = int(self.maximum_source_timeout * 1.0e9)
        if not (0 < receive <= selection < deadline):
            return False, 'invalid_time_order'
        if deadline - receive > max_span:
            return False, 'source_deadline_too_long'
        if now_ns >= deadline:
            return False, 'expired_envelope'
        if int(envelope.selection_sequence) <= 0:
            return False, 'invalid_selection_sequence'
        return True, ''

    def _on_envelope(self, envelope):
        now_ns = self._steady_ns()
        with self._lock:
            valid, reason = self._valid_envelope(envelope, now_ns)
            if not valid:
                self._fault = reason
                return
            mux_id = _uuid_bytes(envelope.mux_instance_id)
            sequence = int(envelope.selection_sequence)
            if self._active_mux_id != mux_id or self._stopped:
                if self._pending_mux_id != mux_id:
                    self._publish_stop_locked('mux_restart_handshake')
                    self._pending_mux_id = mux_id
                    self._pending_sequence = None
                    self._handshake = 0
                if (self._pending_sequence is not None and
                        sequence <= self._pending_sequence):
                    self._fault = 'nonmonotonic_handshake_sequence'
                    self._handshake = 0
                    return
                self._pending_sequence = sequence
                self._handshake += 1
                if self._handshake < self.release_count:
                    self._fault = 'fresh_handshake_%d_of_%d' % (
                        self._handshake, self.release_count)
                    return
                self._active_mux_id = mux_id
                self._last_selection_sequence = None
                self._pending_mux_id = None

            if (self._last_selection_sequence is not None and
                    sequence <= self._last_selection_sequence):
                self._fault = 'nonmonotonic_selection_sequence'
                self._publish_stop_locked(self._fault)
                return
            self._last_selection_sequence = sequence
            self._last_valid_envelope = deepcopy(envelope)
            self._last_command = deepcopy(envelope.command)
            self._stopped = False
            self._fault = ''
            self._publish_applied_locked(envelope.command, envelope, False)
            local_deadline = now_ns + int(
                (self.stop_timeout - self.schedule_margin) * 1.0e9)
            deadline_ns = min(
                int(envelope.source_deadline_steady_ns), local_deadline)
            self._arm_one_shot_locked(deadline_ns)

    def _arm_one_shot_locked(self, deadline_ns):
        self._generation += 1
        generation = self._generation
        if self._one_shot is not None:
            self._one_shot.cancel()
        delay = max(0.0, (deadline_ns - self._steady_ns()) / 1.0e9)
        timer = threading.Timer(
            delay, self._deadline_expired, args=(generation, deadline_ns))
        timer.daemon = True
        self._one_shot = timer
        timer.start()

    def _deadline_expired(self, generation, deadline_ns):
        with self._lock:
            if generation != self._generation:
                return
            now_ns = self._steady_ns()
            if now_ns < deadline_ns:
                self._arm_one_shot_locked(deadline_ns)
                return
            self._first_stop_lateness_ns = max(0, now_ns - deadline_ns)
            self._publish_stop_locked('source_deadline_expired')

    def _publish_applied_locked(self, command, source, watchdog_stop):
        self.apply_sequence += 1
        applied = deepcopy(source) if source is not None else AckermannMuxEnvelope()
        applied.command = deepcopy(command)
        _set_uuid(applied.watchdog_instance_id, self.instance_id)
        applied.apply_sequence = self.apply_sequence
        applied.apply_publish_ros_stamp = self.get_clock().now().to_msg()
        applied.apply_publish_steady_ns = self._steady_ns()
        applied.watchdog_stop = bool(watchdog_stop)
        self.command_pub.publish(command)
        self.applied_pub.publish(applied)

    def _publish_stop_locked(self, reason, reset_handshake=True):
        self._generation += 1
        if self._one_shot is not None:
            self._one_shot.cancel()
            self._one_shot = None
        command = deepcopy(self._last_command)
        if not _command_finite(command):
            command = AckermannDriveStamped()
        command.drive.speed = 0.0
        source = AckermannMuxEnvelope()
        if self._last_valid_envelope is not None:
            last = self._last_valid_envelope
            source.mux_instance_id = deepcopy(last.mux_instance_id)
            source.selection_sequence = last.selection_sequence
            source.source_receive_steady_ns = last.source_receive_steady_ns
            source.source_deadline_steady_ns = last.source_deadline_steady_ns
            source.selection_steady_ns = last.selection_steady_ns
        source.command = deepcopy(command)
        source.source_name = 'command_watchdog_stop'
        source.source_topic = ''
        source.priority = 0
        source.source_sequence = 0
        self._stopped = True
        if reset_handshake:
            self._handshake = 0
            self._pending_mux_id = self._active_mux_id
            self._pending_sequence = self._last_selection_sequence
        self._fault = reason
        self._publish_applied_locked(command, source, True)

    def _hold_stop(self):
        with self._lock:
            if self._stopped and self._startup_published:
                self._publish_stop_locked(
                    self._fault or 'stopped', reset_handshake=False)

    def _publish_status(self):
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name = 'safety/command_watchdog'
        status.hardware_id = 'command_watchdog'
        status.level = (DiagnosticStatus.ERROR if self._stopped else
                        DiagnosticStatus.OK)
        status.message = self._fault or 'forwarding'
        values = {
            'stopped': str(self._stopped).lower(),
            'fault': self._fault,
            'handshake': str(self._handshake),
            'apply_sequence': str(self.apply_sequence),
            'first_stop_lateness_ns': str(self._first_stop_lateness_ns),
            'watchdog_instance_id': str(uuid.UUID(bytes=self.instance_id)),
        }
        status.values = [KeyValue(key=key, value=value)
                         for key, value in values.items()]
        array.status = [status]
        self.status_pub.publish(array)

    def destroy_node(self):
        with self._lock:
            self._generation += 1
            if self._one_shot is not None:
                self._one_shot.cancel()
            try:
                self._publish_stop_locked(
                    'shutdown', reset_handshake=False)
            except Exception as error:  # ROS context may already be stopping.
                self.get_logger().warning(
                    'Could not publish final shutdown stop: %s' % error)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CommandWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
