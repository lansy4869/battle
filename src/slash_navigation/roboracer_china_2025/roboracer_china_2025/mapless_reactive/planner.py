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

"""Composition of scan, direction, curvature and speed stages."""

from dataclasses import dataclass
import math

import numpy as np

from .corridor import direction_hint
from .curvature_lattice import CurvatureLattice
from .disparity import extend_disparities
from .scan_model import ScanProcessor
from .speed_policy import SpeedPolicy


@dataclass
class PlannerConfig:
    no_return_cap: float = 2.5
    sensor_x: float = 0.27
    sensor_y: float = 0.0
    sensor_yaw: float = 0.0
    maximum_invalid_fraction: float = 0.35
    minimum_hit_fraction: float = 0.02
    inflation_radius: float = 0.24
    disparity_jump: float = 0.25
    collision_fov: float = 2.3562
    wheelbase: float = 0.25
    steering_min: float = -0.35
    steering_max: float = 0.40
    steering_samples: int = 29
    footprint_rear: float = -0.18
    footprint_front: float = 0.38
    footprint_half_width: float = 0.18
    path_step: float = 0.04
    steering_slew: float = 1.8
    hard_stop_distance: float = 0.45
    speed_cap: float = 1.20
    reactive_speed_cap: float = 0.80
    cautious_speed_cap: float = 0.60
    acceleration_slew: float = 0.80
    visibility_margin: float = 0.25
    soft_ttc: float = 1.0
    hard_ttc: float = 0.55
    lateral_acceleration: float = 1.20


@dataclass
class PlanResult:
    steering: float
    speed: float
    free_distance: float
    clearance: float
    heading_hint: float
    corridor_confidence: float
    mode: str
    reason: str


class MaplessReactivePlanner:
    def __init__(self, config=None):
        self.config = config or PlannerConfig()
        c = self.config
        self.scan = ScanProcessor(
            no_return_cap=c.no_return_cap, sensor_x=c.sensor_x,
            sensor_y=c.sensor_y, sensor_yaw=c.sensor_yaw)
        self.lattice = CurvatureLattice(
            wheelbase=c.wheelbase, steering_min=c.steering_min,
            steering_max=c.steering_max,
            steering_samples=c.steering_samples,
            footprint_rear=c.footprint_rear,
            footprint_front=c.footprint_front,
            footprint_half_width=c.footprint_half_width,
            path_step=c.path_step, steering_slew=c.steering_slew,
            hard_stop_distance=c.hard_stop_distance)
        self.speed = SpeedPolicy(
            speed_cap=c.speed_cap, reactive_cap=c.reactive_speed_cap,
            cautious_cap=c.cautious_speed_cap,
            acceleration_slew=c.acceleration_slew,
            visibility_margin=c.visibility_margin,
            soft_ttc=c.soft_ttc, hard_ttc=c.hard_ttc,
            lateral_acceleration=c.lateral_acceleration,
            hard_stop_distance=c.hard_stop_distance)
        self.previous_heading = 0.0

    def reset(self):
        self.scan.reset()
        self.lattice.reset()
        self.speed.reset()
        self.previous_heading = 0.0

    def stop_result(self, reason):
        self.speed.reset()
        return PlanResult(
            steering=self.lattice.previous_steering, speed=0.0,
            free_distance=0.0, clearance=0.0, heading_hint=0.0,
            corridor_confidence=0.0, mode='stopped', reason=reason)

    @staticmethod
    def _compress_obstacles(angles, ranges, group_size=8):
        """Min-pool adjacent beams while preserving the closest endpoint."""
        angles = np.asarray(angles)
        ranges = np.asarray(ranges)
        count = ranges.size
        groups = int(math.ceil(count / float(group_size)))
        padded_count = groups * group_size
        padded_ranges = np.full(padded_count, np.inf, dtype=np.float64)
        padded_ranges[:count] = ranges
        matrix = padded_ranges.reshape(groups, group_size)
        offsets = np.argmin(matrix, axis=1)
        indices = np.arange(groups) * group_size + offsets
        indices = np.minimum(indices, count - 1)
        return angles[indices], ranges[indices]

    def plan(self, ranges, angle_min, angle_increment, range_min,
             range_max, measured_speed, dt, cautious=False,
             yaw_rate=None):
        try:
            scan = self.scan.process(
                ranges, angle_min, angle_increment, range_min, range_max)
        except (ValueError, TypeError, FloatingPointError) as error:
            return self.stop_result('invalid_scan:%s' % error)
        if scan.invalid_fraction > self.config.maximum_invalid_fraction:
            return self.stop_result('invalid_scan_fraction')
        if scan.hit_fraction < self.config.minimum_hit_fraction:
            return self.stop_result('insufficient_returns')

        expanded = extend_disparities(
            scan.ranges, angle_increment,
            inflation_radius=self.config.inflation_radius,
            jump_threshold=self.config.disparity_jump)
        compact_angles, compact_ranges = self._compress_obstacles(
            scan.angles, expanded)
        wrapped_angles = np.arctan2(
            np.sin(compact_angles), np.cos(compact_angles))
        collision_mask = np.abs(wrapped_angles) <= self.config.collision_fov
        compact_angles = compact_angles[collision_mask]
        compact_ranges = compact_ranges[collision_mask]
        beam_angles = compact_angles + self.config.sensor_yaw
        obstacle_points = np.column_stack((
            self.config.sensor_x + compact_ranges * np.cos(beam_angles),
            self.config.sensor_y + compact_ranges * np.sin(beam_angles)))
        hint = direction_hint(
            scan.points, scan.hit_mask, scan.angles, expanded,
            previous_heading=self.previous_heading)
        self.previous_heading = hint.heading
        lattice = self.lattice.select(
            obstacle_points, hint.heading, hint.corridor_confidence,
            measured_speed, dt)
        if not lattice.feasible:
            return self.stop_result('no_feasible_trajectory')
        command_speed = self.speed.select(
            lattice.free_distance, lattice.curvature, measured_speed,
            hint.corridor_confidence, cautious, dt, yaw_rate=yaw_rate)
        reason = 'ok' if command_speed > 0.0 else 'visibility_stop'
        return PlanResult(
            steering=lattice.steering, speed=command_speed,
            free_distance=lattice.free_distance,
            clearance=lattice.clearance, heading_hint=hint.heading,
            corridor_confidence=hint.corridor_confidence,
            mode=hint.mode if command_speed > 0.0 else 'stopped',
            reason=reason)
