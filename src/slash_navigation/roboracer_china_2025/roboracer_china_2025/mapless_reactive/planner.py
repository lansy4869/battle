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

"""Composition of scan, direction and joint curvature-speed stages."""

from dataclasses import dataclass
import math

import numpy as np

from .battle_opening import BattleOpeningCue
from .corridor import DirectionHint, direction_hint, slew_heading
from .curvature_lattice import CurvatureLattice
from .disparity import extend_disparities
from .scan_model import ScanProcessor


@dataclass
class PlannerConfig:
    direction_mode: str = 'battle_opening'
    no_return_cap: float = 2.5
    sensor_x: float = 0.27
    sensor_y: float = 0.0
    sensor_yaw: float = 0.0
    maximum_invalid_fraction: float = 0.35
    minimum_hit_fraction: float = 0.02
    inflation_radius: float = 0.12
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
    hard_stop_distance: float = 0.55
    speed_samples: int = 7
    joint_horizon_s: float = 1.0
    speed_cap: float = 1.20
    nominal_speed_cap: float = 1.20
    reactive_speed_cap: float = 0.80
    cautious_speed_cap: float = 0.60
    confidence_blend_low: float = 0.45
    confidence_blend_high: float = 0.65
    acceleration_slew: float = 0.80
    visibility_margin: float = 0.22
    soft_ttc: float = 0.80
    hard_ttc: float = 0.55
    lateral_acceleration: float = 1.20
    control_delay_s: float = 0.20
    braking_deceleration: float = 1.50
    fast_min_confidence: float = 0.60
    fast_max_heading: float = 0.35
    fast_max_curvature: float = 0.35
    fast_min_clearance: float = 0.12
    fast_enter_frames: int = 3
    recovery_speed_threshold: float = 0.05
    heading_slew_rate: float = 6.0
    creep_release_frames: int = 5
    yaw_rate_preview_s: float = 0.0
    yaw_residual_soft: float = 0.60
    yaw_residual_hard: float = 1.00
    absolute_speed_grid: bool = False
    normalized_progress_weight: bool = False
    latched_fast_permit: bool = True
    gap_heading_fov: float = 2.0944
    corridor_minimum_blend: float = 0.0
    corridor_support_threshold: float = 0.12
    single_boundary_confidence: float = 0.25
    cue_conflict_threshold: float = 0.25
    creep_min_distance: float = 0.18
    creep_speed_cap: float = 0.10
    cue_maneuver_damping_start: float = 0.80
    cue_maneuver_damping_end: float = 2.00
    cue_maneuver_clear_frames: int = 5
    nominal_corridor_half_width: float = 0.90
    single_boundary_corridor_weight: float = 0.70
    yaw_damping_weight: float = 1.20
    clearance_score_weight: float = 0.80
    compound_recovery_enabled: bool = True
    compound_switch_distance: float = 0.20
    compound_horizon: float = 1.20
    compound_first_samples: int = 5
    compound_second_samples: int = 9


@dataclass
class PlanResult:
    steering: float
    speed: float
    speed_limit: float
    free_distance: float
    clearance: float
    joint_score: float
    heading_hint: float
    corridor_confidence: float
    mode: str
    reason: str
    corridor_heading: float = 0.0
    gap_heading: float = 0.0
    single_boundary: bool = False
    cue_arbitration: str = 'none'
    yaw_damping_active: bool = False
    fast_cap_active: bool = False


class MaplessReactivePlanner:
    def __init__(self, config=None):
        self.config = config or PlannerConfig()
        c = self.config
        if c.direction_mode not in ('battle_opening', 'fused_corridor_gap'):
            raise ValueError('unknown direction_mode: %s' % c.direction_mode)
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
            hard_stop_distance=c.hard_stop_distance,
            speed_samples=c.speed_samples,
            joint_horizon=c.joint_horizon_s,
            speed_cap=c.speed_cap,
            nominal_speed_cap=c.nominal_speed_cap,
            reactive_speed_cap=c.reactive_speed_cap,
            cautious_speed_cap=c.cautious_speed_cap,
            confidence_blend_low=c.confidence_blend_low,
            confidence_blend_high=c.confidence_blend_high,
            acceleration_slew=c.acceleration_slew,
            visibility_margin=c.visibility_margin,
            soft_ttc=c.soft_ttc, hard_ttc=c.hard_ttc,
            lateral_acceleration=c.lateral_acceleration,
            control_delay_s=c.control_delay_s,
            braking_deceleration=c.braking_deceleration,
            fast_min_confidence=c.fast_min_confidence,
            fast_max_heading=c.fast_max_heading,
            fast_max_curvature=c.fast_max_curvature,
            fast_min_clearance=c.fast_min_clearance,
            fast_enter_frames=c.fast_enter_frames,
            recovery_speed_threshold=c.recovery_speed_threshold,
            creep_release_frames=c.creep_release_frames,
            yaw_rate_preview_s=c.yaw_rate_preview_s,
            yaw_residual_soft=c.yaw_residual_soft,
            yaw_residual_hard=c.yaw_residual_hard,
            absolute_speed_grid=c.absolute_speed_grid,
            normalized_progress_weight=c.normalized_progress_weight,
            latched_fast_permit=c.latched_fast_permit,
            creep_min_distance=c.creep_min_distance,
            creep_speed_cap=c.creep_speed_cap,
            yaw_damping_weight=c.yaw_damping_weight,
            clearance_score_weight=c.clearance_score_weight,
            compound_recovery_enabled=c.compound_recovery_enabled,
            compound_switch_distance=c.compound_switch_distance,
            compound_horizon=c.compound_horizon,
            compound_first_samples=c.compound_first_samples,
            compound_second_samples=c.compound_second_samples)
        self.opening_cue = BattleOpeningCue(
            wheelbase=c.wheelbase, heading_lookahead=1.20)
        self.previous_heading = 0.0
        self.cue_maneuver_active = False
        self.cue_maneuver_ready = True
        self.cue_maneuver_distance = 0.0
        self.cue_clear_frames = 0

    def reset(self, steering=0.0):
        self.scan.reset()
        self.lattice.reset(steering=steering)
        self.opening_cue.reset()
        self.previous_heading = 0.0
        self.cue_maneuver_active = False
        self.cue_maneuver_ready = True
        self.cue_maneuver_distance = 0.0
        self.cue_clear_frames = 0

    def stop(self, steering=None):
        """Synchronize internal command state with an external zero command."""
        self.lattice.stop(steering=steering)

    def sync_command(self, steering, speed):
        """Synchronize with the command reported by the safety chain."""
        self.lattice.sync_command(steering, speed)

    def stop_result(self, reason):
        self.stop()
        return PlanResult(
            steering=self.lattice.previous_steering, speed=0.0,
            speed_limit=0.0, free_distance=0.0, clearance=0.0,
            joint_score=-math.inf, heading_hint=0.0,
            corridor_confidence=0.0, mode='stopped', reason=reason)

    @staticmethod
    def _transport_heading(previous_heading, yaw_rate, dt):
        """Express the previous local cue in the current vehicle frame."""
        if yaw_rate is None or not math.isfinite(float(yaw_rate)):
            return float(previous_heading)
        rotation = float(yaw_rate) * max(float(dt), 0.0)
        transported = math.atan2(
            math.sin(float(previous_heading) - rotation),
            math.cos(float(previous_heading) - rotation))
        return float(np.clip(transported, -1.35, 1.35))

    def _update_cue_maneuver(self, conflict, measured_speed, dt):
        """Gate yaw damping to one distance-bounded opposed-cue event."""
        if conflict:
            self.cue_clear_frames = 0
        else:
            self.cue_clear_frames += 1
            if self.cue_clear_frames >= int(
                    self.config.cue_maneuver_clear_frames):
                self.cue_maneuver_ready = True

        if (conflict and self.cue_maneuver_ready and
                not self.cue_maneuver_active):
            self.cue_maneuver_active = True
            self.cue_maneuver_ready = False
            self.cue_maneuver_distance = 0.0

        if self.cue_maneuver_active:
            self.cue_maneuver_distance += (
                abs(float(measured_speed)) * max(float(dt), 0.0))
            if self.cue_maneuver_distance > float(
                    self.config.cue_maneuver_damping_end):
                self.cue_maneuver_active = False

        return bool(
            self.cue_maneuver_active and
            self.cue_maneuver_distance >= float(
                self.config.cue_maneuver_damping_start))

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
        if (not math.isfinite(float(measured_speed)) or
                not math.isfinite(float(dt)) or float(dt) < 0.0):
            return self.stop_result('invalid_vehicle_state')
        if yaw_rate is not None and not math.isfinite(float(yaw_rate)):
            yaw_rate = None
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
        transported_heading = self._transport_heading(
            self.previous_heading, yaw_rate, dt)
        fused_hint = direction_hint(
            scan.points, scan.hit_mask, scan.angles, expanded,
            previous_heading=transported_heading,
            maximum_change=self.config.heading_slew_rate * float(dt),
            gap_fov_rad=self.config.gap_heading_fov,
            minimum_corridor_weight=self.config.corridor_minimum_blend,
            corridor_support_threshold=(
                self.config.corridor_support_threshold),
            single_boundary_confidence=(
                self.config.single_boundary_confidence),
            cue_conflict_threshold=self.config.cue_conflict_threshold,
            nominal_corridor_half_width=(
                self.config.nominal_corridor_half_width),
            single_boundary_corridor_weight=(
                self.config.single_boundary_corridor_weight))
        hint = fused_hint
        if self.config.direction_mode == 'battle_opening':
            try:
                opening = self.opening_cue.step(ranges, scan.angles)
            except (ValueError, TypeError, FloatingPointError) as error:
                return self.stop_result('invalid_direction_scan:%s' % error)
            clipped_steering = float(np.clip(
                opening.steering, self.config.steering_min,
                self.config.steering_max))
            target_heading = self.opening_cue.steering_to_heading(
                clipped_steering)
            opening_heading = slew_heading(
                target_heading, transported_heading,
                self.config.heading_slew_rate * float(dt))
            hint = DirectionHint(
                heading=opening_heading,
                corridor_confidence=fused_hint.corridor_confidence,
                mode=fused_hint.mode,
                corridor_heading=fused_hint.corridor_heading,
                gap_heading=fused_hint.gap_heading,
                single_boundary=fused_hint.single_boundary,
                arbitration='battle_opening')
        self.previous_heading = hint.heading
        yaw_damping_active = self._update_cue_maneuver(
            hint.arbitration == 'single_boundary_tangent',
            measured_speed, dt)
        lattice = self.lattice.select(
            obstacle_points, hint.heading, hint.corridor_confidence,
            measured_speed, dt, cautious=cautious, yaw_rate=yaw_rate,
            yaw_damping_active=yaw_damping_active)
        if lattice.recovering:
            return PlanResult(
                steering=lattice.steering, speed=0.0,
                speed_limit=0.0, free_distance=lattice.free_distance,
                clearance=lattice.clearance, joint_score=lattice.score,
                heading_hint=hint.heading,
                corridor_confidence=hint.corridor_confidence,
                mode='stopped', reason='steering_recovery',
                corridor_heading=hint.corridor_heading,
                gap_heading=hint.gap_heading,
                single_boundary=hint.single_boundary,
                cue_arbitration=hint.arbitration,
                yaw_damping_active=yaw_damping_active)
        if not lattice.feasible:
            self.stop(steering=lattice.steering)
            return PlanResult(
                steering=lattice.steering, speed=0.0,
                speed_limit=0.0, free_distance=lattice.free_distance,
                clearance=lattice.clearance, joint_score=lattice.score,
                heading_hint=hint.heading,
                corridor_confidence=hint.corridor_confidence,
                mode='stopped', reason='no_feasible_trajectory',
                corridor_heading=hint.corridor_heading,
                gap_heading=hint.gap_heading,
                single_boundary=hint.single_boundary,
                cue_arbitration=hint.arbitration,
                yaw_damping_active=yaw_damping_active)
        command_speed = lattice.speed
        if lattice.compound_recovery:
            reason = 'compound_recovery'
        else:
            reason = 'ok' if command_speed > 0.0 else 'visibility_stop'
        return PlanResult(
            steering=lattice.steering, speed=command_speed,
            speed_limit=lattice.speed_limit,
            free_distance=lattice.free_distance,
            clearance=lattice.clearance, joint_score=lattice.score,
            heading_hint=hint.heading,
            corridor_confidence=hint.corridor_confidence,
            mode=hint.mode if command_speed > 0.0 else 'stopped',
            reason=reason, corridor_heading=hint.corridor_heading,
            gap_heading=hint.gap_heading,
            single_boundary=hint.single_boundary,
            cue_arbitration=hint.arbitration,
            yaw_damping_active=yaw_damping_active,
            fast_cap_active=lattice.fast_cap_active)
