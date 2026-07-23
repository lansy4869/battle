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

"""Joint Ackermann curvature-speed sampling and footprint checking."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class LatticeResult:
    steering: float
    speed: float
    curvature: float
    free_distance: float
    clearance: float
    speed_limit: float
    feasible: bool
    score: float
    recovering: bool = False
    compound_recovery: bool = False
    fast_cap_active: bool = False


class CurvatureLattice:
    def __init__(self, wheelbase=0.25, steering_min=-0.35,
                 steering_max=0.40, steering_samples=29,
                 footprint_rear=-0.18, footprint_front=0.38,
                 footprint_half_width=0.18, path_step=0.04,
                 steering_slew=1.8, hard_stop_distance=0.45,
                 speed_samples=7, joint_horizon=1.0, speed_cap=1.20,
                 nominal_speed_cap=1.20,
                 reactive_speed_cap=0.80, cautious_speed_cap=0.60,
                 confidence_blend_low=0.45,
                 confidence_blend_high=0.65,
                 acceleration_slew=0.80, visibility_margin=0.10,
                 soft_ttc=0.80, hard_ttc=0.55,
                 lateral_acceleration=1.20,
                 control_delay_s=0.20,
                 braking_deceleration=1.50,
                 fast_min_confidence=0.60,
                 fast_max_heading=0.35,
                 fast_max_curvature=0.35,
                 fast_min_clearance=0.12,
                 fast_enter_frames=3,
                 recovery_speed_threshold=0.05,
                 creep_release_frames=5,
                 yaw_rate_preview_s=0.0,
                 yaw_residual_soft=0.60,
                 yaw_residual_hard=1.00,
                 absolute_speed_grid=False,
                 normalized_progress_weight=False,
                 latched_fast_permit=True,
                 creep_min_distance=0.18,
                 creep_speed_cap=0.10,
                 yaw_damping_weight=1.20,
                 clearance_score_weight=0.80,
                 compound_recovery_enabled=True,
                 compound_switch_distance=0.20,
                 compound_horizon=1.20,
                 compound_first_samples=5,
                 compound_second_samples=9):
        self.wheelbase = float(wheelbase)
        self.steering_min = float(steering_min)
        self.steering_max = float(steering_max)
        self.steering_samples = int(steering_samples)
        self.footprint_rear = float(footprint_rear)
        self.footprint_front = float(footprint_front)
        self.footprint_half_width = float(footprint_half_width)
        self.path_step = float(path_step)
        self.steering_slew = float(steering_slew)
        self.hard_stop_distance = float(hard_stop_distance)
        self.speed_samples = int(speed_samples)
        self.joint_horizon = float(joint_horizon)
        self.speed_cap = float(speed_cap)
        self.nominal_speed_cap = float(nominal_speed_cap)
        self.reactive_speed_cap = float(reactive_speed_cap)
        self.cautious_speed_cap = float(cautious_speed_cap)
        self.confidence_blend_low = float(confidence_blend_low)
        self.confidence_blend_high = float(confidence_blend_high)
        self.acceleration_slew = float(acceleration_slew)
        self.visibility_margin = float(visibility_margin)
        self.soft_ttc = float(soft_ttc)
        self.hard_ttc = float(hard_ttc)
        self.lateral_acceleration = float(lateral_acceleration)
        self.control_delay_s = float(control_delay_s)
        self.braking_deceleration = float(braking_deceleration)
        self.fast_min_confidence = float(fast_min_confidence)
        self.fast_max_heading = float(fast_max_heading)
        self.fast_max_curvature = float(fast_max_curvature)
        self.fast_min_clearance = float(fast_min_clearance)
        self.fast_enter_frames = int(fast_enter_frames)
        self.recovery_speed_threshold = float(recovery_speed_threshold)
        self.creep_release_frames = int(creep_release_frames)
        self.yaw_rate_preview_s = float(yaw_rate_preview_s)
        self.yaw_residual_soft = float(yaw_residual_soft)
        self.yaw_residual_hard = float(yaw_residual_hard)
        self.absolute_speed_grid = bool(absolute_speed_grid)
        self.normalized_progress_weight = bool(
            normalized_progress_weight)
        self.latched_fast_permit = bool(latched_fast_permit)
        self.creep_min_distance = float(creep_min_distance)
        self.creep_speed_cap = float(creep_speed_cap)
        self.yaw_damping_weight = float(yaw_damping_weight)
        self.clearance_score_weight = float(clearance_score_weight)
        self.compound_recovery_enabled = bool(compound_recovery_enabled)
        self.compound_switch_distance = float(compound_switch_distance)
        self.compound_horizon = float(compound_horizon)
        self.compound_first_samples = int(compound_first_samples)
        self.compound_second_samples = int(compound_second_samples)
        if self.steering_samples < 2:
            raise ValueError('steering_samples must be at least two')
        if self.speed_samples < 1:
            raise ValueError('speed_samples must be positive')
        if self.joint_horizon <= 0.0:
            raise ValueError('joint_horizon must be positive')
        if self.speed_cap <= 0.0:
            raise ValueError('speed_cap must be positive')
        if not 0.0 < self.nominal_speed_cap <= self.speed_cap:
            raise ValueError(
                'nominal_speed_cap must be in (0, speed_cap]')
        if self.soft_ttc <= 0.0:
            raise ValueError('soft_ttc must be positive')
        if not 0.0 <= self.confidence_blend_low <= 1.0:
            raise ValueError('confidence_blend_low must be in [0, 1]')
        if not self.confidence_blend_low < (
                self.confidence_blend_high) <= 1.0:
            raise ValueError(
                'confidence_blend_high must exceed confidence_blend_low')
        if self.control_delay_s < 0.0:
            raise ValueError('control_delay_s must be non-negative')
        if self.braking_deceleration <= 0.0:
            raise ValueError('braking_deceleration must be positive')
        if not 0.0 <= self.fast_min_confidence <= 1.0:
            raise ValueError('fast_min_confidence must be in [0, 1]')
        if self.fast_max_heading < 0.0:
            raise ValueError('fast_max_heading must be non-negative')
        if self.fast_max_curvature < 0.0:
            raise ValueError('fast_max_curvature must be non-negative')
        if self.fast_min_clearance < 0.0:
            raise ValueError('fast_min_clearance must be non-negative')
        if self.fast_enter_frames < 1:
            raise ValueError('fast_enter_frames must be positive')
        if self.recovery_speed_threshold < 0.0:
            raise ValueError('recovery_speed_threshold must be non-negative')
        if self.creep_release_frames < 1:
            raise ValueError('creep_release_frames must be positive')
        if self.yaw_rate_preview_s < 0.0:
            raise ValueError('yaw_rate_preview_s must be non-negative')
        if self.yaw_residual_soft < 0.0:
            raise ValueError('yaw_residual_soft must be non-negative')
        if self.yaw_residual_hard <= self.yaw_residual_soft:
            raise ValueError(
                'yaw_residual_hard must exceed yaw_residual_soft')
        if self.creep_min_distance < 0.0:
            raise ValueError('creep_min_distance must be non-negative')
        if self.creep_speed_cap <= 0.0:
            raise ValueError('creep_speed_cap must be positive')
        if self.yaw_damping_weight < 0.0:
            raise ValueError('yaw_damping_weight must be non-negative')
        if self.clearance_score_weight < 0.0:
            raise ValueError('clearance_score_weight must be non-negative')
        if self.compound_switch_distance <= 0.0:
            raise ValueError('compound_switch_distance must be positive')
        if self.compound_horizon <= self.compound_switch_distance:
            raise ValueError(
                'compound_horizon must exceed compound_switch_distance')
        if self.compound_first_samples < 2:
            raise ValueError('compound_first_samples must be at least two')
        if self.compound_second_samples < 2:
            raise ValueError('compound_second_samples must be at least two')
        self.previous_steering = 0.0
        self.previous_speed = 0.0
        self.no_robust_cycles = 0
        self.creep_active = False
        self.fast_eligible_cycles = 0
        self.fast_active = False
        footprint_length = self.footprint_front - self.footprint_rear
        quarter = footprint_length / 4.0
        self.collision_circle_offsets = np.asarray([
            self.footprint_rear + quarter,
            self.footprint_front - quarter], dtype=np.float32)
        self.collision_circle_radius = math.hypot(
            quarter, self.footprint_half_width)

    def reset(self, steering=0.0):
        self.sync_command(steering, 0.0)
        self.no_robust_cycles = 0
        self.creep_active = False
        self.fast_eligible_cycles = 0
        self.fast_active = False

    def sync_command(self, steering, speed):
        """Synchronize the search window with a command applied downstream."""
        steering = float(steering)
        speed = float(speed)
        if not math.isfinite(steering) or not math.isfinite(speed):
            raise ValueError('applied command must be finite')
        self.previous_steering = float(np.clip(
            steering, self.steering_min, self.steering_max))
        self.previous_speed = float(np.clip(speed, 0.0, self.speed_cap))

    def stop(self, steering=None):
        """Reset commanded speed while retaining the last steering angle."""
        self.fast_eligible_cycles = 0
        self.fast_active = False
        if steering is None:
            steering = self.previous_steering
        if math.isfinite(float(steering)):
            self.sync_command(steering, 0.0)
        else:
            self.previous_speed = 0.0

    def _trajectory(self, steering, horizon):
        count = max(2, int(math.ceil(horizon / self.path_step)) + 1)
        distance = np.linspace(0.0, horizon, count)
        curvature = math.tan(float(steering)) / self.wheelbase
        if abs(curvature) < 1.0e-8:
            x = distance.copy()
            y = np.zeros_like(distance)
            yaw = np.zeros_like(distance)
        else:
            yaw = curvature * distance
            x = np.sin(yaw) / curvature
            y = (1.0 - np.cos(yaw)) / curvature
        return distance, x, y, yaw, curvature

    def _evaluate(self, steering, horizon, obstacle_points):
        distance, x, y, yaw, curvature = self._trajectory(
            steering, horizon)
        if obstacle_points.size == 0:
            return horizon, 10.0, distance, x, y, yaw, curvature
        cosine = np.cos(yaw)
        sine = np.sin(yaw)
        collision_by_pose = np.zeros(distance.shape, dtype=bool)
        minimum_squared_by_pose = np.full(distance.shape, np.inf)
        for offset in self.collision_circle_offsets:
            circle_x = x + offset * cosine
            circle_y = y + offset * sine
            dx = obstacle_points[:, 0, None] - circle_x[None, :]
            dy = obstacle_points[:, 1, None] - circle_y[None, :]
            squared = dx * dx + dy * dy
            collision_by_pose |= np.any(
                squared < self.collision_circle_radius ** 2, axis=0)
            minimum_squared_by_pose = np.minimum(
                minimum_squared_by_pose, np.min(squared, axis=0))
        collision_indices = np.flatnonzero(collision_by_pose)
        if collision_indices.size:
            first = int(collision_indices[0])
            last_safe = max(0, first - 1)
            free_distance = float(max(0.0, distance[last_safe]))
        else:
            last_safe = distance.size - 1
            free_distance = float(horizon)
        minimum_squared = float(np.min(
            minimum_squared_by_pose[:last_safe + 1]))
        clearance = max(
            0.0, math.sqrt(minimum_squared) -
            self.collision_circle_radius)
        return (free_distance, clearance, distance, x, y, yaw, curvature)

    def _evaluate_many(self, steering, horizon, obstacle_points):
        """Evaluate the entire steering bank in one NumPy operation."""
        count = max(2, int(math.ceil(horizon / self.path_step)) + 1)
        distance = np.linspace(
            0.0, horizon, count, dtype=np.float32)
        steering = np.asarray(steering, dtype=np.float32)
        curvature = np.tan(steering) / self.wheelbase
        yaw = curvature[:, None] * distance[None, :]
        x = np.empty_like(yaw)
        y = np.empty_like(yaw)
        straight = np.abs(curvature) < 1.0e-7
        x[straight, :] = distance[None, :]
        y[straight, :] = 0.0
        turning = ~straight
        x[turning, :] = (
            np.sin(yaw[turning, :]) / curvature[turning, None])
        y[turning, :] = (
            (1.0 - np.cos(yaw[turning, :])) /
            curvature[turning, None])
        if obstacle_points.size == 0:
            free = np.full(steering.shape, horizon, dtype=np.float32)
            clear = np.full(steering.shape, 10.0, dtype=np.float32)
            return free, clear, distance, x, y, yaw, curvature

        obstacles = np.asarray(obstacle_points, dtype=np.float32)
        cosine = np.cos(yaw)
        sine = np.sin(yaw)
        collision = np.zeros(yaw.shape, dtype=bool)
        squared_by_pose = np.full(yaw.shape, np.inf, dtype=np.float32)
        radius_squared = self.collision_circle_radius ** 2
        for offset in self.collision_circle_offsets:
            circle_x = x + offset * cosine
            circle_y = y + offset * sine
            dx = obstacles[None, :, 0, None] - circle_x[:, None, :]
            dy = obstacles[None, :, 1, None] - circle_y[:, None, :]
            squared = dx * dx + dy * dy
            collision |= np.any(squared < radius_squared, axis=1)
            squared_by_pose = np.minimum(
                squared_by_pose, np.min(squared, axis=1))
        has_collision = np.any(collision, axis=1)
        first = np.argmax(collision, axis=1)
        free_indices = np.where(
            has_collision, np.maximum(first - 1, 0), distance.size - 1)
        free = np.where(
            has_collision, distance[free_indices], horizon).astype(np.float32)
        prefix = (
            np.arange(distance.size)[None, :] <= free_indices[:, None])
        centre_squared = np.min(
            np.where(prefix, squared_by_pose, np.inf), axis=1)
        clear = np.maximum(
            0.0, np.sqrt(centre_squared) -
            self.collision_circle_radius)
        return free, clear, distance, x, y, yaw, curvature

    @staticmethod
    def _arc_bank(curvature, distance):
        """Vectorised constant-curvature arcs for a curvature bank."""
        curvature = np.asarray(curvature, dtype=np.float32)
        distance = np.asarray(distance, dtype=np.float32)
        yaw = curvature[:, None] * distance[None, :]
        safe_curvature = np.where(
            np.abs(curvature) < 1.0e-7, 1.0, curvature)
        x = np.sin(yaw) / safe_curvature[:, None]
        y = (1.0 - np.cos(yaw)) / safe_curvature[:, None]
        straight = np.abs(curvature) < 1.0e-7
        x[straight, :] = distance[None, :]
        y[straight, :] = 0.0
        return x, y, yaw

    def _evaluate_two_stage(self, first, second, switch_distance, horizon,
                            obstacle_points):
        """
        Evaluate piecewise-constant curvature paths in one operation.

        ``first`` is the steering command executable in the current control
        period. ``second`` is a future steering target after travelling
        ``switch_distance``. The second target is not issued open-loop: every
        scan replans the pair. At the stopped-state recovery speed, the switch
        time is longer than the configured actuator slew needs to cover the
        complete steering interval.
        """
        first = np.asarray(first, dtype=np.float32)
        second = np.asarray(second, dtype=np.float32)
        if first.shape != second.shape:
            raise ValueError('two-stage steering banks must have equal shape')
        count = max(2, int(math.ceil(horizon / self.path_step)) + 1)
        distance = np.linspace(
            0.0, horizon, count, dtype=np.float32)
        before = np.minimum(distance, float(switch_distance))
        after = np.maximum(distance - float(switch_distance), 0.0)
        first_curvature = np.tan(first) / self.wheelbase
        second_curvature = np.tan(second) / self.wheelbase

        first_x, first_y, first_yaw = self._arc_bank(
            first_curvature, before)
        switch_x, switch_y, switch_yaw = self._arc_bank(
            first_curvature,
            np.asarray([switch_distance], dtype=np.float32))
        local_x, local_y, local_yaw = self._arc_bank(
            second_curvature, after)
        cosine = np.cos(switch_yaw[:, 0])[:, None]
        sine = np.sin(switch_yaw[:, 0])[:, None]
        second_x = (
            switch_x[:, 0, None] + cosine * local_x - sine * local_y)
        second_y = (
            switch_y[:, 0, None] + sine * local_x + cosine * local_y)
        second_yaw_path = switch_yaw[:, 0, None] + local_yaw
        after_switch = distance[None, :] > float(switch_distance) + 1.0e-8
        x = np.where(after_switch, second_x, first_x)
        y = np.where(after_switch, second_y, first_y)
        yaw = np.where(after_switch, second_yaw_path, first_yaw)

        if obstacle_points.size == 0:
            free = np.full(first.shape, horizon, dtype=np.float32)
            clearance = np.full(first.shape, 10.0, dtype=np.float32)
            return (free, clearance, distance, x, y, yaw,
                    first_curvature, second_curvature)

        obstacles = np.asarray(obstacle_points, dtype=np.float32)
        cosine = np.cos(yaw)
        sine = np.sin(yaw)
        collision = np.zeros(yaw.shape, dtype=bool)
        squared_by_pose = np.full(yaw.shape, np.inf, dtype=np.float32)
        radius_squared = self.collision_circle_radius ** 2
        for offset in self.collision_circle_offsets:
            circle_x = x + offset * cosine
            circle_y = y + offset * sine
            dx = obstacles[None, :, 0, None] - circle_x[:, None, :]
            dy = obstacles[None, :, 1, None] - circle_y[:, None, :]
            squared = dx * dx + dy * dy
            collision |= np.any(squared < radius_squared, axis=1)
            squared_by_pose = np.minimum(
                squared_by_pose, np.min(squared, axis=1))
        has_collision = np.any(collision, axis=1)
        first_collision = np.argmax(collision, axis=1)
        free_indices = np.where(
            has_collision, np.maximum(first_collision - 1, 0),
            distance.size - 1)
        free = np.where(
            has_collision, distance[free_indices], horizon).astype(np.float32)
        prefix = (
            np.arange(distance.size)[None, :] <= free_indices[:, None])
        centre_squared = np.min(
            np.where(prefix, squared_by_pose, np.inf), axis=1)
        clearance = np.maximum(
            0.0, np.sqrt(centre_squared) -
            self.collision_circle_radius)
        return (free, clearance, distance, x, y, yaw,
                first_curvature, second_curvature)

    def _compound_recovery(self, obstacle_points, heading_hint, dt):
        """Find a short S-shaped escape when every single arc is blocked."""
        if not self.compound_recovery_enabled:
            return None
        previous = self.previous_steering
        maximum_change = self.steering_slew * max(float(dt), 0.0)
        reachable_min = max(
            self.steering_min, previous - maximum_change)
        reachable_max = min(
            self.steering_max, previous + maximum_change)
        hint_curvature = 2.0 * math.sin(float(heading_hint)) / 1.20
        hint_steering = math.atan(self.wheelbase * hint_curvature)
        first_bank = np.unique(np.clip(np.concatenate((
            np.linspace(
                reachable_min, reachable_max,
                self.compound_first_samples),
            [previous, hint_steering])), reachable_min, reachable_max))
        second_bank = np.unique(np.clip(np.concatenate((
            np.linspace(
                self.steering_min, self.steering_max,
                self.compound_second_samples),
            [0.0, hint_steering])),
            self.steering_min, self.steering_max))
        first = np.repeat(first_bank, second_bank.size)
        second = np.tile(second_bank, first_bank.size)
        evaluated = self._evaluate_two_stage(
            first, second, self.compound_switch_distance,
            self.compound_horizon, obstacle_points)
        (free, clearance, distance, x, y, yaw,
         first_curvature, second_curvature) = evaluated
        feasible = free >= self.hard_stop_distance
        if not np.any(feasible):
            return None

        guidance_indices = np.searchsorted(
            distance, np.minimum(free, self.compound_horizon),
            side='right') - 1
        guidance_indices = np.clip(
            guidance_indices, 0, distance.size - 1)
        rows = np.arange(first.size)
        terminal_yaw = yaw[rows, guidance_indices]
        terminal_x = x[rows, guidance_indices]
        terminal_y = y[rows, guidance_indices]
        alignment = 0.5 * (
            1.0 + np.cos(terminal_yaw - heading_hint))
        projection = (
            terminal_x * math.cos(heading_hint) +
            terminal_y * math.sin(heading_hint))
        steering_span = max(
            self.steering_max - self.steering_min, 1.0e-6)
        first_change = np.abs(first - previous) / steering_span
        future_change = np.abs(second - first) / steering_span
        score = (
            2.0 * np.clip(
                free / self.compound_horizon, 0.0, 1.0) +
            1.2 * alignment +
            0.8 * np.clip(
                projection / self.compound_horizon, 0.0, 1.0) +
            0.4 * np.clip(clearance / 0.80, 0.0, 1.0) -
            0.10 * first_change - 0.05 * future_change)
        score[~feasible] = -np.inf
        selected = int(np.argmax(score))
        return {
            'steering': float(first[selected]),
            'future_steering': float(second[selected]),
            'curvature': float(first_curvature[selected]),
            'future_curvature': float(second_curvature[selected]),
            'free_distance': float(free[selected]),
            'clearance': float(clearance[selected]),
            'score': float(score[selected]),
        }

    def _compound_recovery_result(self, obstacle_points, heading_hint, dt):
        """Convert a safe compound witness into the low-speed first command."""
        compound = self._compound_recovery(
            obstacle_points, heading_hint, dt)
        if compound is None:
            return None
        command_speed = min(
            self.creep_speed_cap,
            self.acceleration_slew * max(float(dt), 0.0))
        if (command_speed <= 1.0e-6 or
                command_speed * self.joint_horizon +
                self.visibility_margin >
                compound['free_distance'] + 1.0e-6):
            return None
        self.creep_active = False
        self.previous_steering = compound['steering']
        self.previous_speed = command_speed
        return LatticeResult(
            steering=compound['steering'], speed=command_speed,
            curvature=compound['curvature'],
            free_distance=compound['free_distance'],
            clearance=compound['clearance'], speed_limit=command_speed,
            feasible=True, score=compound['score'],
            compound_recovery=True)

    def _full_steering_candidates(self, heading_hint):
        """Return the global steering bank before actuator-slew clipping."""
        base = np.linspace(self.steering_min, self.steering_max,
                           self.steering_samples)
        hint_curvature = 2.0 * math.sin(heading_hint) / 1.20
        hint_steering = math.atan(self.wheelbase * hint_curvature)
        return np.unique(np.clip(np.concatenate((
            base, [self.previous_steering, hint_steering, 0.0])),
            self.steering_min, self.steering_max))

    def _steering_candidates(self, heading_hint, dt):
        maximum_change = self.steering_slew * max(float(dt), 0.0)
        reachable_min = max(
            self.steering_min, self.previous_steering - maximum_change)
        reachable_max = min(
            self.steering_max, self.previous_steering + maximum_change)
        full = self._full_steering_candidates(heading_hint)
        return np.unique(np.clip(np.concatenate((
            full, [reachable_min, reachable_max])),
            reachable_min, reachable_max))

    def _recovery_steering(self, obstacle_points, heading_hint, speed,
                           dt, horizon):
        """
        Advance a stopped steering command toward a globally safe arc.

        The normal bank is clipped to one actuator-slew interval.  If every
        arc in that interval is blocked, retaining the old steering forever
        makes the same interval repeat forever.  Steering is still an
        executable zero-speed action, so search the global bank for an escape
        target and move one physically reachable step toward it.
        """
        full = self._full_steering_candidates(heading_hint)
        evaluated = self._evaluate_many(full, horizon, obstacle_points)
        free, clearance, _, _, _, _, curvature = evaluated
        globally_feasible = free >= self.hard_stop_distance
        if not np.any(globally_feasible):
            return False, None
        if max(abs(float(speed)), abs(self.previous_speed)) > (
                self.recovery_speed_threshold):
            return True, None
        maximum_change = self.steering_slew * max(float(dt), 0.0)
        if maximum_change <= 0.0:
            return True, None

        best_free = float(np.max(free[globally_feasible]))
        robust = globally_feasible & (
            free >= best_free - 0.5 * self.path_step)
        steering_change = np.abs(full - self.previous_steering) / max(
            self.steering_max - self.steering_min, 1.0e-6)
        target_scores = (
            np.clip(clearance / 0.80, 0.0, 1.0) -
            0.05 * steering_change - 0.02 * np.abs(curvature))
        target_scores[~robust] = -np.inf
        target_index = int(np.argmax(target_scores))
        target = float(full[target_index])
        change = float(np.clip(
            target - self.previous_steering,
            -maximum_change, maximum_change))
        steering = float(np.clip(
            self.previous_steering + change,
            self.steering_min, self.steering_max))
        recovery = self._evaluate_many(
            np.asarray([steering]), horizon, obstacle_points)
        return True, (
            steering, float(recovery[0][0]), float(recovery[1][0]),
            float(recovery[6][0]))

    def _speed_limits(self, free, curvature, measured_speed,
                      corridor_confidence, cautious, dt, yaw_rate,
                      fast_rows=None):
        usable = np.maximum(0.0, free - self.visibility_margin)
        # Treat both fresh odometry and the last internally issued command as
        # possible current speed.  This prevents a lagging velocity estimate
        # from making the braking certificate optimistic during acceleration.
        current = max(
            abs(float(measured_speed)), max(float(self.previous_speed), 0.0))
        if current > 0.20:
            hard_ttc_safe = usable / max(current, 0.05) >= self.hard_ttc
        else:
            hard_ttc_safe = np.ones(free.shape, dtype=bool)
        braking = self.braking_deceleration
        delay = self.control_delay_s
        current_stopping_distance = (
            current * delay + current * current / (2.0 * braking))
        hard_braking_safe = (
            current_stopping_distance <= usable + 1.0e-6)
        current_lateral_safe = (
            current * current * np.abs(curvature) <=
            self.lateral_acceleration + 1.0e-6)
        hard_safe = (
            hard_ttc_safe & hard_braking_safe & current_lateral_safe)

        # A selected pair is scored at ``speed * joint_horizon`` below.  The
        # visibility limit must cover at least that same prediction interval;
        # otherwise the score can reward an endpoint beyond the known-safe
        # prefix even though the nominal soft TTC is shorter.
        visibility_time = max(self.soft_ttc, self.joint_horizon)
        visibility_limit = usable / visibility_time
        # Solve v*delay + v^2/(2*a_brake) <= usable for the positive root.
        # Unlike the imported Mapless-RH scheduler this is a hard cap on every
        # scored pair; it is never rate-limited above the safe target.
        braking_limit = (
            -braking * delay +
            np.sqrt(
                (braking * delay) ** 2 +
                2.0 * braking * usable))
        lateral_limit = np.sqrt(
            self.lateral_acceleration /
            np.maximum(np.abs(curvature), 0.05))
        if cautious:
            confidence_limit = self.cautious_speed_cap
        else:
            blend = float(np.clip(
                (float(corridor_confidence) -
                 self.confidence_blend_low) /
                (self.confidence_blend_high -
                 self.confidence_blend_low),
                0.0, 1.0))
            blend = blend * blend * (3.0 - 2.0 * blend)
            confidence_limit = (
                self.reactive_speed_cap +
                blend * (
                    self.nominal_speed_cap -
                    self.reactive_speed_cap))
        confidence_limits = np.full(
            free.shape, confidence_limit, dtype=np.float32)
        if fast_rows is not None and self.fast_active and not cautious:
            # Entry still requires the strict straight/full-horizon
            # certificate in ``_fast_rows``.  Once staged, blend the higher
            # performance ceiling by row alignment.  This avoids replacing
            # the old confidence threshold with another abrupt steering-row
            # threshold while shallow rows that ignore the cue still receive
            # no fast authority.
            fast_weights = np.clip(
                np.asarray(fast_rows, dtype=np.float32), 0.0, 1.0)
            confidence_limits += fast_weights * (
                self.speed_cap - confidence_limits)

        if yaw_rate is not None and math.isfinite(float(yaw_rate)):
            expected = float(measured_speed) * curvature
            residual = np.abs(float(yaw_rate) - expected)
            blend = np.clip(
                (residual - self.yaw_residual_soft) /
                (self.yaw_residual_hard - self.yaw_residual_soft),
                0.0, 1.0)
            blend = blend * blend * (3.0 - 2.0 * blend)
            residual_limits = (
                self.speed_cap -
                blend * (self.speed_cap - self.cautious_speed_cap))
            confidence_limits = np.minimum(
                confidence_limits, residual_limits.astype(np.float32))

            # Measured yaw supplies a second, model-independent lateral
            # envelope: a_y = v*|yaw_rate|.  Apply its continuous speed root
            # immediately instead of switching every row to 0.6 m/s at one
            # noisy threshold crossing.
            measured_lateral_limit = (
                self.lateral_acceleration /
                max(abs(float(yaw_rate)), 0.05))
            lateral_limit = np.minimum(
                lateral_limit, measured_lateral_limit)

        pre_reachable_limits = np.minimum.reduce((
            np.full(free.shape, self.speed_cap, dtype=np.float32),
            visibility_limit.astype(np.float32),
            braking_limit.astype(np.float32),
            lateral_limit.astype(np.float32), confidence_limits))
        reachable_limit = (
            self.previous_speed + self.acceleration_slew *
            max(float(dt), 0.0))
        limits = np.minimum(
            pre_reachable_limits,
            np.full(free.shape, reachable_limit, dtype=np.float32))
        limits = np.maximum(0.0, limits)
        limits[~hard_safe] = 0.0
        self._pre_reachable_limits = pre_reachable_limits
        return limits, hard_safe

    def _fast_rows(self, free, clearance, curvature, horizon,
                   heading_hint, corridor_confidence, cautious):
        """Return rows allowed to use the opportunistic straight-line cap."""
        observation_eligible = (
            not cautious and
            float(corridor_confidence) >= self.fast_min_confidence and
            abs(float(heading_hint)) <= self.fast_max_heading)
        entry_rows = (
            observation_eligible &
            (free >= horizon - 0.5 * self.path_step) &
            (clearance >= self.fast_min_clearance) &
            (np.abs(curvature) <= self.fast_max_curvature))
        if cautious:
            self.fast_eligible_cycles = 0
            self.fast_active = False
        elif not self.latched_fast_permit:
            if np.any(entry_rows):
                self.fast_eligible_cycles += 1
                self.fast_active = (
                    self.fast_eligible_cycles >= self.fast_enter_frames)
            else:
                self.fast_eligible_cycles = 0
                self.fast_active = False
        elif not self.fast_active:
            if np.any(entry_rows):
                self.fast_eligible_cycles += 1
                if self.fast_eligible_cycles >= self.fast_enter_frames:
                    self.fast_active = True
            else:
                self.fast_eligible_cycles = 0

        # ``fast_active`` is only a staged performance authorization.  It is
        # deliberately latched while normal motion continues: every row still
        # receives fresh visibility, braking, TTC and lateral-acceleration
        # limits below.  A noisy confidence/heading sample must not turn a
        # safe 2.0 m/s bound into the unrelated 1.2/0.8 m/s soft tier.
        if not self.fast_active or not self.latched_fast_permit:
            return entry_rows.astype(np.float32)
        guidance_distance = np.minimum(free, 1.20)
        row_heading = curvature * guidance_distance
        alignment_error = np.abs(np.arctan2(
            np.sin(row_heading - float(heading_hint)),
            np.cos(row_heading - float(heading_hint))))
        alignment_width = max(2.0 * self.fast_max_heading, 1.0e-6)
        normalized = np.clip(
            1.0 - alignment_error / alignment_width, 0.0, 1.0)
        # Smoothstep has zero slope at both endpoints, so neighbouring rows
        # cannot create a new hard performance-cap switch.
        return normalized * normalized * (3.0 - 2.0 * normalized)

    def _stopped_row(self, candidates, free, clearance, curvature,
                     geometric_feasible, measured_speed, horizon):
        current = abs(float(measured_speed))
        current_lateral_safe = (
            current * current * np.abs(curvature) <=
            self.lateral_acceleration + 1.0e-6)
        preferred = geometric_feasible & current_lateral_safe
        if not np.any(preferred):
            preferred = geometric_feasible
        steering_change = (
            np.abs(candidates - self.previous_steering) /
            max(self.steering_max - self.steering_min, 1.0e-6))
        stop_scores = (
            np.minimum(1.0, free / horizon) +
            0.25 * np.clip(clearance / 0.80, 0.0, 1.0) -
            0.10 * steering_change -
            0.10 * np.abs(curvature))
        stop_scores[~preferred] = -np.inf
        return int(np.argmax(stop_scores))

    def _joint_scores(self, candidates, speed_limits, free, clearance,
                      distance, x, y, yaw, curvature, heading_hint,
                      corridor_confidence, motion_rows, horizon, yaw_rate,
                      yaw_damping_active):
        if self.absolute_speed_grid:
            absolute_levels = np.linspace(
                self.speed_cap / self.speed_samples,
                self.speed_cap, self.speed_samples, dtype=np.float32)
            base_limits = getattr(
                self, '_pre_reachable_limits', speed_limits)
            speeds = np.minimum(
                absolute_levels[None, :], base_limits[:, None])
            # Apply acceleration reachability after constructing the absolute
            # speed bank.  Scaling bins by either a reachability-clipped limit
            # or the speed-dependent visibility horizon creates fixed points
            # of the form v=q*f(v).
            speeds = np.minimum(speeds, speed_limits[:, None])
        else:
            fractions = np.linspace(
                1.0 / self.speed_samples, 1.0, self.speed_samples,
                dtype=np.float32)
            speeds = speed_limits[:, None] * fractions[None, :]
        travelled = np.minimum(
            free[:, None], speeds * self.joint_horizon)

        # Direction guidance is a geometric observation, so every speed level
        # on one steering row must evaluate it at the same spatial lookahead.
        # Coupling this point to v*T creates a resonance: at maximum steering,
        # k*v*T can equal a saturated heading hint and reward a stable circle.
        guidance_distance = np.minimum(free, 1.20)
        guidance_indices = np.searchsorted(
            distance, guidance_distance, side='right') - 1
        guidance_indices = np.clip(
            guidance_indices, 0, distance.size - 1)
        rows = np.arange(candidates.size)
        guidance_yaw = yaw[rows, guidance_indices]
        guidance_x = x[rows, guidance_indices]
        guidance_y = y[rows, guidance_indices]

        # Score the actual constant-curvature endpoint analytically.  Arc
        # length is not net progress: a vehicle can travel indefinitely while
        # circling in place.  Analytic endpoints also avoid path_step
        # quantisation tying the low-speed candidates during acceleration.
        executed_yaw = curvature[:, None] * travelled
        executed_x = travelled.copy()
        executed_y = np.zeros_like(travelled)
        turning = np.abs(curvature) >= 1.0e-7
        executed_x[turning, :] = (
            np.sin(executed_yaw[turning, :]) /
            curvature[turning, None])
        executed_y[turning, :] = (
            (1.0 - np.cos(executed_yaw[turning, :])) /
            curvature[turning, None])

        confidence = float(np.clip(corridor_confidence, 0.0, 1.0))
        projection_x = (1.0 - confidence) + (
            confidence * math.cos(heading_hint))
        projection_y = confidence * math.sin(heading_hint)
        projection_norm = max(
            math.hypot(projection_x, projection_y), 1.0e-6)
        projection_x /= projection_norm
        projection_y /= projection_norm

        potential_progress = np.minimum(1.0, free / horizon)[:, None]
        executed_progress = np.clip(
            (projection_x * executed_x + projection_y * executed_y) /
            max(self.speed_cap * self.joint_horizon, 1.0e-6),
            0.0, 1.0)
        alignment = 0.5 * (
            1.0 + np.cos(guidance_yaw - heading_hint))[:, None]
        # A finite path already has a known collision at its terminal end.
        # Keep its corrected prefix clearance for diagnostics, but do not
        # reward that path as if the truncated prefix were a fully clear
        # trajectory.  Terminal reserve handles its remaining distance.
        full_horizon = free >= horizon - 0.5 * self.path_step
        clearance_score = (
            np.clip(clearance / 0.80, 0.0, 1.0) *
            full_horizon.astype(np.float32))[:, None]
        terminal_reserve = np.clip(
            (free[:, None] - travelled) / 0.80, 0.0, 1.0)
        target_y = math.tan(heading_hint) * np.maximum(
            guidance_x, 0.20)
        centring = 1.0 - np.minimum(
            1.0, np.abs(guidance_y - target_y) / 0.80)[:, None]
        steering_change = (
            np.abs(candidates - self.previous_steering) /
            max(self.steering_max - self.steering_min, 1.0e-6))[:, None]
        curvature_scale = max(
            abs(math.tan(self.steering_min) / self.wheelbase),
            abs(math.tan(self.steering_max) / self.wheelbase), 1.0e-6)
        curvature_cost = (np.abs(curvature) / curvature_scale)[:, None]
        yaw_sweep_cost = np.clip(
            np.abs(executed_yaw) / 1.20, 0.0, 1.0)
        lateral_usage = np.clip(
            speeds * speeds * np.abs(curvature)[:, None] /
            max(self.lateral_acceleration, 1.0e-6), 0.0, 1.0)
        # A soft dynamic-margin cost is useful only when the observation asks
        # for a material turn.  Its quadratic speed dependence lets a slower,
        # sharper pair beat a fast shallow pair without weakening the hard
        # lateral-acceleration limit above.
        turn_demand = float(np.clip(
            (abs(heading_hint) - 0.20) / 0.60, 0.0, 1.0))

        # Current scan geometry remains expressed in the present vehicle
        # frame.  Yaw feedback therefore must not move its centre line.  Add a
        # separate pair-specific damping objective instead: when the cue and
        # measured yaw have the same sign, part of the requested turn is
        # already under way.  The selected (curvature, speed) pair should
        # explain only the remaining turn and may lead the reversal slightly
        # to suppress an S-bend overshoot.
        dynamic_alignment = np.zeros_like(speeds)
        dynamic_weight = 0.0
        if (yaw_damping_active and self.yaw_rate_preview_s > 0.0 and
                yaw_rate is not None and
                math.isfinite(float(yaw_rate)) and
                heading_hint * float(yaw_rate) > 0.0 and
                abs(float(yaw_rate)) >= 0.30):
            residual_heading = (
                heading_hint -
                float(yaw_rate) * self.yaw_rate_preview_s)
            if heading_hint * residual_heading < 0.0:
                residual_heading = math.copysign(
                    min(abs(residual_heading), 0.20), residual_heading)
            residual_heading = float(np.clip(
                residual_heading, -1.35, 1.35))
            dynamic_alignment = 0.5 * (
                1.0 + np.cos(executed_yaw - residual_heading))
            dynamic_weight = self.yaw_damping_weight

        # Joint v4 raised the absolute cap from the original 1.2 m/s tier to
        # 2.0 m/s.  Keep the progress gradient calibrated to the nominal
        # speed rather than diluting it by the larger safety envelope.  With
        # a fixed coefficient of 2.0, straight-line progress and terminal
        # reserve have exactly opposite unit slopes at a 2.0 m/s cap, making
        # every safe speed tie and leaving history-dependent grid attractors.
        progress_weight = 2.0
        if self.normalized_progress_weight:
            progress_weight *= (
                self.speed_cap /
                max(self.nominal_speed_cap, 1.0e-6))
        scores = (
            0.7 * potential_progress +
            progress_weight * executed_progress +
            1.2 * alignment +
            self.clearance_score_weight * clearance_score +
            0.8 * terminal_reserve +
            0.6 * centring * corridor_confidence -
            0.35 * steering_change - 0.15 * curvature_cost -
            0.20 * yaw_sweep_cost -
            0.60 * turn_demand * lateral_usage +
            dynamic_weight * dynamic_alignment)
        scores[~motion_rows, :] = -np.inf
        pair_safe = (
            speeds * self.joint_horizon + self.visibility_margin <=
            free[:, None] + 1.0e-6)
        scores[~pair_safe] = -np.inf
        return scores, speeds

    def _select_constant(self, obstacle_points, heading_hint,
                         corridor_confidence, speed, dt, cautious=False,
                         yaw_rate=None, yaw_damping_active=True):
        reachable_speed = (
            self.previous_speed + self.acceleration_slew *
            max(float(dt), 0.0))
        horizon_speed = max(abs(float(speed)), reachable_speed)
        horizon = float(np.clip(0.8 + 0.9 * horizon_speed, 1.2, 3.2))
        candidates = self._steering_candidates(heading_hint, dt)

        evaluated = self._evaluate_many(
            candidates, horizon, obstacle_points)
        free, clearance, distance, x, y, yaw, curvature = evaluated
        robust_geometric = free >= self.hard_stop_distance
        # Normal motion retains the configured robust distance reserve. Only
        # after the vehicle is stationary, no global robust arc exists and the
        # hold expires may it use the separately capped close-quarter prefix.
        minimum_motion_distance = max(
            self.visibility_margin + self.path_step,
            self.creep_min_distance)
        minimum_geometric = free >= minimum_motion_distance
        geometric_feasible = robust_geometric.copy()
        if not np.any(robust_geometric):
            self.fast_eligible_cycles = 0
            self.fast_active = False
            self.no_robust_cycles += 1
            has_global_escape, recovery = self._recovery_steering(
                obstacle_points, heading_hint, speed, dt, horizon)
            if recovery is not None:
                self.creep_active = False
                steering, recovery_free, recovery_clearance, curvature = (
                    recovery)
                self.previous_steering = steering
                self.previous_speed = 0.0
                return LatticeResult(
                    steering=steering, speed=0.0, curvature=curvature,
                    free_distance=recovery_free,
                    clearance=recovery_clearance, speed_limit=0.0,
                    feasible=False, score=-math.inf, recovering=True)
            if has_global_escape:
                self.creep_active = False
                self.previous_speed = 0.0
                return LatticeResult(
                    steering=self.previous_steering, speed=0.0,
                    curvature=math.tan(
                        self.previous_steering) / self.wheelbase,
                    free_distance=0.0, clearance=0.0, speed_limit=0.0,
                    feasible=False, score=-math.inf)
            if (not self.creep_active and
                    max(abs(float(speed)), abs(self.previous_speed)) >
                    self.recovery_speed_threshold):
                # A one-bin low-speed candidate is a stopped-state escape,
                # not permission to consume the last reserve while braking.
                self.previous_speed = 0.0
                return LatticeResult(
                    steering=self.previous_steering, speed=0.0,
                    curvature=math.tan(
                        self.previous_steering) / self.wheelbase,
                    free_distance=0.0, clearance=0.0, speed_limit=0.0,
                    feasible=False, score=-math.inf)
            if (not self.creep_active and
                    self.no_robust_cycles < self.creep_release_frames):
                self.previous_speed = 0.0
                return LatticeResult(
                    steering=self.previous_steering, speed=0.0,
                    curvature=math.tan(
                        self.previous_steering) / self.wheelbase,
                    free_distance=0.0, clearance=0.0, speed_limit=0.0,
                    feasible=False, score=-math.inf)
            self.creep_active = True
            geometric_feasible = minimum_geometric
        else:
            self.no_robust_cycles = 0
            self.creep_active = False
        if not np.any(geometric_feasible):
            self.creep_active = False
            self.previous_speed = 0.0
            return LatticeResult(
                steering=self.previous_steering, speed=0.0,
                curvature=math.tan(
                    self.previous_steering) / self.wheelbase,
                free_distance=0.0, clearance=0.0, speed_limit=0.0,
                feasible=False, score=-math.inf)

        fast_rows = self._fast_rows(
            free, clearance, curvature, horizon, heading_hint,
            corridor_confidence, cautious)
        speed_limits, hard_safe = self._speed_limits(
            free, curvature, speed, corridor_confidence, cautious, dt,
            yaw_rate, fast_rows=fast_rows)
        if self.creep_active:
            speed_limits = np.minimum(
                speed_limits, self.creep_speed_cap)
        motion_rows = np.logical_and.reduce((
            geometric_feasible, hard_safe, speed_limits > 1.0e-6))
        if not np.any(motion_rows):
            self.previous_speed = 0.0
            stopped_index = self._stopped_row(
                candidates, free, clearance, curvature,
                geometric_feasible, speed, horizon)
            stopped_steering = float(candidates[stopped_index])
            self.previous_steering = stopped_steering
            return LatticeResult(
                steering=stopped_steering, speed=0.0,
                curvature=float(curvature[stopped_index]),
                free_distance=float(free[stopped_index]),
                clearance=float(clearance[stopped_index]),
                speed_limit=0.0, feasible=True, score=-math.inf)

        scores, speeds = self._joint_scores(
            candidates, speed_limits, free, clearance, distance, x, y, yaw,
            curvature, heading_hint, corridor_confidence, motion_rows,
            horizon, yaw_rate, yaw_damping_active)
        flat_index = int(np.argmax(scores))
        row, column = np.unravel_index(flat_index, scores.shape)
        steering = float(candidates[row])
        command_speed = float(speeds[row, column])
        score = float(scores[row, column])
        self.previous_steering = steering
        self.previous_speed = command_speed
        return LatticeResult(
            steering=steering, speed=command_speed,
            curvature=float(curvature[row]),
            free_distance=float(free[row]),
            clearance=float(clearance[row]),
            speed_limit=float(speed_limits[row]),
            feasible=True, score=score,
            fast_cap_active=bool(
                self.fast_active and not cautious and fast_rows[row]))

    def select(self, obstacle_points, heading_hint, corridor_confidence,
               speed, dt, cautious=False, yaw_rate=None,
               yaw_damping_active=True):
        """
        Select a normal joint pair, then try compound stopped recovery.

        Keeping the two-stage bank outside the normal selector is deliberate:
        close-quarter creep and global zero-speed steering recovery retain
        precedence whenever either already returns an executable result.  The
        compound bank is evaluated only for a genuine, non-recovering
        constant-curvature failure at a nearly stopped measured state.
        """
        result = self._select_constant(
            obstacle_points, heading_hint, corridor_confidence, speed, dt,
            cautious=cautious, yaw_rate=yaw_rate,
            yaw_damping_active=yaw_damping_active)
        if (result.feasible or result.recovering or
                abs(float(speed)) > self.recovery_speed_threshold):
            return result
        compound = self._compound_recovery_result(
            obstacle_points, heading_hint, dt)
        return compound if compound is not None else result
