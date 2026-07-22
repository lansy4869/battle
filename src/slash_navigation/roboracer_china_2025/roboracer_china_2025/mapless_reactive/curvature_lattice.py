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

"""Ackermann constant-curvature trajectory sampling and footprint checking."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class LatticeResult:
    steering: float
    curvature: float
    free_distance: float
    clearance: float
    feasible: bool
    score: float


class CurvatureLattice:
    def __init__(self, wheelbase=0.25, steering_min=-0.35,
                 steering_max=0.40, steering_samples=41,
                 footprint_rear=-0.18, footprint_front=0.38,
                 footprint_half_width=0.18, path_step=0.04,
                 steering_slew=1.8, hard_stop_distance=0.45):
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
        self.previous_steering = 0.0
        footprint_length = self.footprint_front - self.footprint_rear
        quarter = footprint_length / 4.0
        self.collision_circle_offsets = np.asarray([
            self.footprint_rear + quarter,
            self.footprint_front - quarter], dtype=np.float32)
        self.collision_circle_radius = math.hypot(
            quarter, self.footprint_half_width)

    def reset(self):
        self.previous_steering = 0.0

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
        minimum_squared = math.inf
        for offset in self.collision_circle_offsets:
            circle_x = x + offset * cosine
            circle_y = y + offset * sine
            dx = obstacle_points[:, 0, None] - circle_x[None, :]
            dy = obstacle_points[:, 1, None] - circle_y[None, :]
            squared = dx * dx + dy * dy
            collision_by_pose |= np.any(
                squared < self.collision_circle_radius ** 2, axis=0)
            minimum_squared = min(minimum_squared, float(np.min(squared)))
        collision_indices = np.flatnonzero(collision_by_pose)
        if collision_indices.size:
            first = int(collision_indices[0])
            free_distance = float(max(0.0, distance[max(0, first - 1)]))
        else:
            free_distance = float(horizon)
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
        centre_squared = np.full(
            steering.shape, np.inf, dtype=np.float32)
        radius_squared = self.collision_circle_radius ** 2
        for offset in self.collision_circle_offsets:
            circle_x = x + offset * cosine
            circle_y = y + offset * sine
            dx = obstacles[None, :, 0, None] - circle_x[:, None, :]
            dy = obstacles[None, :, 1, None] - circle_y[:, None, :]
            squared = dx * dx + dy * dy
            collision |= np.any(squared < radius_squared, axis=1)
            centre_squared = np.minimum(
                centre_squared, np.min(squared, axis=(1, 2)))
        has_collision = np.any(collision, axis=1)
        first = np.argmax(collision, axis=1)
        free_indices = np.maximum(first - 1, 0)
        free = np.where(
            has_collision, distance[free_indices], horizon).astype(np.float32)
        clear = np.maximum(
            0.0, np.sqrt(centre_squared) -
            self.collision_circle_radius)
        return free, clear, distance, x, y, yaw, curvature

    def select(self, obstacle_points, heading_hint, corridor_confidence,
               speed, dt):
        horizon = float(np.clip(0.8 + 0.9 * abs(speed), 1.2, 3.2))
        base = np.linspace(self.steering_min, self.steering_max,
                           self.steering_samples)
        hint_curvature = 2.0 * math.sin(heading_hint) / 1.20
        hint_steering = math.atan(self.wheelbase * hint_curvature)
        candidates = np.unique(np.clip(np.concatenate((
            base, [self.previous_steering, hint_steering, 0.0])),
            self.steering_min, self.steering_max))

        evaluated = self._evaluate_many(
            candidates, horizon, obstacle_points)
        free, clearance, distance, x, y, yaw, curvature = evaluated
        feasible = free >= self.hard_stop_distance
        if not np.any(feasible):
            return LatticeResult(
                steering=self.previous_steering, curvature=math.tan(
                    self.previous_steering) / self.wheelbase,
                free_distance=0.0, clearance=0.0, feasible=False,
                score=-math.inf)

        lookahead = np.minimum(1.20, free)
        indices = np.searchsorted(distance, lookahead, side='right') - 1
        indices = np.clip(indices, 0, distance.size - 1)
        rows = np.arange(candidates.size)
        progress = np.minimum(1.0, free / horizon)
        alignment = 0.5 * (
            1.0 + np.cos(yaw[rows, indices] - heading_hint))
        clearance_score = np.clip(clearance / 0.80, 0.0, 1.0)
        target_y = math.tan(heading_hint) * np.maximum(
            x[rows, indices], 0.20)
        centring = 1.0 - np.minimum(
            1.0, np.abs(y[rows, indices] - target_y) / 0.80)
        steering_change = (
            np.abs(candidates - self.previous_steering) /
            max(self.steering_max - self.steering_min, 1.0e-6))
        curvature_scale = max(
            abs(math.tan(self.steering_min) / self.wheelbase),
            abs(math.tan(self.steering_max) / self.wheelbase))
        curvature_cost = np.abs(curvature) / curvature_scale
        scores = (2.0 * progress + 1.2 * alignment +
                  0.8 * clearance_score +
                  0.6 * centring * corridor_confidence -
                  0.35 * steering_change - 0.15 * curvature_cost)
        scores[~feasible] = -np.inf
        best_index = int(np.argmax(scores))
        score = float(scores[best_index])
        desired = float(candidates[best_index])
        maximum_change = self.steering_slew * max(float(dt), 0.0)
        steering = float(np.clip(
            desired, self.previous_steering - maximum_change,
            self.previous_steering + maximum_change))
        steering = float(np.clip(
            steering, self.steering_min, self.steering_max))
        evaluated = self._evaluate(steering, horizon, obstacle_points)
        free_distance, clearance, _, _, _, _, curvature = evaluated
        feasible = free_distance >= self.hard_stop_distance
        self.previous_steering = steering
        return LatticeResult(
            steering=steering, curvature=curvature,
            free_distance=free_distance, clearance=clearance,
            feasible=feasible, score=score)
