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

"""LaserScan normalization with conservative no-return and opening handling."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class ProcessedScan:
    angles: np.ndarray
    ranges: np.ndarray
    points: np.ndarray
    hit_mask: np.ndarray
    invalid_fraction: float
    hit_fraction: float


class ScanProcessor:
    """Convert a polar scan to a conservative, temporally stable point set."""

    def __init__(self, no_return_cap=2.5, sensor_x=0.27, sensor_y=0.0,
                 sensor_yaw=0.0, release_delta=0.05,
                 release_frames=2):
        self.no_return_cap = float(no_return_cap)
        self.sensor_x = float(sensor_x)
        self.sensor_y = float(sensor_y)
        self.sensor_yaw = float(sensor_yaw)
        self.release_delta = float(release_delta)
        self.release_frames = int(release_frames)
        self._previous = None
        self._opening_candidate = None
        self._opening_count = None
        self._angle_min = None
        self._angle_increment = None

    def reset(self):
        self._previous = None
        self._opening_candidate = None
        self._opening_count = None
        self._angle_min = None
        self._angle_increment = None

    def process(self, ranges, angle_min, angle_increment, range_min,
                range_max):
        raw = np.asarray(ranges, dtype=np.float64)
        if raw.ndim != 1 or raw.size < 8:
            raise ValueError('scan must contain at least eight beams')
        if not (math.isfinite(angle_min) and
                math.isfinite(angle_increment) and
                abs(angle_increment) > 1.0e-9):
            raise ValueError('invalid scan angle contract')

        angle_contract_changed = (
            self._angle_min is not None and
            (not math.isclose(
                float(angle_min), self._angle_min,
                rel_tol=1.0e-9, abs_tol=1.0e-9) or
             not math.isclose(
                 float(angle_increment), self._angle_increment,
                 rel_tol=1.0e-9, abs_tol=1.0e-9)))
        if angle_contract_changed:
            self._previous = None
            self._opening_candidate = None
            self._opening_count = None
        self._angle_min = float(angle_min)
        self._angle_increment = float(angle_increment)

        angles = float(angle_min) + np.arange(raw.size) * float(angle_increment)
        finite_hit = (np.isfinite(raw) & (raw >= float(range_min)) &
                      (raw <= float(range_max) + 1.0e-6))
        positive_inf = np.isposinf(raw)
        valid = finite_hit | positive_inf
        invalid_fraction = 1.0 - float(np.count_nonzero(valid)) / raw.size
        hit_fraction = float(np.count_nonzero(finite_hit)) / raw.size

        normalized = np.empty_like(raw)
        normalized[finite_hit] = np.clip(
            raw[finite_hit], float(range_min), float(range_max))
        normalized[positive_inf] = min(
            self.no_return_cap, float(range_max))
        # Invalid beams become a nearby occupied endpoint. A high invalid
        # fraction is also rejected by the planner health gate.
        normalized[~valid] = float(range_min)

        if raw.size > 2:
            spatial = normalized.copy()
            triples = np.vstack((normalized[:-2], normalized[1:-1],
                                 normalized[2:]))
            spatial[1:-1] = np.median(triples, axis=0)
            # Never erase a newly observed close return with spatial filtering.
            normalized = np.minimum(normalized, spatial)

        normalized = self._hold_openings(normalized)
        beam_angles = angles + self.sensor_yaw
        points = np.column_stack((
            self.sensor_x + normalized * np.cos(beam_angles),
            self.sensor_y + normalized * np.sin(beam_angles)))
        return ProcessedScan(
            angles=angles, ranges=normalized, points=points,
            hit_mask=finite_hit, invalid_fraction=invalid_fraction,
            hit_fraction=hit_fraction)

    def _hold_openings(self, current):
        if self._previous is None or self._previous.shape != current.shape:
            self._previous = current.copy()
            self._opening_candidate = current.copy()
            self._opening_count = np.zeros(current.shape, dtype=np.int16)
            return current

        opening = current > self._previous + self.release_delta
        consistent = (opening &
                      (np.abs(current - self._opening_candidate) <=
                       self.release_delta))
        new_count = np.where(
            opening, np.where(consistent, self._opening_count + 1, 1), 0)
        release = opening & (new_count >= self.release_frames)
        filtered = np.where(opening & ~release, self._previous, current)

        self._opening_candidate = np.where(
            opening, current, self._opening_candidate)
        self._opening_count = new_count
        self._previous = filtered.copy()
        return filtered
