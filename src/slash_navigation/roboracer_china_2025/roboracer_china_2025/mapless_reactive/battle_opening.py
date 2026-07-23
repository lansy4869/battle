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

"""
ROS-free equivalent extraction of the user-provided Battle direction cue.

The scan sampling, opening choice, temporal state and steering law in this
module are derived from the direction chain in the user's
``battle_fast2_node.py``.  This is an interoperability refactor and makes no
claim that the underlying Battle algorithm is original work of Slash-MARC.

Speed selection, ROS communication, logging and the intensity-based dynamic
obstacle branch are intentionally excluded.  The latter is inactive for the
range-and-angle-only interface provided here.
"""

from dataclasses import dataclass
import math

import numpy as np


DIR_DETECT_THRESHOLD = 2.5
THRESHOLD_TURN = 0.5


@dataclass(frozen=True)
class BattleCueResult:
    """One Battle directional observation."""

    steering: float
    heading: float
    raw_angle: float
    max_dir_index: float
    max_distance: float
    opening_count: int


class BattleOpeningCue:
    """
    Minimal stateful Battle direction estimator.

    Inputs are a standard, uniformly spaced LaserScan represented by equally
    sized ``ranges`` and ``angles`` arrays.  Angles must increase from right
    to left, as in the F1TENTH/ROS scan contract.
    """

    def __init__(self, wheelbase=0.25, heading_lookahead=1.20):
        self.wheelbase = float(wheelbase)
        self.heading_lookahead = float(heading_lookahead)
        self.reset()

    def reset(self):
        """Restore the steering-relevant Battle temporal state."""
        self.last_angle = 0.0
        self.last_max_dir_index = 0.0
        self.go_straight = 0
        self.transition = 0
        self.last_in_hidden = False
        self.turn_rate = 1.0
        self.p_gain = 1.1

    @staticmethod
    def _fill_zeros(data):
        result = list(data)
        for index in range(len(result)):
            if result[index] != 0:
                continue
            left = next(
                (result[j] for j in range(index - 1, -1, -1)
                 if result[j] != 0),
                None,
            )
            if left is not None:
                result[index] = left
                continue
            right = next(
                (result[j] for j in range(index + 1, len(result))
                 if result[j] != 0),
                None,
            )
            if right is not None:
                result[index] = right
        return result

    @staticmethod
    def _filter_anomalous(data, maximum, angle_range=2):
        # Preserve Battle's condition exactly.  Since the tested window
        # contains i itself, it is normally a no-op.
        result = np.asarray(data, dtype=np.float64).copy()
        for index in range(1, len(result) - 1):
            if result[index] != maximum:
                if all(
                    result[j] == maximum
                    for j in range(index - angle_range,
                                   index + angle_range + 1)
                    if 0 <= j < len(result)
                ):
                    result[index] = (
                        result[index - 1] + result[index + 1]) / 2.0
        return result.tolist()

    @staticmethod
    def _sample_front(ranges, angle_min, angle_increment):
        """Reproduce Battle ``get_range(-89, 91)``, then reverse it."""
        sampled = []
        for degree in range(-89, 91):
            angle = np.deg2rad(degree)
            centre = int((angle - angle_min) / angle_increment)
            start = max(0, centre - 2)
            end = min(len(ranges), centre + 2)
            window = np.sort(np.asarray(ranges[start:end]))
            if len(window) > 2:
                sampled.append(window[2])
            elif len(window) > 0:
                sampled.append(window[0])
            else:
                sampled.append(0.0)
        sampled.reverse()
        return sampled

    def steering_to_heading(self, steering):
        """Invert Slash-MARC's heading-hint pure-pursuit conversion."""
        sine = (
            math.tan(float(steering)) * self.heading_lookahead /
            (2.0 * self.wheelbase)
        )
        heading = math.asin(float(np.clip(sine, -1.0, 1.0)))
        return float(np.clip(heading, -1.35, 1.35))

    def step(self, ranges, angles):
        """Return the stateful Battle direction cue for one scan."""
        ranges = np.asarray(ranges, dtype=np.float64)
        angles = np.asarray(angles, dtype=np.float64)
        if ranges.ndim != 1 or angles.ndim != 1:
            raise ValueError('ranges and angles must be one-dimensional')
        if len(ranges) != len(angles) or len(ranges) < 4:
            raise ValueError('ranges and angles must have equal length >= 4')
        increments = np.diff(angles)
        angle_increment = float(increments[0])
        if angle_increment <= 0.0:
            raise ValueError('angles must be strictly increasing')
        if not np.allclose(
                increments, angle_increment,
                rtol=1.0e-7, atol=1.0e-12):
            raise ValueError(
                'Battle cue requires uniformly spaced angles')

        clean_ranges = np.nan_to_num(
            ranges, nan=0.0, posinf=0.0, neginf=0.0)
        direction = self._sample_front(
            clean_ranges, float(angles[0]), angle_increment)
        length = len(direction)

        opening_regions = []
        max_distance = 0.0
        max_direction_index = 0.0
        direction = self._fill_zeros(direction)

        for index in range(length):
            if (
                    direction[index] > max_distance and
                    index > 20 and index < 160):
                max_distance = direction[index]
            if direction[index] > DIR_DETECT_THRESHOLD:
                direction[index] = DIR_DETECT_THRESHOLD

        direction = self._filter_anomalous(
            direction, DIR_DETECT_THRESHOLD)

        for index in range(0, length - 2):
            if (
                    direction[index] < DIR_DETECT_THRESHOLD and
                    direction[index + 1] == DIR_DETECT_THRESHOLD and
                    len(opening_regions) % 2 == 0):
                opening_regions.append(index + 1)
            elif (
                    direction[index] == DIR_DETECT_THRESHOLD and
                    direction[index + 1] < DIR_DETECT_THRESHOLD and
                    len(opening_regions) % 2 == 1):
                opening_regions.append(index)

        if len(opening_regions) == 1:
            if opening_regions[0] < 90:
                max_direction_index = int(opening_regions[0] / 2)
            elif opening_regions[0] > 90:
                max_direction_index = int(
                    (opening_regions[0] + length - 2) / 2)
            self.go_straight = 0

        if len(opening_regions) == 2:
            max_direction_index = int(
                (opening_regions[0] + opening_regions[1]) / 2)

        if len(opening_regions) > 2:
            candidate_widths = []
            candidate_directions = []
            for region in range(len(opening_regions) // 2):
                start = opening_regions[2 * region]
                end = opening_regions[2 * region + 1]
                candidate_widths.append(end - start)
                candidate_directions.append((end + start) / 2.0)
            wide_ids = np.where(np.asarray(candidate_widths) > 18)[0]
            if len(wide_ids) != 0:
                selected_directions = np.asarray(
                    candidate_directions)[wide_ids].tolist()
                selected = int(np.argmin(selected_directions))
                max_direction_index = selected_directions[selected]
            else:
                selected = int(np.argmax(np.asarray(candidate_widths)))
                max_direction_index = candidate_directions[selected]
            if max_direction_index < 90:
                max_direction_index -= 2
            else:
                max_direction_index += 2

        if 75 <= max_direction_index <= 105:
            self.go_straight = 1
            self.transition = 0
        elif 0 < max_direction_index < 75:
            self.p_gain = 1.5
            self.turn_rate = 0.8
        elif max_direction_index > 105:
            self.p_gain = 1.5
            self.turn_rate = 0.8

        normal = 1
        if len(opening_regions) == 0:
            if self.go_straight == 1 or self.transition == 1:
                for index in range(0, length - 2):
                    if (
                            direction[index + 1] - direction[index] >
                            THRESHOLD_TURN):
                        max_direction_index = int(
                            (index + 1 + length / 2) / 2)
                        self.p_gain = 0.8
                        normal = 0
                    elif (
                            direction[index] - direction[index + 1] >
                            THRESHOLD_TURN):
                        max_direction_index = int(
                            (index + length / 2) / 2)
                        self.p_gain = 0.8
                        normal = 0
                if normal == 1:
                    max_direction_index = self.last_max_dir_index
                    if self.last_in_hidden:
                        self.turn_rate *= 1.2
                        if self.turn_rate > 2.5:
                            self.turn_rate = 2.5
                    else:
                        self.turn_rate = 1.2
                    self.last_in_hidden = True
                else:
                    self.turn_rate = 1.0
                    self.last_in_hidden = False
                self.transition = 1
                self.go_straight = 0

        direction[0] += 0.00001
        direction[length - 1] += 0.00001
        end_ratio_extreme = (
            direction[0] / direction[length - 1] > 3 or
            direction[length - 1] / direction[0] > 3
        )
        term1 = (
            -max(math.exp(-max_distance / DIR_DETECT_THRESHOLD), 0.7) *
            (max_direction_index - 90) / 360.0 * math.pi
        )
        term2 = (
            (direction[0] - direction[length - 1]) /
            (direction[0] + direction[length - 1])
        )
        derivative_gain = 0.2
        if max_direction_index != 0:
            if end_ratio_extreme:
                derivative_gain = 0.5
                angle = term1 + 0.05 * term2
            else:
                angle = term1 + 0.02 * term2
        else:
            if end_ratio_extreme:
                angle = term1 + 0.1 * term2
            else:
                angle = term1 + 0.05 * term2

        steering = (
            self.p_gain * angle +
            derivative_gain * (angle - self.last_angle)
        )
        self.last_angle = angle
        steering = float(np.clip(
            self.turn_rate * steering, -math.pi / 4, math.pi / 4))
        self.last_max_dir_index = max_direction_index

        return BattleCueResult(
            steering=steering,
            heading=self.steering_to_heading(steering),
            raw_angle=float(angle),
            max_dir_index=float(max_direction_index),
            max_distance=float(max_distance),
            opening_count=len(opening_regions) // 2,
        )
