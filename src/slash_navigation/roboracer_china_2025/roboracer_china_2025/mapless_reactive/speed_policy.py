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

"""Visibility-limited speed selection without a fitted braking model."""

import math


class SpeedPolicy:
    def __init__(self, speed_cap=1.20, reactive_cap=0.80,
                 cautious_cap=0.60, acceleration_slew=0.80,
                 visibility_margin=0.25, soft_ttc=1.0,
                 hard_ttc=0.55, lateral_acceleration=1.20,
                 hard_stop_distance=0.45):
        self.speed_cap = float(speed_cap)
        self.reactive_cap = float(reactive_cap)
        self.cautious_cap = float(cautious_cap)
        self.acceleration_slew = float(acceleration_slew)
        self.visibility_margin = float(visibility_margin)
        self.soft_ttc = float(soft_ttc)
        self.hard_ttc = float(hard_ttc)
        self.lateral_acceleration = float(lateral_acceleration)
        self.hard_stop_distance = float(hard_stop_distance)
        self.last_command = 0.0

    def reset(self):
        self.last_command = 0.0

    def select(self, free_distance, curvature, measured_speed,
               corridor_confidence, cautious, dt, yaw_rate=None):
        if free_distance < self.hard_stop_distance:
            self.last_command = 0.0
            return 0.0
        usable = max(0.0, free_distance - self.visibility_margin)
        current = abs(float(measured_speed))
        if current > 0.20 and usable / max(current, 0.05) < self.hard_ttc:
            self.last_command = 0.0
            return 0.0

        visibility_limit = usable / self.soft_ttc
        lateral_limit = math.sqrt(
            self.lateral_acceleration / max(abs(curvature), 0.05))
        if cautious:
            confidence_limit = self.cautious_cap
        elif corridor_confidence < 0.55:
            confidence_limit = self.reactive_cap
        else:
            confidence_limit = self.speed_cap

        if yaw_rate is not None and math.isfinite(float(yaw_rate)):
            expected = measured_speed * curvature
            residual = abs(float(yaw_rate) - expected)
            lateral_measured = abs(measured_speed * float(yaw_rate))
            if residual > 0.80 or lateral_measured > 1.50:
                confidence_limit = min(confidence_limit, self.cautious_cap)

        target = max(0.0, min(
            self.speed_cap, visibility_limit, lateral_limit,
            confidence_limit))
        if target > self.last_command:
            target = min(
                target, self.last_command +
                self.acceleration_slew * max(float(dt), 0.0))
        self.last_command = target
        return target
