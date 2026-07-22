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

import math

import numpy as np

from roboracer_china_2025.mapless_reactive.disparity import (
    extend_disparities,
)
from roboracer_china_2025.mapless_reactive.planner import (
    MaplessReactivePlanner,
)
from roboracer_china_2025.mapless_reactive.scan_model import ScanProcessor


def corridor_scan(width=2.0, front=5.0, beams=720):
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    ranges = np.full(beams, np.inf, dtype=np.float64)
    half = width / 2.0
    for index, angle in enumerate(angles):
        candidates = []
        sine = math.sin(angle)
        cosine = math.cos(angle)
        if sine > 1.0e-6:
            candidates.append(half / sine)
        elif sine < -1.0e-6:
            candidates.append(-half / sine)
        if cosine > 1.0e-6:
            candidates.append(front / cosine)
        candidates = [value for value in candidates if 0.05 < value <= 10.0]
        if candidates:
            ranges[index] = min(candidates)
    return ranges, angles[0], 2.0 * math.pi / beams


def test_disparity_extension_closes_vehicle_width():
    ranges = np.array([2.0, 2.0, 0.60, 3.0, 3.0, 3.0])
    extended = extend_disparities(
        ranges, angle_increment=0.05, inflation_radius=0.24,
        jump_threshold=0.25)
    assert extended[3] == 0.60
    assert np.all(extended <= ranges)


def test_opening_requires_two_consistent_frames():
    processor = ScanProcessor(no_return_cap=2.5, release_frames=2)
    first = processor.process(
        [1.0] * 10, -0.5, 0.1, 0.1, 10.0)
    second = processor.process(
        [2.0] * 10, -0.5, 0.1, 0.1, 10.0)
    third = processor.process(
        [2.0] * 10, -0.5, 0.1, 0.1, 10.0)
    assert np.allclose(first.ranges, 1.0)
    assert np.allclose(second.ranges, 1.0)
    assert np.allclose(third.ranges, 2.0)


def test_new_close_obstacle_is_accepted_immediately():
    processor = ScanProcessor(no_return_cap=2.5)
    processor.process([2.0] * 10, -0.5, 0.1, 0.1, 10.0)
    close = processor.process([0.7] * 10, -0.5, 0.1, 0.1, 10.0)
    assert np.allclose(close.ranges, 0.7)


def test_straight_corridor_produces_bounded_forward_command():
    planner = MaplessReactivePlanner()
    ranges, angle_min, increment = corridor_scan()
    result = planner.plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1, cautious=False)
    assert result.reason == 'ok'
    assert result.mode == 'corridor'
    assert result.corridor_confidence >= 0.55
    assert 0.0 < result.speed <= 0.08 + 1.0e-9
    assert abs(result.steering) < 0.08
    assert result.free_distance >= 1.0


def test_direct_rear_self_return_does_not_block_forward_motion():
    planner = MaplessReactivePlanner()
    ranges, angle_min, increment = corridor_scan()
    ranges[0] = 0.45
    result = planner.plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1, cautious=False)
    assert result.reason == 'ok'
    assert result.speed > 0.0


def test_close_front_wall_stops():
    planner = MaplessReactivePlanner()
    ranges, angle_min, increment = corridor_scan(front=0.35)
    result = planner.plan(
        ranges, angle_min, increment, 0.05, 10.0,
        measured_speed=0.4, dt=0.1, cautious=False)
    assert result.speed == 0.0
    assert result.mode == 'stopped'


def test_all_no_return_scan_is_rejected():
    planner = MaplessReactivePlanner()
    result = planner.plan(
        [math.inf] * 720, -math.pi, 2.0 * math.pi / 720,
        0.45, 10.0, measured_speed=0.0, dt=0.1)
    assert result.speed == 0.0
    assert result.reason == 'insufficient_returns'


def test_invalid_scan_is_fail_closed():
    planner = MaplessReactivePlanner()
    result = planner.plan(
        [math.nan] * 720, -math.pi, 2.0 * math.pi / 720,
        0.45, 10.0, measured_speed=0.0, dt=0.1)
    assert result.speed == 0.0
    assert result.reason == 'invalid_scan_fraction'


def test_imu_is_optional_for_same_basic_plan():
    ranges, angle_min, increment = corridor_scan()
    without_imu = MaplessReactivePlanner().plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1, yaw_rate=None)
    with_imu = MaplessReactivePlanner().plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1, yaw_rate=0.01)
    assert without_imu.steering == with_imu.steering
    assert without_imu.speed == with_imu.speed
