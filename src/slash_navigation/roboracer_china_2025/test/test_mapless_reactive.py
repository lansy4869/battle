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
from dataclasses import fields
from pathlib import Path

import numpy as np
import pytest
import yaml

from roboracer_china_2025.mapless_reactive.applied_feedback import (
    AppliedFeedbackGate,
)
from roboracer_china_2025.mapless_reactive.battle_opening import (
    BattleOpeningCue,
)
from roboracer_china_2025.mapless_reactive.curvature_lattice import (
    CurvatureLattice,
)
from roboracer_china_2025.mapless_reactive.disparity import (
    extend_disparities,
)
from roboracer_china_2025.mapless_reactive.corridor import (
    _blend_direction_cues,
    _corridor_heading,
    _gap_heading,
    _prefer_single_boundary_tangent,
    direction_hint,
    slew_heading,
)
from roboracer_china_2025.mapless_reactive.planner import (
    MaplessReactivePlanner,
    PlannerConfig,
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


def test_battle_opening_reset_replays_the_initial_command():
    angles = np.linspace(-2.35, 2.35, 1080)
    ranges = np.full(angles.shape, 5.0)
    cue = BattleOpeningCue()

    first = cue.step(ranges, angles)
    second = cue.step(ranges, angles)
    cue.reset()
    replay = cue.step(ranges, angles)

    assert second.steering != first.steering
    assert replay == first


def test_battle_opening_rejects_nonuniform_angles():
    angles = np.linspace(-2.35, 2.35, 1080)
    angles[500] += 0.001

    with pytest.raises(ValueError, match='uniformly spaced'):
        BattleOpeningCue().step(np.full(angles.shape, 2.0), angles)


def test_battle_steering_to_heading_matches_lattice_conversion():
    cue = BattleOpeningCue(wheelbase=0.25, heading_lookahead=1.20)
    steering = 0.20
    expected = math.asin(
        math.tan(steering) * 1.20 / (2.0 * 0.25))

    assert cue.steering_to_heading(steering) == pytest.approx(expected)
    assert cue.steering_to_heading(math.pi / 4) == pytest.approx(1.35)


def test_disparity_extension_closes_vehicle_width():
    ranges = np.array([2.0, 2.0, 0.60, 3.0, 3.0, 3.0])
    extended = extend_disparities(
        ranges, angle_increment=0.05, inflation_radius=0.24,
        jump_threshold=0.25)
    assert extended[3] == 0.60
    assert np.all(extended <= ranges)


def test_heading_cue_rejects_single_frame_gap_flip():
    assert slew_heading(1.35, -0.25, 0.30) == pytest.approx(0.05)
    assert slew_heading(-1.35, 0.25, 0.30) == pytest.approx(-0.05)


def test_reactive_opening_centre_is_symmetric_and_mirror_stable():
    angles = np.linspace(-1.2, 1.2, 241)
    ranges = 0.65 + 1.5 * np.exp(-0.5 * (angles / 0.35) ** 2)
    points = np.column_stack((
        ranges * np.cos(angles), ranges * np.sin(angles)))
    hit_mask = np.zeros(angles.shape, dtype=bool)

    centred = direction_hint(
        points, hit_mask, angles, ranges, maximum_change=math.inf)
    shifted = direction_hint(
        points, hit_mask, angles, np.roll(ranges, 30),
        maximum_change=math.inf)
    mirrored = direction_hint(
        points, hit_mask, angles, np.roll(ranges, -30),
        maximum_change=math.inf)

    assert centred.mode == 'reactive'
    assert abs(centred.heading) < 1.0e-6
    assert shifted.heading == pytest.approx(-mirrored.heading, abs=1.0e-6)


def test_single_visible_wall_retains_a_tangent_cue():
    x = np.linspace(0.25, 2.0, 120)
    y = 0.80 + 0.20 * x
    angles = np.arctan2(y, x)
    order = np.argsort(angles)
    points = np.column_stack((x, y))[order]

    heading, confidence = _corridor_heading(
        points, np.ones(x.shape, dtype=bool), angles[order], 2.0944)

    assert heading == pytest.approx(math.atan(0.20), abs=0.02)
    assert confidence > 0.25


def test_rear_side_opening_cannot_dominate_forward_gap_target():
    angles = np.linspace(-2.10, 2.10, 421)
    ranges = np.full(angles.shape, 0.70)
    ranges[np.abs(angles - 1.80) < 0.15] = 5.0
    ranges[np.abs(angles - 0.45) < 0.15] = 1.20

    heading = _gap_heading(
        angles, ranges, previous_heading=0.0, fov_rad=1.35)

    assert 0.20 < heading < 0.80


def test_supported_wall_tangent_keeps_a_majority_direction_vote():
    fused = _blend_direction_cues(
        corridor_heading=0.80, corridor_confidence=0.40,
        gap_heading=-0.60, minimum_corridor_weight=0.50)

    assert fused > 0.0


def test_single_boundary_resolves_opposed_gap_but_two_walls_do_not():
    arguments = dict(
        corridor_heading=0.80, corridor_confidence=0.35,
        gap_heading=-0.90)

    assert _prefer_single_boundary_tangent(
        **arguments, single_boundary=True)
    assert not _prefer_single_boundary_tangent(
        **arguments, single_boundary=False)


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


def test_scan_angle_contract_change_resets_temporal_opening_state():
    processor = ScanProcessor(no_return_cap=2.5, release_frames=2)
    processor.process([1.0] * 10, -0.5, 0.1, 0.1, 10.0)
    changed = processor.process([2.0] * 10, -0.4, 0.1, 0.1, 10.0)
    assert np.allclose(changed.ranges, 2.0)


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


def test_joint_lattice_respects_command_acceleration_window():
    lattice = CurvatureLattice()
    obstacles = np.empty((0, 2), dtype=np.float64)
    first = lattice.select(
        obstacles, heading_hint=0.0, corridor_confidence=1.0,
        speed=0.0, dt=0.1)
    second = lattice.select(
        obstacles, heading_hint=0.0, corridor_confidence=1.0,
        speed=first.speed, dt=0.1)
    assert 0.0 < first.speed <= 0.08 + 1.0e-6
    assert first.speed <= first.speed_limit + 1.0e-6
    assert second.speed <= first.speed + 0.08 + 1.0e-6


def test_joint_lattice_couples_visibility_to_selected_speed():
    lattice = CurvatureLattice(
        steering_min=0.0, steering_max=0.001,
        steering_slew=10.0, acceleration_slew=10.0)
    result = lattice.select(
        np.asarray([[1.20, 0.0]]), heading_hint=0.0,
        corridor_confidence=1.0, speed=0.0, dt=1.0)
    expected_visibility_limit = (
        max(0.0, result.free_distance - lattice.visibility_margin) /
        max(lattice.soft_ttc, lattice.joint_horizon))
    assert result.speed > 0.0
    assert result.speed <= expected_visibility_limit + 1.0e-6
    assert result.speed <= result.speed_limit + 1.0e-6
    assert (
        result.speed * lattice.joint_horizon <=
        result.free_distance - lattice.visibility_margin + 1.0e-6)


def test_joint_lattice_applies_delayed_braking_speed_cap():
    lattice = CurvatureLattice(
        steering_min=0.0, steering_max=0.001,
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=5.0, nominal_speed_cap=5.0,
        reactive_speed_cap=5.0,
        joint_horizon=0.20, soft_ttc=0.20,
        control_delay_s=0.20, braking_deceleration=2.0)
    free = np.asarray([2.22], dtype=np.float64)
    limits, hard_safe = lattice._speed_limits(
        free, np.asarray([0.0]), measured_speed=0.0,
        corridor_confidence=1.0, cautious=False, dt=1.0,
        yaw_rate=None)
    usable = free[0] - lattice.visibility_margin
    expected = (
        -lattice.braking_deceleration * lattice.control_delay_s +
        math.sqrt(
            (lattice.braking_deceleration *
             lattice.control_delay_s) ** 2 +
            2.0 * lattice.braking_deceleration * usable))
    assert hard_safe[0]
    assert limits[0] == pytest.approx(expected, rel=1.0e-6)


def test_joint_lattice_fails_closed_when_current_speed_cannot_brake():
    lattice = CurvatureLattice(
        steering_min=0.0, steering_max=0.001,
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=3.0, reactive_speed_cap=3.0,
        hard_ttc=0.01, control_delay_s=0.20,
        braking_deceleration=1.0)
    lattice.sync_command(steering=0.0, speed=2.0)
    result = lattice.select(
        np.asarray([[1.50, 0.0]]), heading_hint=0.0,
        corridor_confidence=1.0, speed=0.0, dt=0.1)
    assert result.feasible
    assert result.speed == 0.0


def test_yaw_residual_cap_is_continuous_across_the_old_threshold():
    lattice = CurvatureLattice(
        speed_cap=2.0, nominal_speed_cap=2.0,
        reactive_speed_cap=2.0, acceleration_slew=10.0,
        lateral_acceleration=1.5)
    curvature = np.asarray([math.tan(0.18) / 0.25])
    free = np.asarray([10.0])
    below, safe_below = lattice._speed_limits(
        free, curvature, measured_speed=1.2,
        corridor_confidence=1.0, cautious=False, dt=1.0,
        yaw_rate=0.070)
    above, safe_above = lattice._speed_limits(
        free, curvature, measured_speed=1.2,
        corridor_confidence=1.0, cautious=False, dt=1.0,
        yaw_rate=0.075)

    assert safe_below[0] and safe_above[0]
    assert below[0] > lattice.cautious_speed_cap
    assert above[0] > lattice.cautious_speed_cap
    assert abs(float(above[0] - below[0])) < 0.05


def test_corridor_confidence_cap_is_continuous_across_old_threshold():
    lattice = CurvatureLattice(
        speed_cap=2.0, nominal_speed_cap=1.2,
        reactive_speed_cap=0.8, acceleration_slew=10.0)
    free = np.asarray([10.0])
    curvature = np.asarray([0.0])
    below, safe_below = lattice._speed_limits(
        free, curvature, measured_speed=0.0,
        corridor_confidence=0.549, cautious=False, dt=1.0,
        yaw_rate=None)
    above, safe_above = lattice._speed_limits(
        free, curvature, measured_speed=0.0,
        corridor_confidence=0.551, cautious=False, dt=1.0,
        yaw_rate=None)
    cautious, safe_cautious = lattice._speed_limits(
        free, curvature, measured_speed=0.0,
        corridor_confidence=1.0, cautious=True, dt=1.0,
        yaw_rate=None)

    assert safe_below[0] and safe_above[0] and safe_cautious[0]
    assert 0.8 < below[0] < 1.2
    assert 0.8 < above[0] < 1.2
    assert abs(float(above[0] - below[0])) < 0.01
    assert cautious[0] == pytest.approx(lattice.cautious_speed_cap)


def test_measured_lateral_speed_root_has_no_binary_threshold_jump():
    lattice = CurvatureLattice(
        speed_cap=2.0, nominal_speed_cap=2.0,
        reactive_speed_cap=2.0, acceleration_slew=10.0,
        lateral_acceleration=1.5)
    free = np.asarray([10.0])
    curvature = np.asarray([1.0])
    first, safe_first = lattice._speed_limits(
        free, curvature, measured_speed=1.2,
        corridor_confidence=1.0, cautious=False, dt=1.0,
        yaw_rate=1.25)
    second, safe_second = lattice._speed_limits(
        free, curvature, measured_speed=1.2,
        corridor_confidence=1.0, cautious=False, dt=1.0,
        yaw_rate=1.26)

    assert safe_first[0] and safe_second[0]
    assert first[0] == pytest.approx(1.5 / 1.25, rel=1.0e-6)
    assert second[0] == pytest.approx(1.5 / 1.26, rel=1.0e-6)
    assert 0.0 < first[0] - second[0] < 0.02


def test_opportunistic_fast_cap_requires_persistent_straight_certificate():
    lattice = CurvatureLattice(
        steering_min=0.0, steering_max=0.001,
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=2.0, nominal_speed_cap=1.2,
        reactive_speed_cap=0.8, lateral_acceleration=2.0,
        fast_enter_frames=3)
    results = [
        lattice.select(
            np.empty((0, 2)), heading_hint=0.0,
            corridor_confidence=1.0, speed=0.0, dt=1.0)
        for _ in range(3)
    ]
    assert results[0].speed <= 1.2 + 1.0e-6
    assert results[1].speed <= 1.2 + 1.0e-6
    assert results[2].speed > 1.2
    assert results[2].fast_cap_active
    assert lattice.fast_active


def test_opportunistic_fast_cap_is_latched_for_safe_turning_row():
    lattice = CurvatureLattice(
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=2.0, nominal_speed_cap=1.2,
        lateral_acceleration=2.0, fast_enter_frames=1)
    straight = lattice.select(
        np.empty((0, 2)), heading_hint=0.0,
        corridor_confidence=1.0, speed=0.0, dt=1.0)
    turn = lattice.select(
        np.empty((0, 2)), heading_hint=0.8,
        corridor_confidence=1.0, speed=straight.speed, dt=1.0)
    assert straight.speed > 1.2
    assert straight.fast_cap_active
    assert turn.speed > 1.2
    assert turn.fast_cap_active
    assert lattice.fast_active
    assert (
        turn.speed * turn.speed * abs(turn.curvature) <=
        lattice.lateral_acceleration + 1.0e-6)


def test_absolute_speed_bank_avoids_reachable_fraction_fixed_point():
    final_speeds = []
    for initial_speed in (0.0, 0.4, 0.8, 1.2):
        lattice = CurvatureLattice(
            speed_cap=2.0, nominal_speed_cap=1.2,
            reactive_speed_cap=0.8, cautious_speed_cap=0.6,
            visibility_margin=0.22, lateral_acceleration=1.5,
            absolute_speed_grid=True,
            normalized_progress_weight=True)
        lattice.sync_command(steering=0.0, speed=initial_speed)
        speeds = []
        for _ in range(80):
            result = lattice.select(
                np.empty((0, 2)), heading_hint=0.5,
                corridor_confidence=1.0, speed=lattice.previous_speed,
                dt=0.1)
            speeds.append(result.speed)
        final_speeds.append(float(np.mean(speeds[-10:])))

    # The old construction scaled every bin by previous_speed + 0.08.  Its
    # 6/7 bin therefore had the exact fixed point v=0.48 m/s under this
    # constant, obstacle-free observation.  The deployed 2.0 m/s cap also
    # made progress and terminal reserve cancel until their normalization was
    # corrected.  The same observation must now converge independently of
    # command history.
    assert min(final_speeds) > 1.0
    assert max(final_speeds) - min(final_speeds) < 1.0e-6


def test_clearance_excludes_the_known_colliding_pose():
    lattice = CurvatureLattice()
    obstacle = np.asarray([[1.0, 0.0]])

    free, clearance, *_ = lattice._evaluate_many(
        np.asarray([0.0]), 1.5, obstacle)
    scalar = lattice._evaluate(0.0, 1.5, obstacle)

    assert 0.0 < free[0] < 1.5
    assert clearance[0] > 0.0
    assert scalar[1] > 0.0
    assert scalar[0] == pytest.approx(float(free[0]), abs=0.04)


def test_two_stage_path_is_continuous_and_accumulates_both_curvatures():
    lattice = CurvatureLattice(path_step=0.04)
    first = np.asarray([0.20])
    second = np.asarray([-0.10])
    switch = 0.20
    horizon = 1.20

    (free, clearance, distance, x, y, yaw,
     first_curvature, second_curvature) = lattice._evaluate_two_stage(
        first, second, switch, horizon,
        np.empty((0, 2), dtype=np.float64))

    switch_index = int(np.argmin(np.abs(distance - switch)))
    expected_switch_yaw = first_curvature[0] * switch
    expected_terminal_yaw = (
        expected_switch_yaw +
        second_curvature[0] * (horizon - switch))
    assert free[0] == pytest.approx(horizon)
    assert clearance[0] == pytest.approx(10.0)
    assert yaw[0, switch_index] == pytest.approx(
        expected_switch_yaw, abs=1.0e-6)
    assert yaw[0, -1] == pytest.approx(expected_terminal_yaw, abs=1.0e-6)
    assert np.all(np.isfinite(x)) and np.all(np.isfinite(y))


def test_compound_recovery_command_reapplies_pair_visibility_constraint():
    lattice = CurvatureLattice(
        hard_stop_distance=0.55, visibility_margin=0.22,
        compound_switch_distance=0.20)

    result = lattice._compound_recovery_result(
        np.empty((0, 2), dtype=np.float64), heading_hint=0.0, dt=0.10)

    assert result is not None and result.compound_recovery
    assert result.speed == pytest.approx(0.08)
    assert (
        result.speed * lattice.joint_horizon + lattice.visibility_margin <=
        result.free_distance + 1.0e-6)


def test_joint_lattice_enforces_lateral_acceleration_limit():
    lattice = CurvatureLattice(
        steering_min=0.40, steering_max=0.401,
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=3.0, lateral_acceleration=1.20)
    result = lattice.select(
        np.empty((0, 2)), heading_hint=0.60,
        corridor_confidence=1.0, speed=0.0, dt=1.0)
    assert result.speed > 0.0
    assert result.speed ** 2 * abs(result.curvature) <= 1.20 + 1.0e-5


def test_joint_lattice_can_turn_instead_of_stopping_for_straight_ttc():
    lattice = CurvatureLattice(
        steering_slew=10.0, acceleration_slew=10.0, speed_cap=2.0)
    result = lattice.select(
        np.asarray([[1.20, 0.0]]), heading_hint=0.40,
        corridor_confidence=1.0, speed=1.50, dt=1.0)
    assert result.feasible
    assert result.speed > 0.0
    assert abs(result.steering) > 0.05
    assert 1.50 ** 2 * abs(result.curvature) <= 1.20 + 1.0e-5


def test_joint_lattice_stops_when_all_hard_ttc_rows_are_unsafe():
    lattice = CurvatureLattice(
        steering_min=0.0, steering_max=0.001,
        steering_slew=10.0, acceleration_slew=10.0,
        speed_cap=2.0)
    result = lattice.select(
        np.asarray([[1.20, 0.0]]), heading_hint=0.0,
        corridor_confidence=1.0, speed=2.0, dt=1.0)
    assert result.feasible
    assert result.speed == 0.0


def test_stopped_joint_lattice_selects_a_geometrically_safe_row():
    lattice = CurvatureLattice(
        steering_slew=10.0, acceleration_slew=10.0,
        hard_ttc=100.0)
    result = lattice.select(
        np.asarray([[0.65, 0.0]]), heading_hint=0.40,
        corridor_confidence=1.0, speed=0.50, dt=1.0)
    assert result.feasible
    assert result.speed == 0.0
    assert result.free_distance >= lattice.hard_stop_distance


def test_joint_lattice_scores_only_reachable_steering_commands():
    lattice = CurvatureLattice(steering_slew=1.8)
    obstacles = np.empty((0, 2), dtype=np.float64)
    first = lattice.select(
        obstacles, heading_hint=1.0, corridor_confidence=1.0,
        speed=0.0, dt=0.1)
    second = lattice.select(
        obstacles, heading_hint=-1.0, corridor_confidence=1.0,
        speed=first.speed, dt=0.1)
    assert abs(first.steering) <= 0.18 + 1.0e-9
    assert abs(second.steering - first.steering) <= 0.18 + 1.0e-9


def test_stopped_lattice_steers_toward_global_escape_arc():
    lattice = CurvatureLattice(steering_slew=1.8)
    lattice.sync_command(steering=-0.216, speed=0.0)
    obstacle = np.asarray([[0.45, -0.20]], dtype=np.float64)

    recovery = lattice.select(
        obstacle, heading_hint=0.50, corridor_confidence=1.0,
        speed=0.0, dt=0.1)

    assert not recovery.feasible
    assert recovery.recovering
    assert recovery.speed == 0.0
    assert recovery.free_distance < lattice.hard_stop_distance
    assert recovery.steering == pytest.approx(-0.036)
    assert recovery.steering - (-0.216) <= 0.18 + 1.0e-9

    moving = lattice.select(
        obstacle, heading_hint=0.50, corridor_confidence=1.0,
        speed=0.0, dt=0.1)
    assert moving.feasible
    assert not moving.recovering
    assert moving.speed > 0.0
    assert moving.steering - recovery.steering <= 0.18 + 1.0e-9


def test_global_escape_steering_waits_until_vehicle_is_stopped():
    lattice = CurvatureLattice(steering_slew=1.8)
    lattice.sync_command(steering=-0.216, speed=0.40)
    obstacle = np.asarray([[0.45, -0.20]], dtype=np.float64)

    braking = lattice.select(
        obstacle, heading_hint=0.50, corridor_confidence=1.0,
        speed=0.20, dt=0.1)

    assert not braking.feasible
    assert not braking.recovering
    assert braking.speed == 0.0
    assert braking.steering == pytest.approx(-0.216)


def test_stopped_lattice_fails_closed_without_global_escape_arc():
    lattice = CurvatureLattice(steering_slew=1.8)
    lattice.sync_command(steering=-0.216, speed=0.0)

    result = lattice.select(
        np.asarray([[0.24, 0.0]], dtype=np.float64),
        heading_hint=0.50, corridor_confidence=1.0,
        speed=0.0, dt=0.1)

    assert not result.feasible
    assert not result.recovering
    assert result.speed == 0.0
    assert result.steering == pytest.approx(-0.216)


def test_joint_gate_allows_speed_conditioned_creep_below_robust_distance():
    lattice = CurvatureLattice(
        steering_slew=10.0, creep_min_distance=0.37)
    angles = np.linspace(-2.35, 2.35, 181)
    obstacles = np.column_stack((
        0.86 * np.cos(angles), 0.86 * np.sin(angles)))

    for _ in range(lattice.creep_release_frames - 1):
        waiting = lattice.select(
            obstacles, heading_hint=0.0, corridor_confidence=1.0,
            speed=0.0, dt=0.1)
        assert not waiting.feasible
        assert waiting.speed == 0.0

    result = lattice.select(
        obstacles, heading_hint=0.0, corridor_confidence=1.0,
        speed=0.0, dt=0.1)

    assert result.feasible
    assert not result.recovering
    assert 0.0 < result.speed <= 0.08 + 1.0e-6
    assert result.speed <= lattice.creep_speed_cap + 1.0e-9
    assert result.free_distance < lattice.hard_stop_distance
    assert result.free_distance >= max(
        lattice.visibility_margin + lattice.path_step,
        lattice.hard_stop_distance - 2.0 * lattice.path_step)
    assert (
        result.speed * lattice.joint_horizon + lattice.visibility_margin <=
        result.free_distance + 1.0e-6)

    continued = lattice.select(
        obstacles, heading_hint=0.0, corridor_confidence=1.0,
        speed=result.speed, dt=0.1)
    assert continued.feasible
    assert continued.speed >= result.speed
    assert continued.speed <= lattice.creep_speed_cap + 1.0e-6
    assert (
        continued.speed * lattice.joint_horizon +
        lattice.visibility_margin <= continued.free_distance + 1.0e-6)


def test_speed_conditioned_creep_waits_for_a_stopped_vehicle():
    lattice = CurvatureLattice(
        steering_slew=10.0, creep_min_distance=0.37)
    lattice.sync_command(steering=0.0, speed=0.40)
    angles = np.linspace(-2.35, 2.35, 181)
    obstacles = np.column_stack((
        0.86 * np.cos(angles), 0.86 * np.sin(angles)))

    result = lattice.select(
        obstacles, heading_hint=0.0, corridor_confidence=1.0,
        speed=0.20, dt=0.1)

    assert not result.feasible
    assert result.speed == 0.0
    assert result.steering == 0.0


def test_joint_score_breaks_the_saturated_heading_orbit_resonance():
    lattice = CurvatureLattice()
    lattice.sync_command(steering=0.40, speed=0.80)
    result = lattice.select(
        np.empty((0, 2)), heading_hint=1.35,
        corridor_confidence=0.0, speed=0.80, dt=0.10,
        yaw_rate=1.35)
    # The old v*T alignment score kept +0.40 rad because its one-second yaw
    # happened to equal the clipped heading hint.  The corrected score uses a
    # fixed spatial lookahead and net endpoint progress, so it uses the whole
    # reachable slew window to unwind the turn.
    assert result.speed == pytest.approx(0.80)
    assert result.steering <= 0.22 + 1.0e-9


def test_yaw_rate_preview_counteracts_rotation_already_in_progress():
    baseline = CurvatureLattice(yaw_rate_preview_s=0.0)
    damped = CurvatureLattice(yaw_rate_preview_s=0.80)
    baseline.sync_command(steering=0.18, speed=0.80)
    damped.sync_command(steering=0.18, speed=0.80)

    without_preview = baseline.select(
        np.empty((0, 2)), heading_hint=0.80,
        corridor_confidence=1.0, speed=0.80, dt=0.10,
        yaw_rate=0.80)
    with_preview = damped.select(
        np.empty((0, 2)), heading_hint=0.80,
        corridor_confidence=1.0, speed=0.80, dt=0.10,
        yaw_rate=0.80)

    assert with_preview.steering < without_preview.steering


def test_previous_heading_is_rotated_into_the_new_vehicle_frame():
    planner = MaplessReactivePlanner()

    assert planner._transport_heading(0.40, 1.0, 0.10) == pytest.approx(0.30)
    assert planner._transport_heading(-0.25, -0.5, 0.20) == pytest.approx(
        -0.15)
    assert planner._transport_heading(0.40, None, 0.10) == pytest.approx(0.40)


def test_cue_maneuver_damping_is_distance_bounded_and_requires_rearm():
    planner = MaplessReactivePlanner(PlannerConfig(
        cue_maneuver_damping_start=0.20,
        cue_maneuver_damping_end=0.50,
        cue_maneuver_clear_frames=2))

    assert not planner._update_cue_maneuver(True, 1.0, 0.10)
    assert planner._update_cue_maneuver(True, 1.0, 0.10)
    assert planner._update_cue_maneuver(True, 1.0, 0.10)
    assert not planner._update_cue_maneuver(True, 1.0, 0.30)
    assert not planner.cue_maneuver_ready
    assert not planner._update_cue_maneuver(False, 0.0, 0.10)
    assert not planner.cue_maneuver_ready
    assert not planner._update_cue_maneuver(False, 0.0, 0.10)
    assert planner.cue_maneuver_ready


def test_fail_closed_stop_resets_joint_speed_state():
    planner = MaplessReactivePlanner()
    ranges, angle_min, increment = corridor_scan()
    moving = planner.plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1)
    assert moving.speed > 0.0
    stopped = planner.plan(
        [math.nan] * 720, -math.pi, 2.0 * math.pi / 720,
        0.45, 10.0, measured_speed=0.0, dt=0.1)
    assert stopped.speed == 0.0
    assert planner.lattice.previous_speed == 0.0


def test_external_zero_synchronizes_joint_speed_state():
    planner = MaplessReactivePlanner()
    ranges, angle_min, increment = corridor_scan()
    moving = planner.plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1)
    assert moving.speed > 0.0
    planner.stop(steering=0.17)
    assert planner.lattice.previous_speed == 0.0
    assert planner.lattice.previous_steering == 0.17


def test_applied_command_synchronizes_both_joint_dimensions():
    planner = MaplessReactivePlanner()
    planner.sync_command(steering=-0.21, speed=0.64)
    assert planner.lattice.previous_steering == -0.21
    assert planner.lattice.previous_speed == 0.64


def test_multiple_speed_levels_can_choose_an_internal_turn_speed():
    common = {
        'steering_min': 0.40,
        'steering_max': 0.401,
        'steering_slew': 10.0,
        'acceleration_slew': 10.0,
        'speed_cap': 1.2,
        'joint_horizon': 1.0,
    }
    one_level = CurvatureLattice(speed_samples=1, **common)
    joint_levels = CurvatureLattice(speed_samples=7, **common)
    one_level.sync_command(steering=0.40, speed=0.0)
    joint_levels.sync_command(steering=0.40, speed=0.0)
    one_speed = one_level.select(
        np.empty((0, 2)), heading_hint=1.35,
        corridor_confidence=0.0, speed=0.0, dt=1.0)
    joint = joint_levels.select(
        np.empty((0, 2)), heading_hint=1.35,
        corridor_confidence=0.0, speed=0.0, dt=1.0)
    assert one_speed.speed == pytest.approx(one_speed.speed_limit)
    assert joint.speed > 0.0
    assert joint.speed < joint.speed_limit
    assert joint.score > one_speed.score


def _applied_observation(gate, sequence, source='mapless_reactive',
                         topic='/drive', speed=0.0, stop=False,
                         instance_id=bytes(range(16)), publish_ns=None):
    return gate.observe(
        instance_id, sequence,
        1000 + sequence if publish_ns is None else publish_ns,
        stop, source, topic,
        (0.12, 0.0, speed, 0.0, 0.0))


def test_applied_feedback_requires_own_zero_before_reacquisition():
    gate = AppliedFeedbackGate('mapless_reactive', '/drive')
    override = _applied_observation(
        gate, 1, source='teleop', topic='/teleop', speed=0.7)
    positive = _applied_observation(gate, 2, speed=0.6)
    zero = _applied_observation(gate, 3, speed=0.0)
    assert override.blocked and override.reason == 'planner_overridden'
    assert positive.blocked and positive.reason == 'unsafe_positive_reacquire'
    assert zero.reacquired and not zero.blocked


def test_applied_feedback_checks_topic_stop_uuid_and_sequence():
    gate = AppliedFeedbackGate('mapless_reactive', '/drive')
    wrong_topic = _applied_observation(gate, 1, topic='/not_drive')
    assert wrong_topic.blocked and not wrong_topic.own_source
    assert _applied_observation(gate, 2).reacquired
    replay = _applied_observation(gate, 2)
    assert not replay.accepted
    stopped = _applied_observation(gate, 3, stop=True)
    assert stopped.blocked and stopped.reason == 'watchdog_stop'
    restarted_positive = _applied_observation(
        gate, 1, speed=0.5, instance_id=bytes(range(1, 17)),
        publish_ns=2000)
    assert restarted_positive.blocked
    invalid = _applied_observation(
        gate, 4, instance_id=bytes(16))
    assert not invalid.accepted and invalid.fault


def test_delayed_old_watchdog_writer_cannot_reopen_gate():
    gate = AppliedFeedbackGate('mapless_reactive', '/drive')
    watchdog_a = bytes(range(16))
    watchdog_b = bytes(range(1, 17))
    assert _applied_observation(
        gate, 10, instance_id=watchdog_a, publish_ns=1000).reacquired
    override = _applied_observation(
        gate, 1, source='teleop', topic='/teleop', speed=0.6,
        instance_id=watchdog_b, publish_ns=3000)
    delayed = _applied_observation(
        gate, 11, instance_id=watchdog_a, publish_ns=2000)
    assert override.blocked
    assert not delayed.accepted
    assert delayed.reason == 'stale_applied_feedback'
    assert gate.blocked
    assert _applied_observation(
        gate, 2, instance_id=watchdog_b, publish_ns=4000).reacquired


def test_reacquired_joint_window_starts_from_applied_command():
    planner = MaplessReactivePlanner()
    planner.reset(steering=-0.21)
    ranges, angle_min, increment = corridor_scan()
    result = planner.plan(
        ranges, angle_min, increment, 0.45, 10.0,
        measured_speed=0.0, dt=0.1)
    assert result.speed <= 0.08 + 1.0e-6
    assert abs(result.steering - (-0.21)) <= 0.18 + 1.0e-6


def test_deployment_yaml_configures_joint_lattice():
    package_root = Path(__file__).resolve().parents[1]
    config_path = package_root / 'config' / 'mapless_reactive.yaml'
    document = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    parameters = document['mapless_reactive_node']['ros__parameters']
    config_fields = {item.name for item in fields(PlannerConfig)}
    config = PlannerConfig(**{
        name: value for name, value in parameters.items()
        if name in config_fields
    })
    planner = MaplessReactivePlanner(config)
    assert config.direction_mode == 'battle_opening'
    assert planner.lattice.speed_samples == parameters['speed_samples']
    assert planner.lattice.speed_samples == 7
    assert not planner.lattice.absolute_speed_grid
    assert not planner.lattice.normalized_progress_weight
    assert planner.lattice.latched_fast_permit
    assert planner.lattice.confidence_blend_low == 0.45
    assert planner.lattice.confidence_blend_high == 0.65
    assert planner.lattice.yaw_residual_soft == 0.60
    assert planner.lattice.yaw_residual_hard == 1.00
    assert planner.lattice.joint_horizon == parameters['joint_horizon_s']
    assert planner.lattice.hard_stop_distance == 0.55
    assert planner.lattice.visibility_margin == 0.22
    assert planner.lattice.speed_cap == 2.00
    assert planner.lattice.nominal_speed_cap == 1.20
    assert planner.lattice.reactive_speed_cap == 0.80
    assert planner.lattice.lateral_acceleration == 1.50
    assert planner.lattice.control_delay_s == 0.20
    assert planner.lattice.braking_deceleration == 1.50
    assert planner.lattice.fast_min_confidence == 0.60
    assert planner.lattice.fast_max_heading == 0.35
    assert planner.lattice.fast_max_curvature == 0.35
    assert planner.lattice.fast_min_clearance == 0.12
    assert planner.lattice.fast_enter_frames == 3
    assert planner.lattice.compound_recovery_enabled
    assert planner.lattice.compound_switch_distance == 0.20
    assert planner.lattice.compound_horizon == 1.20
    assert planner.lattice.compound_first_samples == 5
    assert planner.lattice.compound_second_samples == 9
