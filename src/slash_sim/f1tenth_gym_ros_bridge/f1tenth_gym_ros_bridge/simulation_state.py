"""Deterministic, ROS-free state helpers for the F1TENTH gym bridge."""

from dataclasses import dataclass
import math
from typing import Optional

import numpy as np
from vda_rhp_core.vehicle_contract import (
    VehicleContract,
    make_vehicle_contract,
)


__all__ = (
    "ScanContract",
    "ScanView",
    "VehicleContract",
    "make_vehicle_contract",
    "create_f110_environment",
    "full_scan_view",
    "racing_scan_view",
    "scan_contract_from_environment",
)


@dataclass(frozen=True)
class ScanContract:
    """Immutable LiDAR geometry read from the active simulator instance."""

    beam_count: int
    fov_rad: float
    angle_increment_rad: float
    max_range_m: float

    def __post_init__(self) -> None:
        if (
            isinstance(self.beam_count, bool)
            or not isinstance(self.beam_count, int)
            or self.beam_count < 2
        ):
            raise ValueError("beam_count must be an integer of at least two")
        for name in ("fov_rad", "angle_increment_rad", "max_range_m"):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                or float(value) <= 0.0
            ):
                raise ValueError("{} must be finite and positive".format(name))
        expected_increment = float(self.fov_rad) / (self.beam_count - 1)
        if not math.isclose(
            float(self.angle_increment_rad),
            expected_increment,
            rel_tol=1.0e-9,
            abs_tol=1.0e-12,
        ):
            raise ValueError("angle_increment_rad disagrees with fov and beam_count")

    @property
    def angle_min_rad(self) -> float:
        return -0.5 * float(self.fov_rad)

    @property
    def angle_max_rad(self) -> float:
        return self.angle_min_rad + (
            (self.beam_count - 1) * float(self.angle_increment_rad)
        )

    def validate_racing_window(self, half_angle_rad, racing_beams) -> None:
        if (
            isinstance(half_angle_rad, bool)
            or not isinstance(half_angle_rad, (int, float))
            or not math.isfinite(float(half_angle_rad))
            or float(half_angle_rad) <= 0.0
            or float(half_angle_rad) > 0.5 * float(self.fov_rad)
        ):
            raise ValueError("half_angle_rad must be inside the simulator FOV")
        if (
            isinstance(racing_beams, bool)
            or not isinstance(racing_beams, int)
            or racing_beams < 2
        ):
            raise ValueError("racing_beams must be an integer of at least two")


@dataclass(frozen=True)
class ScanView:
    """Immutable ranges and ROS LaserScan geometry for one output view."""

    ranges: tuple
    angle_min_rad: float
    angle_increment_rad: float
    angle_max_rad: float
    max_range_m: float


def scan_contract_from_environment(environment):
    """Read and cross-check the ego RaceCar and ScanSimulator2D contract."""

    try:
        unwrapped = environment.unwrapped
        simulator = unwrapped.sim
        environment_ego_index = unwrapped.ego_idx
        simulator_ego_index = simulator.ego_idx
        agents = simulator.agents
    except (AttributeError, TypeError) as exc:
        raise ValueError("environment scan contract is unavailable") from exc

    if (
        isinstance(environment_ego_index, bool)
        or not isinstance(environment_ego_index, int)
        or environment_ego_index != simulator_ego_index
    ):
        raise ValueError("environment and simulator ego indices disagree")
    if not 0 <= environment_ego_index < len(agents):
        raise ValueError("ego index is outside simulator agents")

    agent = agents[environment_ego_index]
    try:
        scanner = agent.scan_simulator
        contract = ScanContract(
            beam_count=scanner.num_beams,
            fov_rad=scanner.fov,
            angle_increment_rad=scanner.angle_increment,
            max_range_m=scanner.max_range,
        )
    except AttributeError as exc:
        raise ValueError("ego scan simulator contract is unavailable") from exc

    if agent.num_beams != contract.beam_count:
        raise ValueError("agent beam_count disagrees with scan simulator")
    if not math.isclose(
        float(agent.fov),
        float(contract.fov_rad),
        rel_tol=1.0e-9,
        abs_tol=1.0e-12,
    ):
        raise ValueError("agent fov disagrees with scan simulator")
    return contract


def full_scan_view(contract, ranges):
    """Bind one range vector to its validated simulator scan geometry."""

    if not isinstance(contract, ScanContract):
        raise TypeError("contract must be a ScanContract")
    values = np.asarray(ranges, dtype=np.float64)
    if values.ndim != 1 or values.size != contract.beam_count:
        raise ValueError("range count must equal scan contract beam_count")
    return ScanView(
        ranges=tuple(float(value) for value in values),
        angle_min_rad=contract.angle_min_rad,
        angle_increment_rad=float(contract.angle_increment_rad),
        angle_max_rad=contract.angle_max_rad,
        max_range_m=float(contract.max_range_m),
    )


def racing_scan_view(
    contract, ranges, *, half_angle_rad, racing_beams
):
    """Resample a centered racing view without exceeding the true FOV."""

    full_view = full_scan_view(contract, ranges)
    contract.validate_racing_window(half_angle_rad, racing_beams)
    full_angles = contract.angle_min_rad + np.arange(
        contract.beam_count, dtype=np.float64
    ) * float(contract.angle_increment_rad)
    target_angles = np.linspace(
        -float(half_angle_rad),
        float(half_angle_rad),
        racing_beams,
    )
    racing_ranges = np.interp(
        target_angles,
        full_angles,
        np.asarray(full_view.ranges, dtype=np.float64),
    )
    angle_increment = (2.0 * float(half_angle_rad)) / (racing_beams - 1)
    return ScanView(
        ranges=tuple(float(value) for value in racing_ranges),
        angle_min_rad=-float(half_angle_rad),
        angle_increment_rad=angle_increment,
        angle_max_rad=float(half_angle_rad),
        max_range_m=float(contract.max_range_m),
    )


def create_f110_environment(
    make_environment,
    *,
    map_base,
    map_ext,
    num_agents,
    timestep,
    vehicle_contract,
):
    """Create ``f110-v0`` with explicit geometry and LiDAR placement."""

    if not isinstance(vehicle_contract, VehicleContract):
        raise TypeError("vehicle_contract must be a VehicleContract")
    return make_environment(
        "f110-v0",
        map=map_base,
        map_ext=map_ext,
        num_agents=num_agents,
        timestep=timestep,
        params=vehicle_contract.gym_params(),
        lidar_dist=float(vehicle_contract.lidar_dist_m),
    )


@dataclass(frozen=True)
class DriveCommand:
    """A simulator command expressed in the bridge's native units."""

    steering_rad: float
    speed_mps: float


class CommandWatchdog:
    """Return a fail-safe zero command when bridge receipt data is stale."""

    def __init__(self, timeout_s: float):
        timeout_s = float(timeout_s)
        if not math.isfinite(timeout_s) or timeout_s < 0.0:
            raise ValueError("timeout_s must be finite and non-negative")
        self.timeout_s = timeout_s
        self._command = DriveCommand(0.0, 0.0)
        self._stamp_s: Optional[float] = None

    def update(self, steering_rad: float, speed_mps: float, stamp_s: float) -> None:
        values = (float(steering_rad), float(speed_mps), float(stamp_s))
        if not all(math.isfinite(value) for value in values):
            raise ValueError("command values and stamp_s must be finite")
        self._command = DriveCommand(values[0], values[1])
        self._stamp_s = values[2]

    def command_at(self, now_s: float) -> DriveCommand:
        now_s = float(now_s)
        if not math.isfinite(now_s) or self._stamp_s is None:
            return DriveCommand(0.0, 0.0)
        age_s = now_s - self._stamp_s
        if age_s < 0.0 or age_s > self.timeout_s:
            return DriveCommand(0.0, 0.0)
        return self._command


@dataclass(frozen=True)
class RelativeOdomPose:
    """Pose after applying the inverse reset-origin transform."""

    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class RelativeOdomOrigin:
    """The absolute simulator pose used as the benchmark odometry origin."""

    x_m: float
    y_m: float
    yaw_rad: float

    def to_relative(self, x_m: float, y_m: float, yaw_rad: float) -> RelativeOdomPose:
        dx_m = float(x_m) - float(self.x_m)
        dy_m = float(y_m) - float(self.y_m)
        cosine = math.cos(float(self.yaw_rad))
        sine = math.sin(float(self.yaw_rad))
        relative_x_m = cosine * dx_m + sine * dy_m
        relative_y_m = -sine * dx_m + cosine * dy_m
        relative_yaw_rad = _wrap_angle(float(yaw_rad) - float(self.yaw_rad))
        return RelativeOdomPose(relative_x_m, relative_y_m, relative_yaw_rad)


class ExperimentAccumulator:
    """Accumulate directed track progress and run-level safety events."""

    def __init__(
        self,
        centerline: np.ndarray,
        minimum_lap_fraction: float = 0.90,
        maximum_step_fraction: float = 0.30,
    ):
        points = np.asarray(centerline, dtype=np.float64)
        if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] < 2:
            raise ValueError("centerline must contain at least two x,y points")
        points = points[:, :2]
        if not np.all(np.isfinite(points)):
            raise ValueError("centerline coordinates must be finite")

        starts = points
        vectors = np.roll(points, -1, axis=0) - points
        lengths = np.linalg.norm(vectors, axis=1)
        valid = lengths > np.finfo(np.float64).eps
        if not np.any(valid):
            raise ValueError("centerline must have non-zero length")

        self._segment_starts = starts[valid]
        self._segment_vectors = vectors[valid]
        self._segment_lengths = lengths[valid]
        self._segment_length_squared = self._segment_lengths ** 2
        self._segment_start_s = np.concatenate(
            (np.array([0.0]), np.cumsum(self._segment_lengths[:-1]))
        )
        self.track_length_m = float(np.sum(self._segment_lengths))

        self.minimum_lap_fraction = float(minimum_lap_fraction)
        self.maximum_step_fraction = float(maximum_step_fraction)
        if not 0.0 < self.minimum_lap_fraction <= 1.0:
            raise ValueError("minimum_lap_fraction must be in (0, 1]")
        if not 0.0 < self.maximum_step_fraction <= 0.5:
            raise ValueError("maximum_step_fraction must be in (0, 0.5]")

        self.collision = False
        self.collision_count = 0
        self.reset_count = 0
        self.progress_m = 0.0
        self.lap_count = 0
        self.rejected_progress_jump_count = 0
        self.current_lap_time_s = 0.0
        self.last_lap_time_s = 0.0

        self._collision_active = False
        self._seam_s_m = 0.0
        self._previous_phase_m = 0.0
        self._signed_run_progress_m = 0.0
        self._lap_directed_progress_m = 0.0
        self._lap_start_s: Optional[float] = None

    def initialize(self, x_m: float, y_m: float, now_s: float) -> None:
        """Set the initial reset pose as the progress and lap-time baseline."""

        self._seam_s_m = self._project(float(x_m), float(y_m))
        self._previous_phase_m = 0.0
        self._signed_run_progress_m = 0.0
        self.progress_m = 0.0
        self._lap_directed_progress_m = 0.0
        self._lap_start_s = float(now_s)
        self.current_lap_time_s = 0.0

    def update(
        self,
        x_m: float,
        y_m: float,
        collision: bool,
        reset_happened: bool,
        now_s: float,
    ) -> None:
        """Record one observed simulator state."""

        now_s = float(now_s)
        projected_s_m = self._project(float(x_m), float(y_m))

        collision = bool(collision)
        if collision and not self._collision_active:
            self.collision_count += 1
            self.collision = True
        self._collision_active = collision

        if reset_happened:
            self.reset_count += 1
            self._seam_s_m = projected_s_m
            self._previous_phase_m = 0.0
            self._lap_directed_progress_m = 0.0
            self._lap_start_s = now_s
            self.current_lap_time_s = 0.0
            return

        if self._lap_start_s is None:
            self._lap_start_s = now_s

        phase_m = (projected_s_m - self._seam_s_m) % self.track_length_m
        raw_delta_m = phase_m - self._previous_phase_m
        crossed_forward_seam = raw_delta_m < -0.5 * self.track_length_m
        crossed_reverse_seam = raw_delta_m > 0.5 * self.track_length_m
        if crossed_forward_seam:
            directed_delta_m = raw_delta_m + self.track_length_m
        elif crossed_reverse_seam:
            directed_delta_m = raw_delta_m - self.track_length_m
        else:
            directed_delta_m = raw_delta_m

        maximum_step_m = self.maximum_step_fraction * self.track_length_m
        if crossed_reverse_seam or abs(directed_delta_m) > maximum_step_m:
            self.rejected_progress_jump_count += 1
            if crossed_reverse_seam and abs(directed_delta_m) <= maximum_step_m:
                self._signed_run_progress_m += directed_delta_m
                self.progress_m = max(0.0, self._signed_run_progress_m)
            self._previous_phase_m = phase_m
            self._lap_directed_progress_m = 0.0
            self._lap_start_s = now_s
            self.current_lap_time_s = 0.0
            return

        self._previous_phase_m = phase_m
        self._signed_run_progress_m += directed_delta_m
        self.progress_m = max(0.0, self._signed_run_progress_m)
        self._lap_directed_progress_m = max(
            0.0,
            self._lap_directed_progress_m + directed_delta_m,
        )

        minimum_lap_m = self.minimum_lap_fraction * self.track_length_m
        if crossed_forward_seam:
            if self._lap_directed_progress_m >= minimum_lap_m:
                self.lap_count += 1
                self.last_lap_time_s = max(0.0, now_s - self._lap_start_s)
            self._lap_start_s = now_s
            self._lap_directed_progress_m = phase_m

        self._update_lap_time(now_s)

    def _project(self, x_m: float, y_m: float) -> float:
        point = np.array([x_m, y_m], dtype=np.float64)
        offsets = point - self._segment_starts
        fractions = np.sum(offsets * self._segment_vectors, axis=1) / self._segment_length_squared
        fractions = np.clip(fractions, 0.0, 1.0)
        projections = self._segment_starts + fractions[:, None] * self._segment_vectors
        distances_squared = np.sum((point - projections) ** 2, axis=1)
        segment_index = int(np.argmin(distances_squared))
        return float(
            self._segment_start_s[segment_index]
            + fractions[segment_index] * self._segment_lengths[segment_index]
        )

    def _update_lap_time(self, now_s: float) -> None:
        if self._lap_start_s is None:
            self.current_lap_time_s = 0.0
        else:
            self.current_lap_time_s = max(0.0, now_s - self._lap_start_s)


def _wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))
