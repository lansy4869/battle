#!/usr/bin/env python3
"""Reproducible F1TENTH Gym comparison for the three mapless controllers.

The benchmark deliberately executes the original battle_fast2 callback from
its source file, loads the pre-joint Slash-MARC implementation from a frozen
git revision, and imports the current joint worktree implementation normally.
No ROS graph or vehicle device is started.
"""

import argparse
import contextlib
import csv
import dataclasses
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import types
import warnings

import numpy as np
import yaml


WORKSPACE = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = (
    WORKSPACE / "src/slash_navigation/roboracer_china_2025"
)
MODULE_ROOT = PACKAGE_ROOT / "roboracer_china_2025/mapless_reactive"
CONFIG_PATH = PACKAGE_ROOT / "config/mapless_reactive.yaml"
BATTLE_PATH = Path("/home/jetson/Downloads/battle_fast2_node.py")
F110_ROOT = Path("/home/jetson/f1tenth_gym")
F110_PYTHON = F110_ROOT / "gym"
EXAMPLE_MAP_STEM = F110_ROOT / "examples/example_map"
EXAMPLE_WAYPOINT_PATH = F110_ROOT / "examples/example_waypoints.csv"
SPIELBERG_MAP_STEM = Path(
    "/home/jetson/Raceline-Optimization/maps/Spielberg_map"
)
SPIELBERG_REFERENCE_PATH = Path(
    "/home/jetson/SpaceRacing_win0711_hw/generated/spielberg/Spielberg_reftrack.csv"
)
MCO_MAP_STEM = Path("/home/jetson/f1tenth_drl/maps/mco")
MCO_REFERENCE_PATH = Path("/home/jetson/f1tenth_drl/maps/mco_centerline.csv")

PHYSICS_DT = 0.01
CONTROL_DT = 0.10
CONTROL_REPEAT = int(round(CONTROL_DT / PHYSICS_DT))
LIDAR_FOV = 4.7
LIDAR_RANGE_MIN = 0.01
LIDAR_RANGE_MAX = 30.0
SEQUENTIAL_REV = "e02768c147b65a3b9c74176b4a72e81f06dfdc7a"


def sha256_path(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def percentile(values, q):
    if not values:
        return float("nan")
    return float(np.percentile(np.asarray(values, dtype=np.float64), q))


def finite_mean(values):
    if not values:
        return float("nan")
    values = np.asarray(values, dtype=np.float64)
    finite = values[np.isfinite(values)]
    return float(np.mean(finite)) if finite.size else float("nan")


def finite_min(values):
    values = np.asarray(list(values), dtype=np.float64)
    finite = values[np.isfinite(values)]
    return float(np.min(finite)) if finite.size else float("nan")


class _NullWriter:
    def write(self, text):
        return len(text)

    def flush(self):
        return None


class _Logger:
    def info(self, *args, **kwargs):
        return None

    def warn(self, *args, **kwargs):
        return None

    warning = warn

    def error(self, *args, **kwargs):
        return None


class _Stamp:
    def to_msg(self):
        return types.SimpleNamespace(sec=0, nanosec=0)


class _Clock:
    def now(self):
        return _Stamp()


class _CapturePublisher:
    def __init__(self):
        self.last_message = None

    def publish(self, message):
        self.last_message = message


class _Node:
    def __init__(self, name):
        self.node_name = name
        self._parameters = {}

    def declare_parameter(self, name, default):
        self._parameters[name] = default
        return types.SimpleNamespace(value=default)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._parameters[name])

    def create_subscription(self, *args, **kwargs):
        return types.SimpleNamespace()

    def create_publisher(self, *args, **kwargs):
        return _CapturePublisher()

    def get_logger(self):
        return _Logger()

    def get_clock(self):
        return _Clock()


class _Header:
    def __init__(self):
        self.frame_id = ""
        self.stamp = types.SimpleNamespace(sec=0, nanosec=0)


class _LaserScan:
    def __init__(self):
        self.header = _Header()
        self.angle_min = 0.0
        self.angle_max = 0.0
        self.angle_increment = 0.0
        self.range_min = 0.0
        self.range_max = 0.0
        self.ranges = []
        self.intensities = []


class _AckermannDriveStamped:
    def __init__(self):
        self.header = _Header()
        self.drive = types.SimpleNamespace(
            steering_angle=0.0, speed=0.0, acceleration=0.0, jerk=0.0
        )


class _Marker:
    ARROW = 0
    ADD = 0

    def __init__(self):
        self.header = _Header()
        self.ns = ""
        self.id = 0
        self.type = 0
        self.action = 0
        self.points = []
        self.scale = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.color = types.SimpleNamespace(r=0.0, g=0.0, b=0.0, a=0.0)
        self.lifetime = None


class _Point:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _Duration:
    def __init__(self, sec=0, nanosec=0):
        self.sec = sec
        self.nanosec = nanosec


class _QoSProfile:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


def _install_ros_stubs():
    """Install only the message/Node surface used by battle_fast2."""
    modules = {
        "rclpy": types.ModuleType("rclpy"),
        "rclpy.node": types.ModuleType("rclpy.node"),
        "rclpy.qos": types.ModuleType("rclpy.qos"),
        "sensor_msgs": types.ModuleType("sensor_msgs"),
        "sensor_msgs.msg": types.ModuleType("sensor_msgs.msg"),
        "ackermann_msgs": types.ModuleType("ackermann_msgs"),
        "ackermann_msgs.msg": types.ModuleType("ackermann_msgs.msg"),
        "visualization_msgs": types.ModuleType("visualization_msgs"),
        "visualization_msgs.msg": types.ModuleType("visualization_msgs.msg"),
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": types.ModuleType("geometry_msgs.msg"),
        "builtin_interfaces": types.ModuleType("builtin_interfaces"),
        "builtin_interfaces.msg": types.ModuleType("builtin_interfaces.msg"),
    }
    modules["rclpy.node"].Node = _Node
    modules["rclpy.qos"].QoSProfile = _QoSProfile
    modules["rclpy.qos"].QoSReliabilityPolicy = types.SimpleNamespace(
        BEST_EFFORT=1
    )
    modules["rclpy.qos"].QoSHistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    modules["sensor_msgs.msg"].LaserScan = _LaserScan
    modules["ackermann_msgs.msg"].AckermannDriveStamped = (
        _AckermannDriveStamped
    )
    modules["visualization_msgs.msg"].Marker = _Marker
    modules["geometry_msgs.msg"].Point = _Point
    modules["builtin_interfaces.msg"].Duration = _Duration
    modules["rclpy"].init = lambda *args, **kwargs: None
    modules["rclpy"].spin = lambda *args, **kwargs: None
    modules["rclpy"].shutdown = lambda *args, **kwargs: None
    for name, module in modules.items():
        sys.modules[name] = module


def load_battle_class():
    _install_ros_stubs()
    spec = importlib.util.spec_from_file_location(
        "battle_fast2_frozen", str(BATTLE_PATH)
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.BattleVehicleNode


def git_output(*args):
    return subprocess.check_output(
        ["git"] + list(args), cwd=str(WORKSPACE), text=True
    ).strip()


def load_head_sequential_package():
    """Load the frozen pre-joint implementation without touching files."""
    package_name = "slash_marc_sequential_frozen"
    package = types.ModuleType(package_name)
    package.__path__ = []
    package.__package__ = package_name
    sys.modules[package_name] = package
    relative_root = (
        "src/slash_navigation/roboracer_china_2025/"
        "roboracer_china_2025/mapless_reactive"
    )
    names = [
        "scan_model",
        "disparity",
        "corridor",
        "curvature_lattice",
        "speed_policy",
        "planner",
    ]
    sources = {}
    for name in names:
        repository_path = "%s/%s.py" % (relative_root, name)
        source = git_output(
            "show", "%s:%s" % (SEQUENTIAL_REV, repository_path)
        )
        sources[name] = source
        full_name = "%s.%s" % (package_name, name)
        module = types.ModuleType(full_name)
        module.__file__ = "git://%s/%s" % (SEQUENTIAL_REV, repository_path)
        module.__package__ = package_name
        sys.modules[full_name] = module
        setattr(package, name, module)
        exec(compile(source, module.__file__, "exec"), module.__dict__)
    digest = hashlib.sha256()
    for name in names:
        digest.update(name.encode("utf-8"))
        digest.update(sources[name].encode("utf-8"))
    return sys.modules["%s.planner" % package_name], digest.hexdigest()


def load_current_planner_module():
    sys.path.insert(0, str(PACKAGE_ROOT))
    from roboracer_china_2025.mapless_reactive import planner

    return planner


def deployed_parameters():
    with CONFIG_PATH.open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    return document["mapless_reactive_node"]["ros__parameters"]


def planner_config(module, parameters):
    names = {field.name for field in dataclasses.fields(module.PlannerConfig)}
    return module.PlannerConfig(
        **{name: parameters[name] for name in names if name in parameters}
    )


def parameter_overrides(items, allowed_names):
    """Parse repeatable KEY=YAML_VALUE planner overrides for tuning runs."""
    overrides = {}
    for item in items:
        if "=" not in item:
            raise SystemExit("planner override must be KEY=VALUE: %s" % item)
        name, raw_value = item.split("=", 1)
        name = name.strip()
        if name not in allowed_names:
            raise SystemExit("unknown joint planner parameter: %s" % name)
        value = yaml.safe_load(raw_value)
        if isinstance(value, (dict, list)) or value is None:
            raise SystemExit("joint planner override must be a scalar: %s" % item)
        overrides[name] = value
    return overrides


class BattleController:
    name = "battle_fast2"

    def __init__(self, node_class):
        self.node_class = node_class
        self.node = None

    def reset(self):
        with contextlib.redirect_stdout(_NullWriter()), contextlib.redirect_stderr(
            _NullWriter()
        ):
            self.node = self.node_class()

    def step(self, scan, speed, yaw_rate, elapsed):
        message = _LaserScan()
        message.header.frame_id = "laser"
        message.angle_min = -LIDAR_FOV / 2.0
        message.angle_increment = LIDAR_FOV / float(len(scan) - 1)
        message.angle_max = message.angle_min + message.angle_increment * (
            len(scan) - 1
        )
        message.range_min = LIDAR_RANGE_MIN
        message.range_max = LIDAR_RANGE_MAX
        message.ranges = np.asarray(scan, dtype=np.float64).tolist()
        # F1TENTH Gym has no intensity model; an empty field is the faithful
        # representation and leaves the unsupported dynamic-object path off.
        message.intensities = []
        self.node.drive_pub.last_message = None
        with contextlib.redirect_stdout(_NullWriter()), contextlib.redirect_stderr(
            _NullWriter()
        ):
            self.node.middle_line_callback(message)
        output = self.node.drive_pub.last_message
        if output is None:
            raise RuntimeError("battle_fast2 callback published no drive command")
        return {
            "steering": float(output.drive.steering_angle),
            "speed": float(output.drive.speed),
            "mode": "heuristic",
            "reason": "ok",
        }


class SlashController:
    def __init__(self, name, module, parameters):
        self.name = name
        self.module = module
        self.config = planner_config(module, parameters)
        self.planner = None

    def reset(self):
        self.planner = self.module.MaplessReactivePlanner(self.config)
        try:
            self.planner.reset(steering=0.0)
        except TypeError:
            self.planner.reset()

    def step(self, scan, speed, yaw_rate, elapsed):
        result = self.planner.plan(
            scan,
            -LIDAR_FOV / 2.0,
            LIDAR_FOV / float(len(scan) - 1),
            LIDAR_RANGE_MIN,
            LIDAR_RANGE_MAX,
            measured_speed=float(speed),
            dt=CONTROL_DT,
            cautious=elapsed < 1.0,
            yaw_rate=float(yaw_rate),
        )
        return {
            "steering": float(result.steering),
            "speed": float(result.speed),
            "mode": str(result.mode),
            "reason": str(result.reason),
            # The frozen pre-joint PlanResult predates these joint-search
            # diagnostics.  Keep the command-compatible baseline runnable and
            # represent unavailable diagnostics explicitly as NaN.
            "speed_limit": float(getattr(
                result, "speed_limit", math.nan)),
            "free_distance": float(result.free_distance),
            "clearance": float(result.clearance),
            "joint_score": float(getattr(
                result, "joint_score", math.nan)),
            "heading_hint": float(result.heading_hint),
            "corridor_confidence": float(result.corridor_confidence),
            "corridor_heading": float(getattr(
                result, "corridor_heading", math.nan)),
            "gap_heading": float(getattr(
                result, "gap_heading", math.nan)),
            "single_boundary": bool(getattr(
                result, "single_boundary", False)),
            "cue_arbitration": str(getattr(
                result, "cue_arbitration", "none")),
            "yaw_damping_active": bool(getattr(
                result, "yaw_damping_active", False)),
            "fast_cap_active": bool(getattr(
                result, "fast_cap_active", False)),
        }

    def sync_applied(self, steering, speed):
        if hasattr(self.planner, "sync_command"):
            self.planner.sync_command(float(steering), float(speed))


class TrackReference:
    def __init__(self, path, reference_format):
        self.path = Path(path)
        if reference_format == "example_waypoints":
            data = np.loadtxt(str(path), delimiter=";", skiprows=3)
            # The last row duplicates the first row.
            self.s = data[:-1, 0]
            self.xy = data[:-1, 1:3]
            self.length = float(data[-1, 0])
        elif reference_format == "xy_csv":
            data = np.loadtxt(str(path), delimiter=",", comments="#")
            xy = np.asarray(data[:, :2], dtype=np.float64)
            if np.linalg.norm(xy[-1] - xy[0]) < 1.0e-6:
                xy = xy[:-1]
            segment_lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            self.xy = xy
            self.s = np.r_[0.0, np.cumsum(segment_lengths)]
            self.length = float(
                self.s[-1] + np.linalg.norm(self.xy[-1] - self.xy[0])
            )
        else:
            raise ValueError("unknown reference format: %s" % reference_format)

    def tangent(self, index):
        count = len(self.xy)
        before = self.xy[(index - 1) % count]
        after = self.xy[(index + 1) % count]
        delta = after - before
        return math.atan2(float(delta[1]), float(delta[0]))

    def pose_at_fraction(self, fraction):
        index = int(round(float(fraction) * len(self.xy))) % len(self.xy)
        return np.array(
            [self.xy[index, 0], self.xy[index, 1], self.tangent(index)],
            dtype=np.float64,
        )

    def nearest(self, x, y):
        delta = self.xy - np.array([x, y], dtype=np.float64)
        squared = np.einsum("ij,ij->i", delta, delta)
        index = int(np.argmin(squared))
        return index, math.sqrt(float(squared[index]))


class ProgressAccumulator:
    def __init__(self, reference, x, y):
        self.reference = reference
        self.previous_index, initial_error = reference.nearest(x, y)
        self.progress = 0.0
        self.forward_wrap_count = 0
        self.reverse_wrap_count = 0
        self.cross_track = [initial_error]

    def update(self, x, y):
        index, error = self.reference.nearest(x, y)
        delta = float(
            self.reference.s[index] - self.reference.s[self.previous_index]
        )
        if delta > self.reference.length / 2.0:
            delta -= self.reference.length
            self.reverse_wrap_count += 1
        elif delta < -self.reference.length / 2.0:
            delta += self.reference.length
            self.forward_wrap_count += 1
        self.progress += delta
        self.previous_index = index
        self.cross_track.append(error)
        return self.progress, error

    def full_lap_complete(self, minimum_progress_fraction=0.90):
        """Require a forward start-line wrap after substantial net progress."""
        return (
            self.forward_wrap_count >= 1 and
            self.progress >= minimum_progress_fraction * self.reference.length
        )


def vehicle_parameters():
    # Shared plant: deployment wheelbase/footprint/steering and the installed
    # throttle smoother's 2.5 m/s^2 acceleration limit.
    return {
        "mu": 1.0489,
        "C_Sf": 4.718,
        "C_Sr": 5.4562,
        "lf": 0.12,
        "lr": 0.13,
        "h": 0.074,
        "m": 3.74,
        "I": 0.04712,
        "s_min": -0.35,
        "s_max": 0.40,
        "sv_min": -3.2,
        "sv_max": 3.2,
        "v_switch": 7.319,
        "a_max": 2.5,
        # Gym's built-in desired-speed PID divides by -v_min in its zero-speed
        # branch. Applied commands remain clipped to non-negative values.
        "v_min": -1.0,
        "v_max": 3.0,
        "width": 0.36,
        "length": 0.56,
    }


def make_environment(seed, map_stem):
    os.environ.setdefault("NUMBA_CACHE_DIR", "/tmp/slash_marc_numba_cache")
    os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
    Path(os.environ["NUMBA_CACHE_DIR"]).mkdir(parents=True, exist_ok=True)
    if str(F110_PYTHON) not in sys.path:
        sys.path.insert(0, str(F110_PYTHON))
    import gym
    import f110_gym  # noqa: F401
    from f110_gym.envs.base_classes import Integrator

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return gym.make(
            "f110_gym:f110-v0",
            map=str(map_stem),
            map_ext=".png",
            num_agents=1,
            seed=int(seed),
            timestep=PHYSICS_DT,
            integrator=Integrator.RK4,
            lidar_dist=0.27,
            params=vehicle_parameters(),
        )


def scenario_poses(reference, scenario_set, track_name):
    if scenario_set == "lap":
        return [("full_lap", reference.pose_at_fraction(0.0))]
    if scenario_set == "smoke":
        if track_name == "example":
            pose = np.array([0.7, 0.0, 1.37079632679])
        else:
            pose = reference.pose_at_fraction(0.0)
        return [("official_start", pose)]
    if scenario_set == "segments":
        return [
            ("segment_0", reference.pose_at_fraction(0.0)),
            ("segment_1", reference.pose_at_fraction(1.0 / 3.0)),
            ("segment_2", reference.pose_at_fraction(2.0 / 3.0)),
        ]
    raise ValueError("unknown scenario set: %s" % scenario_set)


def min_front_range(scan):
    angles = np.linspace(-LIDAR_FOV / 2.0, LIDAR_FOV / 2.0, len(scan))
    front = np.asarray(scan, dtype=np.float64)[np.abs(angles) <= math.pi / 2.0]
    finite = front[np.isfinite(front)]
    return float(np.min(finite)) if finite.size else float("nan")


def laser_scan_contract(gym_scan):
    """Convert Gym's noisy max-range sentinel to ROS no-return semantics."""
    scan = np.asarray(gym_scan, dtype=np.float64).copy()
    scan[scan > LIDAR_RANGE_MAX] = np.inf
    return scan


def run_episode(
    controller,
    reference,
    scenario_name,
    start_pose,
    seed,
    duration,
    battle_speed_cap,
    map_stem,
    stop_on_lap=False,
):
    environment = make_environment(seed, map_stem)
    controller.reset()
    obs, _, _, _ = environment.reset(np.asarray([start_pose]))
    progress = ProgressAccumulator(
        reference, float(obs["poses_x"][0]), float(obs["poses_y"][0])
    )

    elapsed = 0.0
    collision = bool(obs["collisions"][0])
    # Gym's start-line toggle can declare a lap when a controller crosses the
    # arbitrary episode start line backwards.  Lap tests therefore require a
    # positive reference-line wrap after at least 90% net forward progress.
    lap_complete = False
    error = ""
    travel_distance = 0.0
    previous_xy = np.array(
        [obs["poses_x"][0], obs["poses_y"][0]], dtype=np.float64
    )
    speeds = []
    yaw_rates = []
    raw_speeds = []
    applied_speeds = []
    raw_steering = []
    applied_steering = []
    front_ranges = []
    cross_tracks = []
    plan_times_ms = []
    reasons = {}
    modes = {}
    traces = []

    while (elapsed < duration - 1.0e-9 and not collision and
           not lap_complete):
        current_progress, cross_track = progress.update(
            float(obs["poses_x"][0]), float(obs["poses_y"][0])
        )
        if stop_on_lap and progress.full_lap_complete():
            lap_complete = True
            cross_tracks.append(cross_track)
            break

        scan = laser_scan_contract(obs["scans"][0])
        measured_speed = float(obs["linear_vels_x"][0])
        yaw_rate = float(obs["ang_vels_z"][0])
        started = time.perf_counter()
        try:
            command = controller.step(
                scan, measured_speed, yaw_rate, elapsed
            )
        except Exception as exception:  # Preserve baseline failures as data.
            error = "%s: %s" % (type(exception).__name__, exception)
            break
        plan_times_ms.append((time.perf_counter() - started) * 1000.0)

        raw_delta = float(command["steering"])
        raw_speed = float(command["speed"])
        if not math.isfinite(raw_delta) or not math.isfinite(raw_speed):
            error = "non-finite controller command"
            break
        applied_delta = float(np.clip(raw_delta, -0.35, 0.40))
        speed_limit = 3.0
        if controller.name == "battle_fast2" and battle_speed_cap is not None:
            speed_limit = float(battle_speed_cap)
        applied_speed = float(np.clip(raw_speed, 0.0, speed_limit))
        if hasattr(controller, "sync_applied"):
            controller.sync_applied(applied_delta, applied_speed)

        reason = command["reason"]
        mode = command["mode"]
        reasons[reason] = reasons.get(reason, 0) + 1
        modes[mode] = modes.get(mode, 0) + 1
        front_range = min_front_range(scan)
        traces.append(
            {
                "controller": controller.name,
                "scenario": scenario_name,
                "seed": int(seed),
                "time_s": elapsed,
                "x_m": float(obs["poses_x"][0]),
                "y_m": float(obs["poses_y"][0]),
                "yaw_rad": float(obs["poses_theta"][0]),
                "measured_speed_mps": measured_speed,
                "yaw_rate_radps": yaw_rate,
                "raw_steering_rad": raw_delta,
                "raw_speed_mps": raw_speed,
                "applied_steering_rad": applied_delta,
                "applied_speed_mps": applied_speed,
                "front_range_m": front_range,
                "progress_m": current_progress,
                "cross_track_m": cross_track,
                "plan_time_ms": plan_times_ms[-1],
                "speed_limit_mps": float(command.get("speed_limit", math.nan)),
                "free_distance_m": float(command.get("free_distance", math.nan)),
                "clearance_m": float(command.get("clearance", math.nan)),
                "joint_score": float(command.get("joint_score", math.nan)),
                "heading_hint_rad": float(command.get("heading_hint", math.nan)),
                "corridor_confidence": float(
                    command.get("corridor_confidence", math.nan)),
                "corridor_heading_rad": float(
                    command.get("corridor_heading", math.nan)),
                "gap_heading_rad": float(
                    command.get("gap_heading", math.nan)),
                "single_boundary": bool(
                    command.get("single_boundary", False)),
                "cue_arbitration": str(
                    command.get("cue_arbitration", "none")),
                "yaw_damping_active": bool(
                    command.get("yaw_damping_active", False)),
                "fast_cap_active": bool(
                    command.get("fast_cap_active", False)),
                "mode": mode,
                "reason": reason,
            }
        )
        speeds.append(measured_speed)
        yaw_rates.append(yaw_rate)
        raw_speeds.append(raw_speed)
        applied_speeds.append(applied_speed)
        raw_steering.append(raw_delta)
        applied_steering.append(applied_delta)
        front_ranges.append(front_range)
        cross_tracks.append(cross_track)

        for _ in range(CONTROL_REPEAT):
            obs, _, _, _ = environment.step(
                np.array([[applied_delta, applied_speed]], dtype=np.float64)
            )
            elapsed += PHYSICS_DT
            current_xy = np.array(
                [obs["poses_x"][0], obs["poses_y"][0]], dtype=np.float64
            )
            travel_distance += float(np.linalg.norm(current_xy - previous_xy))
            previous_xy = current_xy
            collision = bool(obs["collisions"][0])
            if stop_on_lap:
                progress.update(float(current_xy[0]), float(current_xy[1]))
                lap_complete = progress.full_lap_complete()
            if (collision or lap_complete or
                    elapsed >= duration - 1.0e-9):
                break

    # Capture the final pose in progress and cross-track statistics.
    final_progress, final_cross_track = progress.update(
        float(obs["poses_x"][0]), float(obs["poses_y"][0])
    )
    lap_complete = (
        progress.full_lap_complete() and not collision and not error
    )
    cross_tracks.append(final_cross_track)
    if hasattr(environment, "close"):
        environment.close()

    steering_tv = float(np.sum(np.abs(np.diff(applied_steering))))
    moving_denominator = max(len(applied_speeds), 1)
    horizon_complete = (
        not collision and not error and elapsed >= duration - PHYSICS_DT
    )
    if error:
        termination_reason = "controller_error"
    elif collision:
        termination_reason = "collision"
    elif lap_complete:
        termination_reason = "lap_complete"
    elif horizon_complete:
        termination_reason = "time_limit"
    else:
        termination_reason = "incomplete"
    episode = {
        "controller": controller.name,
        "scenario": scenario_name,
        "seed": int(seed),
        "battle_speed_cap_mps": (
            None if battle_speed_cap is None else float(battle_speed_cap)
        ),
        "duration_limit_s": float(duration),
        "sim_time_s": float(elapsed),
        "collision": collision,
        "lap_complete": lap_complete,
        "horizon_complete": horizon_complete,
        "episode_complete": (
            lap_complete if stop_on_lap else horizon_complete
        ),
        "termination_reason": termination_reason,
        "forward_wrap_count": progress.forward_wrap_count,
        "reverse_wrap_count": progress.reverse_wrap_count,
        "error": error,
        "progress_m": float(final_progress),
        "progress_track_percent": 100.0 * float(final_progress) / reference.length,
        "travel_distance_m": float(travel_distance),
        "mean_measured_speed_mps": finite_mean(speeds),
        "max_measured_speed_mps": max(speeds) if speeds else float("nan"),
        "mean_raw_speed_mps": finite_mean(raw_speeds),
        "max_raw_speed_mps": max(raw_speeds) if raw_speeds else float("nan"),
        "mean_applied_speed_mps": finite_mean(applied_speeds),
        "speed_clip_fraction": (
            sum(abs(a - r) > 1.0e-9 for a, r in zip(applied_speeds, raw_speeds))
            / float(moving_denominator)
        ),
        "steering_clip_fraction": (
            sum(
                abs(a - r) > 1.0e-9
                for a, r in zip(applied_steering, raw_steering)
            )
            / float(moving_denominator)
        ),
        "stop_command_fraction": (
            sum(speed < 0.05 for speed in applied_speeds)
            / float(moving_denominator)
        ),
        "mean_abs_steering_rad": finite_mean(
            [abs(value) for value in applied_steering]
        ),
        "steering_total_variation_rad": steering_tv,
        "steering_tv_rad_per_s": steering_tv / max(elapsed, PHYSICS_DT),
        "mean_abs_lateral_accel_mps2": finite_mean(
            [abs(v * w) for v, w in zip(speeds, yaw_rates)]
        ),
        "min_front_range_m": min(front_ranges) if front_ranges else float("nan"),
        "mean_cross_track_m": finite_mean(cross_tracks),
        "p95_cross_track_m": percentile(cross_tracks, 95),
        "mean_plan_time_ms": finite_mean(plan_times_ms),
        "p95_plan_time_ms": percentile(plan_times_ms, 95),
        "max_plan_time_ms": max(plan_times_ms) if plan_times_ms else float("nan"),
        "reason_counts": reasons,
        "mode_counts": modes,
    }
    return episode, traces


def aggregate(episodes):
    output = []
    names = sorted({episode["controller"] for episode in episodes})
    for name in names:
        group = [episode for episode in episodes if episode["controller"] == name]
        count = len(group)
        output.append(
            {
                "controller": name,
                "episodes": count,
                "collision_rate": sum(item["collision"] for item in group)
                / float(count),
                "horizon_completion_rate": sum(
                    item["horizon_complete"] for item in group
                )
                / float(count),
                "lap_completion_rate": sum(
                    item["lap_complete"] for item in group
                )
                / float(count),
                "episode_completion_rate": sum(
                    item["episode_complete"] for item in group
                )
                / float(count),
                "mean_lap_time_s": finite_mean([
                    item["sim_time_s"] for item in group
                    if item["lap_complete"]
                ]),
                "error_rate": sum(bool(item["error"]) for item in group)
                / float(count),
                "mean_progress_m": finite_mean(
                    [item["progress_m"] for item in group]
                ),
                "mean_travel_distance_m": finite_mean(
                    [item["travel_distance_m"] for item in group]
                ),
                "mean_speed_mps": finite_mean(
                    [item["mean_measured_speed_mps"] for item in group]
                ),
                "mean_cross_track_m": finite_mean(
                    [item["mean_cross_track_m"] for item in group]
                ),
                "worst_min_front_range_m": finite_min(
                    item["min_front_range_m"]
                    for item in group
                ),
                "mean_steering_tv_rad_per_s": finite_mean(
                    [item["steering_tv_rad_per_s"] for item in group]
                ),
                "mean_plan_time_ms": finite_mean(
                    [item["mean_plan_time_ms"] for item in group]
                ),
                "mean_p95_plan_time_ms": finite_mean(
                    [item["p95_plan_time_ms"] for item in group]
                ),
                "mean_stop_command_fraction": finite_mean(
                    [item["stop_command_fraction"] for item in group]
                ),
            }
        )
    return output


def json_safe(value):
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_safe(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, np.generic):
        return value.item()
    return value


def write_csv(path, rows):
    if not rows:
        return
    keys = list(rows[0].keys())
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            encoded = {}
            for key, value in row.items():
                if isinstance(value, (dict, list)):
                    encoded[key] = json.dumps(value, ensure_ascii=False, sort_keys=True)
                else:
                    encoded[key] = value
            writer.writerow(encoded)


def fmt(value, digits=3):
    if value is None or not math.isfinite(float(value)):
        return "N/A"
    return ("%%.%df" % digits) % float(value)


def write_report(path, metadata, aggregates, episodes):
    if metadata["battle_speed_cap_mps"] is None:
        envelope_text = "Battle 使用原生速度指令（仅受公共车辆 3.0 m/s 物理上限约束）。"
    else:
        envelope_text = (
            "主对照对 Battle 施加与 Slash 相同的 %.2f m/s 执行上限；"
            "原始指令仍单独记录。" % metadata["battle_speed_cap_mps"]
        )
    lap_mode = bool(metadata.get("stop_on_lap", False))
    completion_label = "完整圈率" if lap_mode else "完成时域率"
    time_label = "平均完赛时间 s" if lap_mode else "平均仿真时间 s"
    lines = [
        "# 三算法 F1TENTH Gym 对照结果",
        "",
        "本报告由 `simulation/run_three_way_benchmark.py` 自动生成。主对照仅运行规划器核心；没有启动 ROS 图、底盘或硬件。",
        "",
        "## 实验口径",
        "",
        "- 地图：F1TENTH Gym `{}` 闭环赛道；物理步长 0.01 s，控制周期 0.10 s。".format(metadata["track"]),
        "- 相同车辆：轴距 0.25 m、车宽 0.36 m、转角 [-0.35, 0.40] rad、转向速率 3.2 rad/s、最大加速度 2.5 m/s²。",
        "- LiDAR：1080 束、4.7 rad 视场、前置 0.27 m；Gym 超量程哨兵统一转为 ROS `+Inf` 无回波。",
        "- %s" % envelope_text,
        "- `battle_fast2` 直接执行冻结原文件回调；空强度数组表示 Gym 不建模反射强度。",
        "- `Slash-MARC` 从固定提交 `%s` 加载部署前的顺序“先选转向、后定速度”版本。" % metadata["sequential_revision"][:12],
        "- `Slash-MARC-Joint` 使用当前工作区二维 `(steering, speed)` 联合搜索版本。",
        "- ROS arm/freshness/watchdog 运行时安全链不属于本次赛道规划性能测试。",
        "- %s" % (
            "完整圈要求参考线净进度至少达到 90%，并发生一次正向起点 wrap；Gym `done` 不作为终止依据。"
            if lap_mode else
            "固定时域实验不因 Gym `done` 提前终止。"
        ),
        "",
        "## 聚合结果",
        "",
        "| 控制器 | 回合 | 碰撞率 | {} | {} | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 转向 TV rad/s | 规划均值 ms | 规划 P95 ms |".format(
            completion_label, time_label),
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for item in aggregates:
        lines.append(
            "| {controller} | {episodes} | {collision} | {complete} | {time} | {progress} | {speed} | {cross} | {front} | {tv} | {plan} | {p95} |".format(
                controller=item["controller"],
                episodes=item["episodes"],
                collision=fmt(100.0 * item["collision_rate"], 1) + "%",
                complete=fmt(100.0 * item["episode_completion_rate"], 1)
                + "%",
                time=fmt(
                    item["mean_lap_time_s"] if lap_mode else
                    finite_mean([
                        episode["sim_time_s"] for episode in episodes
                        if episode["controller"] == item["controller"]
                    ])
                ),
                progress=fmt(item["mean_progress_m"]),
                speed=fmt(item["mean_speed_mps"]),
                cross=fmt(item["mean_cross_track_m"]),
                front=fmt(item["worst_min_front_range_m"]),
                tv=fmt(item["mean_steering_tv_rad_per_s"]),
                plan=fmt(item["mean_plan_time_ms"]),
                p95=fmt(item["mean_p95_plan_time_ms"]),
            )
        )
    lines.extend(
        [
            "",
            "## 单回合结果",
            "",
            "| 控制器 | 场景 | seed | 碰撞 | 完整圈 | 终止原因 | 时间 s | 进度 m | 行驶距离 m | 均速 m/s | 横向误差 m | 原始最高指令 m/s | 速度截断率 |",
            "|---|---|---:|:---:|:---:|---|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for item in episodes:
        lines.append(
            "| {controller} | {scenario} | {seed} | {collision} | {lap} | {termination} | {time} | {progress} | {distance} | {speed} | {cross} | {raw} | {clip} |".format(
                controller=item["controller"],
                scenario=item["scenario"],
                seed=item["seed"],
                collision="是" if item["collision"] else "否",
                lap="是" if item["lap_complete"] else "否",
                termination=item["termination_reason"],
                time=fmt(item["sim_time_s"]),
                progress=fmt(item["progress_m"]),
                distance=fmt(item["travel_distance_m"]),
                speed=fmt(item["mean_measured_speed_mps"]),
                cross=fmt(item["mean_cross_track_m"]),
                raw=fmt(item["max_raw_speed_mps"]),
                clip=fmt(100.0 * item["speed_clip_fraction"], 1) + "%",
            )
        )
    lines.extend(
        [
            "",
            "## 可复现标识",
            "",
            "```json",
            json.dumps(metadata, ensure_ascii=False, indent=2, sort_keys=True),
            "```",
            "",
            "详细逐回合数据见 `episodes.csv`，10 Hz 轨迹见 `traces.csv`，完整机器可读结果见 `results.json`。",
        ]
    )
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--track", choices=("example", "spielberg", "mco"),
        default="example"
    )
    parser.add_argument(
        "--scenario-set", choices=("smoke", "segments", "lap"),
        default="segments"
    )
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--seeds", default="11,29,47")
    parser.add_argument(
        "--controllers", default="battle_fast2,slash_marc,slash_marc_joint"
    )
    parser.add_argument(
        "--joint-parameter", action="append", default=[], metavar="KEY=VALUE",
        help="Override one current Joint PlannerConfig field; repeat as needed.",
    )
    parser.add_argument(
        "--battle-speed-cap",
        default="1.2",
        help="Common applied cap in m/s; use 'native' for the original command.",
    )
    parser.add_argument(
        "--output-dir", default=str(WORKSPACE / "simulation/results/latest")
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.duration <= 0.0:
        raise SystemExit("--duration must be positive")
    seeds = [int(value.strip()) for value in args.seeds.split(",") if value.strip()]
    selected = [value.strip() for value in args.controllers.split(",")]
    battle_speed_cap = (
        None
        if args.battle_speed_cap.lower() == "native"
        else float(args.battle_speed_cap)
    )
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    if args.track == "example":
        map_stem = EXAMPLE_MAP_STEM
        reference_path = EXAMPLE_WAYPOINT_PATH
        reference_format = "example_waypoints"
    elif args.track == "spielberg":
        map_stem = SPIELBERG_MAP_STEM
        reference_path = SPIELBERG_REFERENCE_PATH
        reference_format = "xy_csv"
    else:
        map_stem = MCO_MAP_STEM
        reference_path = MCO_REFERENCE_PATH
        reference_format = "xy_csv"

    parameters = deployed_parameters()
    sequential_module, sequential_digest = load_head_sequential_package()
    current_module = load_current_planner_module()
    current_fields = {
        field.name for field in dataclasses.fields(current_module.PlannerConfig)
    }
    joint_overrides = parameter_overrides(
        args.joint_parameter, current_fields)
    joint_parameters = dict(parameters)
    joint_parameters.update(joint_overrides)
    battle_class = load_battle_class()
    available = {
        "battle_fast2": BattleController(battle_class),
        "slash_marc": SlashController(
            "slash_marc", sequential_module, parameters
        ),
        "slash_marc_joint": SlashController(
            "slash_marc_joint", current_module, joint_parameters
        ),
    }
    unknown = sorted(set(selected) - set(available))
    if unknown:
        raise SystemExit("unknown controllers: %s" % ", ".join(unknown))

    current_files = [
        MODULE_ROOT / "planner.py",
        MODULE_ROOT / "curvature_lattice.py",
        MODULE_ROOT / "scan_model.py",
        CONFIG_PATH,
    ]
    current_digest = hashlib.sha256()
    for path in current_files:
        current_digest.update(path.name.encode("utf-8"))
        current_digest.update(path.read_bytes())
    metadata = {
        "workspace": str(WORKSPACE),
        "git_head": git_output("rev-parse", "HEAD"),
        "sequential_revision": SEQUENTIAL_REV,
        "git_status_short": git_output("status", "--short"),
        "battle_path": str(BATTLE_PATH),
        "battle_sha256": sha256_path(BATTLE_PATH),
        "sequential_head_modules_sha256": sequential_digest,
        "joint_worktree_files_sha256": current_digest.hexdigest(),
        "track": args.track,
        "map_yaml": str(map_stem) + ".yaml",
        "map_sha256": sha256_path(str(map_stem) + ".png"),
        "reference_path": str(reference_path),
        "reference_format": reference_format,
        "reference_sha256": sha256_path(reference_path),
        "scenario_set": args.scenario_set,
        "stop_on_lap": args.scenario_set == "lap",
        "duration_s": args.duration,
        "seeds": seeds,
        "controllers": selected,
        "battle_speed_cap_mps": battle_speed_cap,
        "physics_dt_s": PHYSICS_DT,
        "control_dt_s": CONTROL_DT,
        "vehicle_parameters": vehicle_parameters(),
        "planner_parameters": {
            key: parameters[key]
            for key in sorted(parameters)
            if key in current_fields
        },
        "joint_parameter_overrides": joint_overrides,
        "joint_planner_parameters": {
            key: joint_parameters[key]
            for key in sorted(joint_parameters)
            if key in current_fields
        },
    }

    reference = TrackReference(reference_path, reference_format)
    metadata["track_length_m"] = reference.length
    scenarios = scenario_poses(reference, args.scenario_set, args.track)
    metadata["scenario_start_poses"] = {
        name: np.asarray(pose, dtype=np.float64).tolist()
        for name, pose in scenarios
    }
    episodes = []
    traces = []
    total = len(selected) * len(scenarios) * len(seeds)
    completed = 0
    for name in selected:
        controller = available[name]
        for scenario_name, start_pose in scenarios:
            for seed in seeds:
                episode, episode_traces = run_episode(
                    controller,
                    reference,
                    scenario_name,
                    start_pose,
                    seed,
                    args.duration,
                    battle_speed_cap,
                    map_stem,
                    stop_on_lap=args.scenario_set == "lap",
                )
                episodes.append(episode)
                traces.extend(episode_traces)
                completed += 1
                print(
                    "[%d/%d] %-22s %-12s seed=%d collision=%s lap=%s time=%.1fs progress=%.2fm speed=%.2fm/s"
                    % (
                        completed,
                        total,
                        name,
                        scenario_name,
                        seed,
                        episode["collision"],
                        episode["lap_complete"],
                        episode["sim_time_s"],
                        episode["progress_m"],
                        episode["mean_measured_speed_mps"],
                    ),
                    flush=True,
                )

    aggregates = aggregate(episodes)
    payload = json_safe(
        {"metadata": metadata, "aggregates": aggregates, "episodes": episodes}
    )
    (output_dir / "results.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    write_csv(output_dir / "episodes.csv", episodes)
    write_csv(output_dir / "traces.csv", traces)
    write_report(output_dir / "REPORT.md", metadata, aggregates, episodes)
    print("Results: %s" % output_dir)
    for item in aggregates:
        print(
            "%-22s collision=%5.1f%% progress=%7.2fm speed=%.2fm/s plan_p95=%.2fms"
            % (
                item["controller"],
                100.0 * item["collision_rate"],
                item["mean_progress_m"],
                item["mean_speed_mps"],
                item["mean_p95_plan_time_ms"],
            )
        )


if __name__ == "__main__":
    main()
