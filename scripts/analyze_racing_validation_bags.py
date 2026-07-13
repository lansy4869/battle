#!/usr/bin/env python3
"""Offline metrics for the Spielberg f1tenth_gym validation bags.

Run this inside the ROS 2 Docker image so rosbag messages can be deserialized:

    source /opt/ros/foxy/setup.bash
    python3 scripts/analyze_racing_validation_bags.py \
      --bags bags/20260707_071034_racing_fix_* \
      --centerline /workspace/End2Race/f1tenth_racetracks/Spielberg/Spielberg_centerline.csv \
      --out validation_outputs/20260707_071034_racing_fix

The script intentionally reads only lightweight topics needed for validation.
"""

import argparse
import csv
import json
import math
import sqlite3
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Float32MultiArray  # noqa: E402
from scipy import ndimage, stats as scipy_stats  # noqa: E402


AC_FIELDS = (
    "intervention_level",
    "base_speed",
    "suggested_speed",
    "base_steering",
    "suggested_steering",
    "applied",
    "predicted_clearance",
    "ttc",
    "conformal_margin",
    "effective_radius",
    "compute_time_ms",
    "num_points",
    "measured_speed",
    "prediction_speed",
    "speed_cap_applied",
    "risk_intervention_applied",
    "candidate_count",
    "feasible_candidate_count",
    "selected_residual",
    "intervention_reason_code",
    "estimated_actual_steering",
    "risk_score",
    "prediction_error_m",
)

RACING_FIELDS = (
    "enabled",
    "confidence",
    "estimated_track_width",
    "estimated_curvature",
    "target_lateral_bias",
    "original_gap_angle",
    "corridor_center_angle",
    "racing_target_angle",
    "final_target_angle",
    "left_clearance",
    "right_clearance",
    "compute_time_ms",
    "phase",
    "curvature_near",
    "curvature_mid",
    "curvature_far",
    "angle_delta",
    "fallback_reason",
    "turn_direction",
    "turn_confidence",
    "usable_half_width",
    "corridor_center_offset",
    "lookahead_distance",
    "lookahead_target_x",
    "lookahead_target_y",
    "w_gap",
    "w_center",
    "w_racing",
    "state_id",
    "locked_corner_direction",
    "detected_corner_direction",
    "corner_confidence",
    "corner_start_distance",
    "estimated_apex_distance",
    "estimated_exit_distance",
    "corner_peak_curvature",
    "next_corner_direction",
    "minimum_predicted_clearance",
    "prepare_anchor_x",
    "prepare_anchor_y",
    "entry_anchor_x",
    "entry_anchor_y",
    "apex_anchor_x",
    "apex_anchor_y",
    "exit_anchor_x",
    "exit_anchor_y",
    "path_id",
    "corner_id",
    "path_age_frames",
    "path_replanned",
    "replan_reason",
    "path_valid",
    "active_controller",
    "controller_blend_alpha",
    "straight_hold_enabled",
    "actual_lateral_offset",
    "fallback_enter_count",
    "fallback_exit_count",
    "fallback_duration_frames",
)

ADAPTIVE_SPEED_FIELDS = (
    "selected_candidate_type",
    "hard_speed_limit",
    "v_curve",
    "v_clear",
    "v_stop",
    "v_stability",
    "raw_target_speed",
    "rate_limited_speed",
    "final_speed",
    "preview_curvature",
    "minimum_predicted_clearance",
    "front_clearance",
    "required_stopping_distance",
    "speed_limit_reason",
    "candidate_valid",
    "preview_distance",
    "emergency",
    "steering_rate",
    "steering_jerk",
    "direction_change_rate",
    "candidate_switch_rate",
    "acceleration_command",
    "stopping_distance_margin",
    "target_angle",
    "previous_target_angle",
    "target_angle_delta",
    "target_angle_rate",
    "dynamic_half_angle_deg",
    "direction_clearance",
    "conservative_direction_clearance",
)

LOCAL_PLANNER_REJECTION_FIELDS = (
    "NONE",
    "CURVATURE_LIMIT",
    "CURVATURE_RATE_LIMIT",
    "STEERING_RATE_LIMIT",
    "LATERAL_ACCEL_LIMIT",
    "TERMINAL_HEADING_UNREACHABLE",
    "TERMINAL_LATERAL_UNREACHABLE",
    "NON_FORWARD_PROGRESS",
    "NUMERICAL_FAILURE",
    "MAP_BOUNDARY",
    "MAP_CLEARANCE",
    "SCAN_COLLISION",
    "FOOTPRINT_COLLISION",
)

LOCAL_PLANNER_BASE_FIELDS = (
    "enabled",
    "projection_valid",
    "raceline_nearest_index",
    "raceline_progress_s",
    "raceline_cross_track_error",
    "raceline_heading_error",
    "candidate_count",
    "feasible_candidate_count",
    "selected_trajectory_id",
    "committed_trajectory_id",
    "committed_trajectory_age_s",
    "trajectory_switched",
    "trajectory_switch_reason_code",
    "minimum_candidate_clearance_m",
    "fallback_active",
    "fallback_reason_code",
    "fallback_duration_s",
    "fallback_count",
    "tracking_lateral_error_m",
    "tracking_heading_error_rad",
    "raw_steering",
    "rate_limited_steering",
    "final_steering",
    "controller_lookahead_m",
    "lookahead_x_vehicle",
    "lookahead_y_vehicle",
    "steering_rate",
    "steering_jerk",
    "committed_remaining_length_m",
    "reference_age_s",
    "odom_age_s",
    "candidate_switches_last_s",
    "compute_time_ms",
    "fallback_rate_running",
)

LOCAL_PLANNER_RECOVERY_FIELDS = (
    "planner_mode",
    "planner_mode_age_s",
    "reset_sequence",
    "reset_detected",
    "reset_reason_code",
    "projector_search_mode",
    "global_reacquisition_attempted",
    "global_reacquisition_success",
    "progress_reinitialized",
    "progress_reverse_count",
    "too_far_count",
    "degraded_active",
    "degraded_duration_s",
    "recovery_active",
    "recovery_duration_s",
    "recovery_candidate_count",
    "recovery_feasible_count",
    "recovery_selected_id",
    "recovery_lateral_error_m",
    "recovery_heading_error_rad",
    "gap_emergency_active",
    "gap_emergency_duration_s",
    "emergency_brake_active",
    "time_since_last_valid_normal_candidate_s",
)

LOCAL_PLANNER_FIELDS = (
    LOCAL_PLANNER_BASE_FIELDS
    + tuple("rejection_" + name.lower() for name in LOCAL_PLANNER_REJECTION_FIELDS)
    + LOCAL_PLANNER_RECOVERY_FIELDS
)


@dataclass
class TrackProjection:
    s: np.ndarray
    s_unwrapped: np.ndarray
    lateral: np.ndarray
    curvature: np.ndarray
    half_width_left: np.ndarray
    half_width_right: np.ndarray
    clearance: np.ndarray
    nearest_index: np.ndarray
    progress_sign: float


def load_centerline(path):
    data = np.genfromtxt(path, delimiter=",", comments="#")
    if data.ndim != 2 or data.shape[1] < 2:
        raise ValueError(f"bad centerline csv: {path}")
    x = data[:, 0].astype(float)
    y = data[:, 1].astype(float)
    if data.shape[1] >= 4:
        w_right = data[:, 2].astype(float)
        w_left = data[:, 3].astype(float)
    else:
        w_right = np.full_like(x, 1.1)
        w_left = np.full_like(x, 1.1)
    return {
        "x": x,
        "y": y,
        "w_right": w_right,
        "w_left": w_left,
        "length": float(np.sum(np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]])))),
    }


def build_track_geometry(track):
    x = track["x"]
    y = track["y"]
    pts = np.column_stack([x, y])
    pts2 = np.vstack([pts, pts[0]])
    seg = pts2[1:] - pts2[:-1]
    seg_len = np.linalg.norm(seg, axis=1)
    seg_len = np.where(seg_len < 1e-9, 1e-9, seg_len)
    s_nodes = np.r_[0.0, np.cumsum(seg_len)]

    dx = np.gradient(x)
    dy = np.gradient(y)
    ddx = np.gradient(dx)
    ddy = np.gradient(dy)
    curv = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)

    return pts, seg, seg_len, s_nodes, curv


def nearest_track_projection(track, xy, vehicle_half_width=0.145):
    if xy.size == 0:
        empty = np.asarray([], dtype=float)
        return TrackProjection(empty, empty, empty, empty, empty, empty, empty, empty.astype(int), 1.0)

    pts, seg, seg_len, s_nodes, curv_nodes = build_track_geometry(track)
    starts = pts
    out_s = []
    out_lat = []
    out_curv = []
    out_left = []
    out_right = []
    out_index = []
    for p in xy:
        rel = p - starts
        t = np.einsum("ij,ij->i", rel, seg) / (seg_len * seg_len)
        t = np.clip(t, 0.0, 1.0)
        proj = starts + seg * t[:, None]
        d2 = np.einsum("ij,ij->i", p - proj, p - proj)
        i = int(np.argmin(d2))
        out_index.append(i)
        tangent = seg[i] / seg_len[i]
        lateral = float(tangent[0] * (p[1] - proj[i, 1]) - tangent[1] * (p[0] - proj[i, 0]))
        s = float(s_nodes[i] + t[i] * seg_len[i])
        node_j = (i + 1) % len(track["x"])
        local_curv = (1.0 - t[i]) * curv_nodes[i] + t[i] * curv_nodes[node_j]
        w_left = (1.0 - t[i]) * track["w_left"][i] + t[i] * track["w_left"][node_j]
        w_right = (1.0 - t[i]) * track["w_right"][i] + t[i] * track["w_right"][node_j]
        out_s.append(s)
        out_lat.append(lateral)
        out_curv.append(float(local_curv))
        out_left.append(float(w_left))
        out_right.append(float(w_right))

    s = np.asarray(out_s)
    lateral = np.asarray(out_lat)
    curvature = np.asarray(out_curv)
    left = np.asarray(out_left)
    right = np.asarray(out_right)
    length = track["length"]

    unwrapped = s.copy()
    for i in range(1, len(unwrapped)):
        delta = unwrapped[i] - unwrapped[i - 1]
        if delta < -0.5 * length:
            unwrapped[i:] += length
        elif delta > 0.5 * length:
            unwrapped[i:] -= length
    valid_delta = np.diff(unwrapped)
    valid_delta = valid_delta[np.abs(valid_delta) < 5.0]
    progress_sign = 1.0
    if valid_delta.size and np.nanmedian(valid_delta) < 0.0:
        progress_sign = -1.0
    unwrapped_travel = progress_sign * unwrapped
    lateral_travel = progress_sign * lateral
    curvature_travel = progress_sign * curvature
    clearance = np.minimum(left - lateral, right + lateral) - vehicle_half_width
    return TrackProjection(
        s=s,
        s_unwrapped=unwrapped_travel,
        lateral=lateral_travel,
        curvature=curvature_travel,
        half_width_left=left,
        half_width_right=right,
        clearance=clearance,
        nearest_index=np.asarray(out_index, dtype=int),
        progress_sign=progress_sign,
    )


def bag_db_path(bag_dir):
    dbs = sorted(Path(bag_dir).glob("*.db3"))
    if not dbs:
        raise FileNotFoundError(f"no .db3 file in {bag_dir}")
    return dbs[0]


def read_metadata_duration(bag_dir):
    metadata_path = Path(bag_dir) / "metadata.yaml"
    if not metadata_path.exists():
        return None
    data = yaml.safe_load(metadata_path.read_text())
    info = data.get("rosbag2_bagfile_information", {})
    duration = info.get("duration")
    if isinstance(duration, dict):
        return float(duration.get("nanoseconds", 0.0)) / 1e9
    return None


def deserialize_bag(bag_dir):
    db_path = bag_db_path(bag_dir)
    topics_wanted = {
        "/drive": AckermannDriveStamped,
        "/odom": Odometry,
        "/map": OccupancyGrid,
        "/scan_racing": LaserScan,
        "/battle_fast2/ac_arps_debug": Float32MultiArray,
        "/battle_fast2/racing_line_debug": Float32MultiArray,
        "/battle_fast2/candidate_debug": Float32MultiArray,
        "/battle_fast2/adaptive_speed_debug": Float32MultiArray,
        "/battle_fast2/local_planner_debug": Float32MultiArray,
    }
    out = {
        "drive": [],
        "odom": [],
        "scan": [],
        "ac": [],
        "racing": [],
        "candidate": [],
        "adaptive_speed": [],
        "local_planner": [],
        "map": None,
        "counts": {},
    }
    with sqlite3.connect(str(db_path)) as conn:
        topics = {
            row[0]: row[1]
            for row in conn.execute("SELECT id, name FROM topics")
            if row[1] in topics_wanted
        }
        topic_ids = tuple(topics.keys())
        if not topic_ids:
            return out
        placeholders = ",".join("?" for _ in topic_ids)
        query = (
            "SELECT topic_id, timestamp, data FROM messages "
            f"WHERE topic_id IN ({placeholders}) ORDER BY timestamp"
        )
        for topic_id, stamp_ns, raw in conn.execute(query, topic_ids):
            name = topics[topic_id]
            t = float(stamp_ns) * 1e-9
            out["counts"][name] = out["counts"].get(name, 0) + 1
            if name == "/map":
                if out["map"] is None:
                    msg = deserialize_message(raw, topics_wanted[name])
                    data = np.asarray(msg.data, dtype=np.int16).reshape(
                        int(msg.info.height), int(msg.info.width)
                    )
                    out["map"] = {
                        "occupancy": data,
                        "resolution": float(msg.info.resolution),
                        "origin_xy": (
                            float(msg.info.origin.position.x),
                            float(msg.info.origin.position.y),
                        ),
                    }
                continue
            msg = deserialize_message(raw, topics_wanted[name])
            if name == "/drive":
                out["drive"].append((t, float(msg.drive.speed), float(msg.drive.steering_angle)))
            elif name == "/odom":
                vx = float(msg.twist.twist.linear.x)
                vy = float(msg.twist.twist.linear.y)
                yaw = yaw_from_quaternion(msg.pose.pose.orientation)
                out["odom"].append(
                    (
                        t,
                        float(msg.pose.pose.position.x),
                        float(msg.pose.pose.position.y),
                        math.hypot(vx, vy),
                        float(msg.twist.twist.angular.z),
                        yaw,
                    )
                )
            elif name == "/scan_racing":
                ranges = np.asarray(msg.ranges, dtype=float)
                valid = ranges[np.isfinite(ranges) & (ranges > max(float(msg.range_min), 0.05))]
                min_range = float(np.min(valid)) if valid.size else math.nan
                p05_range = float(np.percentile(valid, 5)) if valid.size else math.nan
                out["scan"].append((t, min_range, p05_range, len(ranges)))
            elif name == "/battle_fast2/ac_arps_debug":
                values = list(msg.data)
                if len(values) < len(AC_FIELDS):
                    values += [0.0] * (len(AC_FIELDS) - len(values))
                out["ac"].append((t, *[float(v) for v in values[: len(AC_FIELDS)]]))
            elif name == "/battle_fast2/racing_line_debug":
                values = list(msg.data)
                if len(values) < len(RACING_FIELDS):
                    values += [0.0] * (len(RACING_FIELDS) - len(values))
                out["racing"].append((t, *[float(v) for v in values[: len(RACING_FIELDS)]]))
            elif name == "/battle_fast2/candidate_debug":
                values = list(msg.data)
                if len(values) < 16:
                    values += [0.0] * (16 - len(values))
                out["candidate"].append((t, *[float(v) for v in values[:16]]))
            elif name == "/battle_fast2/adaptive_speed_debug":
                values = list(msg.data)
                if len(values) < len(ADAPTIVE_SPEED_FIELDS):
                    values += [0.0] * (len(ADAPTIVE_SPEED_FIELDS) - len(values))
                out["adaptive_speed"].append(
                    (t, *[float(v) for v in values[: len(ADAPTIVE_SPEED_FIELDS)]])
                )
            elif name == "/battle_fast2/local_planner_debug":
                values = list(msg.data)
                if len(values) < len(LOCAL_PLANNER_FIELDS):
                    values += [0.0] * (len(LOCAL_PLANNER_FIELDS) - len(values))
                out["local_planner"].append(
                    (t, *[float(v) for v in values[: len(LOCAL_PLANNER_FIELDS)]])
                )
    return out


def arr(rows, cols):
    if not rows:
        return np.empty((0, cols), dtype=float)
    return np.asarray(rows, dtype=float)


def stats(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return {
            "min": math.nan,
            "p01": math.nan,
            "p05": math.nan,
            "mean": math.nan,
            "p50": math.nan,
            "p95": math.nan,
            "p99": math.nan,
            "max": math.nan,
        }
    return {
        "min": float(np.min(values)),
        "p01": float(np.percentile(values, 1)),
        "p05": float(np.percentile(values, 5)),
        "mean": float(np.mean(values)),
        "p50": float(np.percentile(values, 50)),
        "p95": float(np.percentile(values, 95)),
        "p99": float(np.percentile(values, 99)),
        "max": float(np.max(values)),
    }


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y))
    cosy_cosp = 1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z))
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    return math.atan2(math.sin(float(angle)), math.cos(float(angle)))


def compute_lap_summary(t, progress, track_length):
    t = np.asarray(t, dtype=float)
    progress = np.asarray(progress, dtype=float)
    rows = []
    if t.size < 2 or progress.size < 2:
        return {
            "first_lap_time_s": math.nan,
            "fastest_lap_time_s": math.nan,
            "mean_lap_time_s": math.nan,
            "lap_time_std_s": math.nan,
            "lap_time_ci95_low_s": math.nan,
            "lap_time_ci95_high_s": math.nan,
            "valid_lap_count": 0,
        }, rows
    start_progress = float(progress[0])
    prev_t = float(t[0])
    completed = int(math.floor(max(0.0, (float(progress[-1]) - start_progress) / float(track_length))))
    for lap in range(1, completed + 1):
        target = start_progress + lap * float(track_length)
        hit = np.where(progress >= target)[0]
        if hit.size == 0:
            continue
        i = int(hit[0])
        if i == 0:
            crossing_t = float(t[0])
        else:
            s0, s1 = float(progress[i - 1]), float(progress[i])
            t0, t1 = float(t[i - 1]), float(t[i])
            alpha = (target - s0) / max(s1 - s0, 1e-9)
            crossing_t = float(t0 + alpha * (t1 - t0))
        rows.append(
            {
                "lap": lap,
                "start_time_s": prev_t,
                "end_time_s": crossing_t,
                "lap_time_s": crossing_t - prev_t,
            }
        )
        prev_t = crossing_t
    lap_times = np.asarray([row["lap_time_s"] for row in rows], dtype=float)
    valid = lap_times[np.isfinite(lap_times) & (lap_times > 0.0)]
    if valid.size >= 2:
        mean = float(np.mean(valid))
        half_width = float(
            scipy_stats.t.ppf(0.975, valid.size - 1)
            * np.std(valid, ddof=1)
            / math.sqrt(valid.size)
        )
        ci_low = mean - half_width
        ci_high = mean + half_width
    else:
        ci_low = math.nan
        ci_high = math.nan
    summary = {
        "first_lap_time_s": float(valid[0]) if valid.size else math.nan,
        "fastest_lap_time_s": float(np.min(valid)) if valid.size else math.nan,
        "mean_lap_time_s": float(np.mean(valid)) if valid.size else math.nan,
        "lap_time_std_s": float(np.std(valid)) if valid.size else math.nan,
        "lap_time_ci95_low_s": ci_low,
        "lap_time_ci95_high_s": ci_high,
        "valid_lap_count": int(valid.size),
    }
    return summary, rows


def _clean_time_series(t, values, min_dt=0.002):
    t = np.asarray(t, dtype=float)
    values = np.asarray(values, dtype=float)
    valid = np.isfinite(t) & np.isfinite(values)
    t = t[valid]
    values = values[valid]
    if t.size == 0:
        return t, values
    order = np.argsort(t)
    t = t[order]
    values = values[order]
    keep_t = [float(t[0])]
    keep_v = [float(values[0])]
    for ti, vi in zip(t[1:], values[1:]):
        dt = float(ti - keep_t[-1])
        if dt <= 0.0:
            keep_v[-1] = float(vi)
            continue
        if dt < float(min_dt):
            continue
        keep_t.append(float(ti))
        keep_v.append(float(vi))
    return np.asarray(keep_t, dtype=float), np.asarray(keep_v, dtype=float)


def resample_signal(t, values, sample_hz=100.0, min_dt=0.002):
    t, values = _clean_time_series(t, values, min_dt=min_dt)
    if t.size < 2:
        return np.asarray([], dtype=float), np.asarray([], dtype=float)
    dt = 1.0 / float(sample_hz)
    start = float(t[0])
    end = float(t[-1])
    grid = np.arange(start, end + 0.5 * dt, dt, dtype=float)
    return grid, np.interp(grid, t, values)


def steering_signal_metrics(t, steering, duration=None, sample_hz=100.0):
    grid_t, grid_steer = resample_signal(t, steering, sample_hz=sample_hz)
    if duration is None:
        duration = float(grid_t[-1] - grid_t[0]) if grid_t.size > 1 else 0.0
    duration = max(float(duration), 1e-6)
    if grid_t.size < 2:
        return {
            "steering_zero_crossings_per_s": math.nan,
            "steering_rate_RMS": math.nan,
            "steering_rate_P95": math.nan,
            "steering_rate_P99": math.nan,
            "steering_rate_max": math.nan,
            "steering_jerk_RMS": math.nan,
            "steering_jerk_P95": math.nan,
            "steering_jerk_P99": math.nan,
            "steering_jerk_max": math.nan,
            "steering_sample_count": int(grid_t.size),
        }
    dt = 1.0 / float(sample_hz)
    rate = np.diff(grid_steer) / dt
    jerk = np.diff(rate) / dt if rate.size > 1 else np.asarray([], dtype=float)
    return {
        "steering_zero_crossings_per_s": float(zero_crossing_count(grid_steer, deadband=0.006) / duration),
        "steering_rate_RMS": rms(rate),
        "steering_rate_P95": stats(np.abs(rate))["p95"],
        "steering_rate_P99": stats(np.abs(rate))["p99"],
        "steering_rate_max": stats(np.abs(rate))["max"],
        "steering_jerk_RMS": rms(jerk),
        "steering_jerk_P95": stats(np.abs(jerk))["p95"],
        "steering_jerk_P99": stats(np.abs(jerk))["p99"],
        "steering_jerk_max": stats(np.abs(jerk))["max"],
        "steering_sample_count": int(grid_t.size),
    }


def occupancy_grid_distance_field(occupancy, resolution, origin_xy, occupied_threshold=50):
    occupancy = np.asarray(occupancy)
    occupied = occupancy >= int(occupied_threshold)
    unknown = occupancy < 0
    free = ~(occupied | unknown)
    distance = ndimage.distance_transform_edt(free) * float(resolution)
    return {
        "distance": distance.astype(np.float64),
        "origin": (float(origin_xy[0]), float(origin_xy[1])),
        "resolution": float(resolution),
        "height": int(distance.shape[0]),
        "width": int(distance.shape[1]),
    }


def _footprint_sample_points(points, yaw, vehicle_width, vehicle_length):
    points = np.asarray(points, dtype=float)
    yaw = np.asarray(yaw, dtype=float)
    half_w = 0.5 * float(vehicle_width)
    half_l = 0.5 * float(vehicle_length)
    samples = []
    for p, psi in zip(points, yaw):
        forward = np.array([math.cos(float(psi)), math.sin(float(psi))], dtype=float)
        left = np.array([-forward[1], forward[0]], dtype=float)
        samples.append(
            [
                p + half_l * forward + half_w * left,
                p + half_l * forward - half_w * left,
                p - half_l * forward + half_w * left,
                p - half_l * forward - half_w * left,
                p + half_l * forward,
                p - half_l * forward,
                p + half_w * left,
                p - half_w * left,
            ]
        )
    return np.asarray(samples, dtype=float)


def footprint_clearance_from_distance_field(points, yaw, distance_field, vehicle_width, vehicle_length):
    if distance_field is None or len(points) == 0:
        return np.asarray([], dtype=float)
    samples = _footprint_sample_points(points, yaw, vehicle_width, vehicle_length)
    flat = samples.reshape(-1, 2)
    resolution = float(distance_field["resolution"])
    origin = distance_field["origin"]
    px = (flat[:, 0] - origin[0]) / resolution
    py = (flat[:, 1] - origin[1]) / resolution
    values = ndimage.map_coordinates(
        distance_field["distance"],
        [py, px],
        order=1,
        mode="constant",
        cval=0.0,
    )
    return values.reshape(points.shape[0], samples.shape[1]).min(axis=1)


def straight_segment_mask(
    progress,
    curvature,
    nearest_index=None,
    straight_curvature_threshold=0.03,
    corner_margin_m=4.0,
    index_jump_threshold=80,
):
    progress = np.asarray(progress, dtype=float)
    curvature = np.asarray(curvature, dtype=float)
    valid = np.isfinite(progress) & np.isfinite(curvature)
    mask = valid & (np.abs(curvature) < float(straight_curvature_threshold))
    corner = valid & (np.abs(curvature) >= float(straight_curvature_threshold))
    if np.any(corner):
        corner_progress = progress[corner]
        near_corner = np.min(np.abs(progress[:, None] - corner_progress[None, :]), axis=1) <= float(corner_margin_m)
        mask &= ~near_corner
    index_jump_count = 0
    if nearest_index is not None:
        nearest_index = np.asarray(nearest_index, dtype=float)
        if nearest_index.size == mask.size and nearest_index.size > 1:
            jumps = np.flatnonzero(np.abs(np.diff(nearest_index)) > float(index_jump_threshold)) + 1
            index_jump_count = int(jumps.size)
            mask[jumps] = False
            prev = jumps - 1
            prev = prev[prev >= 0]
            mask[prev] = False
    return mask, {"index_jump_count": index_jump_count}


def _project_to_polyline(path_xy, path_yaw, xy):
    if xy.size == 0:
        empty = np.asarray([], dtype=float)
        return empty.astype(int), empty, empty
    d = np.linalg.norm(xy[:, None, :] - path_xy[None, :, :], axis=2)
    idx = np.argmin(d, axis=1).astype(int)
    heading = path_yaw[idx]
    left = np.column_stack((-np.sin(heading), np.cos(heading)))
    delta = xy - path_xy[idx]
    cross_track = np.sum(delta * left, axis=1)
    return idx, cross_track, heading


def load_raceline(path):
    rows = []
    with Path(path).open(newline="") as f:
        sample = f.read(4096)
        f.seek(0)
        delimiter = ";" if ";" in sample and "," not in sample.splitlines()[0] else ","
        reader = csv.DictReader((row for row in f if not row.lstrip().startswith("#")), delimiter=delimiter)
        for row in reader:
            rows.append(row)
    if len(rows) < 3:
        raise ValueError(f"bad raceline csv: {path}")

    def col(*names, default=0.0):
        for name in names:
            if name in rows[0]:
                return np.asarray([float(r[name]) for r in rows], dtype=float)
        return np.full(len(rows), float(default), dtype=float)

    x = col("x", "x_m")
    y = col("y", "y_m")
    s = col("s", "s_m")
    if not np.any(s):
        diffs = np.diff(np.vstack((np.column_stack((x, y)), [x[0], y[0]])), axis=0)
        ds = np.linalg.norm(diffs, axis=1)
        s = np.r_[0.0, np.cumsum(ds[:-1])]
    yaw = col("yaw", "psi_rad")
    tangent_yaw = np.unwrap(
        np.arctan2(
            np.roll(y, -1) - np.roll(y, 1),
            np.roll(x, -1) - np.roll(x, 1),
        )
    )
    convention_error = np.arctan2(
        np.sin(yaw - tangent_yaw),
        np.cos(yaw - tangent_yaw),
    )
    if float(np.median(np.abs(convention_error))) > 0.35:
        yaw = tangent_yaw
    length = float(s[-1] + np.linalg.norm([x[0] - x[-1], y[0] - y[-1]]))
    return {"s": s, "x": x, "y": y, "yaw": yaw, "length": length}


def raceline_tracking_metrics(raceline, xy, yaw, progress, centerline_curvature):
    xy = np.asarray(xy, dtype=float)
    yaw = np.asarray(yaw, dtype=float)
    progress = np.asarray(progress, dtype=float)
    curvature = np.asarray(centerline_curvature, dtype=float)
    path_xy = np.column_stack((np.asarray(raceline["x"], dtype=float), np.asarray(raceline["y"], dtype=float)))
    path_yaw = np.asarray(raceline["yaw"], dtype=float)
    idx, cte, ref_yaw = _project_to_polyline(path_xy, path_yaw, xy)
    heading_error = np.asarray([wrap_angle(a - b) for a, b in zip(yaw, ref_yaw)], dtype=float)
    abs_cte = np.abs(cte)
    abs_heading = np.abs(heading_error)
    if progress.size > 1:
        actual_path_length = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
    else:
        actual_path_length = math.nan
    reference_path_length = float(raceline.get("length", math.nan))
    metrics = {
        "actual_to_raceline_cross_track_error_RMS": rms(abs_cte),
        "actual_to_raceline_cross_track_error_P95": stats(abs_cte)["p95"],
        "actual_to_raceline_cross_track_error_max": stats(abs_cte)["max"],
        "actual_to_raceline_heading_error_RMS": rms(abs_heading),
        "actual_to_raceline_heading_error_P95": stats(abs_heading)["p95"],
        "actual_path_length": actual_path_length,
        "reference_path_length": reference_path_length,
    }
    curv_abs = np.abs(curvature)
    straight = curv_abs < 0.03
    corner = curv_abs >= max(0.08, np.nanpercentile(curv_abs, 70) if curv_abs.size else 0.08)
    apex = curv_abs >= max(0.10, np.nanpercentile(curv_abs, 90) if curv_abs.size else 0.10)
    entry = corner & ~apex & (np.r_[False, np.diff(curv_abs) >= 0.0] if curv_abs.size else False)
    exit_ = corner & ~apex & ~entry
    segments = {
        "straight": straight,
        "corner_entry": entry,
        "apex_region": apex,
        "corner_exit": exit_,
    }
    for name, mask in segments.items():
        metrics[f"{name}_raceline_cross_track_error_RMS"] = rms(abs_cte[mask]) if mask.size else math.nan
        metrics[f"{name}_raceline_cross_track_error_P95"] = stats(abs_cte[mask])["p95"] if mask.size else math.nan
        metrics[f"{name}_raceline_heading_error_RMS"] = rms(abs_heading[mask]) if mask.size else math.nan
        metrics[f"{name}_raceline_heading_error_P95"] = stats(abs_heading[mask])["p95"] if mask.size else math.nan
    series = {
        "index": idx,
        "cross_track_error": cte,
        "heading_error": heading_error,
        "progress": progress,
    }
    return metrics, series


def discrete_switch_count(values, deadband=0.0):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size < 2:
        return 0
    if deadband > 0.0:
        states = np.zeros(values.size, dtype=int)
        states[values > deadband] = 1
        states[values < -deadband] = -1
    else:
        states = np.rint(values).astype(int)
    states = states[states != 0]
    if states.size < 2:
        return 0
    return int(np.count_nonzero(states[1:] != states[:-1]))


def zero_crossing_count(values, deadband=0.0):
    return discrete_switch_count(values, deadband=deadband)


def candidate_debug_summary(candidate_data):
    candidate_data = np.asarray(candidate_data, dtype=float)
    if candidate_data.size == 0 or candidate_data.ndim != 2:
        return {
            "guided_candidate_count_mean": math.nan,
            "accepted_guided_count_mean": math.nan,
            "selected_guided_rate": math.nan,
            "candidate_rejected_no_gain_mean": math.nan,
            "candidate_rejected_clearance_mean": math.nan,
            "candidate_rejected_gain_disabled_mean": math.nan,
        }
    cols = candidate_data.shape[1]

    def col(index, default=math.nan):
        if cols <= index:
            return np.full(candidate_data.shape[0], float(default), dtype=float)
        return candidate_data[:, index]

    selected_guided = col(15, default=0.0) > 0.5
    return {
        "guided_candidate_count_mean": float(np.nanmean(col(10, default=0.0))),
        "accepted_guided_count_mean": float(np.nanmean(col(11, default=0.0))),
        "selected_guided_rate": float(np.nanmean(selected_guided)),
        "candidate_rejected_no_gain_mean": float(np.nanmean(col(12, default=0.0))),
        "candidate_rejected_clearance_mean": float(np.nanmean(col(13, default=0.0))),
        "candidate_rejected_gain_disabled_mean": float(np.nanmean(col(14, default=0.0))),
    }


def local_planner_debug_summary(local_data, timestamps=None):
    local_data = np.asarray(local_data, dtype=float)
    if local_data.size == 0 or local_data.ndim != 2:
        empty = {
            "trajectory_switches_per_s": math.nan,
            "committed_trajectory_mean_age_s": math.nan,
            "committed_trajectory_min_age_s": math.nan,
            "fallback_rate": math.nan,
            "fallback_longest_duration_s": math.nan,
            "local_candidate_feasible_rate": math.nan,
            "minimum_candidate_clearance_m": math.nan,
            "tracking_lateral_error_RMS_m": math.nan,
            "tracking_lateral_error_P95_m": math.nan,
            "tracking_heading_error_RMS_rad": math.nan,
            "local_planner_steering_rate_p95": math.nan,
            "local_planner_steering_jerk_p95": math.nan,
            "local_planner_compute_p95_ms": math.nan,
            "local_planner_rate_hz": math.nan,
            "planner_normal_rate": math.nan,
            "planner_degraded_rate": math.nan,
            "planner_recovery_rate": math.nan,
            "planner_emergency_brake_rate": math.nan,
            "gap_emergency_rate": math.nan,
            "mode_transition_count": 0,
            "reset_event_count": 0,
            "detected_reset_count": 0,
            "global_reacquisition_count": 0,
            "global_reacquisition_success_rate": math.nan,
            "progress_reinitialized_count": 0,
            "progress_reversed_longest_duration_s": 0.0,
            "too_far_longest_duration_s": 0.0,
            "degraded_longest_duration_s": 0.0,
            "recovery_longest_duration_s": 0.0,
            "gap_emergency_longest_duration_s": 0.0,
        }
        empty.update(
            {f"local_rejection_{name.lower()}_count": 0 for name in LOCAL_PLANNER_REJECTION_FIELDS}
        )
        return empty

    count = local_data.shape[0]
    t = np.asarray(timestamps, dtype=float) if timestamps is not None else np.arange(count, dtype=float)
    if t.size != count:
        t = np.arange(count, dtype=float)
    duration = max(float(t[-1] - t[0]), 1e-6) if count > 1 else 1e-6
    fallback = local_data[:, 14] > 0.5
    longest = 0.0
    start = None
    for index, active in enumerate(fallback):
        if active and start is None:
            start = index
        if start is not None and (not active or index == count - 1):
            end = index if not active else index
            longest = max(longest, float(t[end] - t[start]))
            start = None
    total_candidates = local_data[:, 6]
    feasible_candidates = local_data[:, 7]
    valid_candidate_frames = total_candidates > 0.0
    ages = local_data[:, 10]
    ages = ages[np.isfinite(ages) & (ages > 0.0)]
    clearances = local_data[:, 13]
    clearances = clearances[np.isfinite(clearances)]
    result = {
        "trajectory_switches_per_s": float(np.sum(local_data[:, 11] > 0.5) / duration),
        "committed_trajectory_mean_age_s": stats(ages)["mean"],
        "committed_trajectory_min_age_s": stats(ages)["min"],
        "fallback_rate": float(np.mean(fallback)),
        "fallback_longest_duration_s": longest,
        "local_candidate_feasible_rate": (
            float(np.mean(feasible_candidates[valid_candidate_frames] / total_candidates[valid_candidate_frames]))
            if np.any(valid_candidate_frames)
            else math.nan
        ),
        "minimum_candidate_clearance_m": stats(clearances)["min"],
        "tracking_lateral_error_RMS_m": rms(local_data[:, 18]),
        "tracking_lateral_error_P95_m": stats(np.abs(local_data[:, 18]))["p95"],
        "tracking_heading_error_RMS_rad": rms(local_data[:, 19]),
        "local_planner_steering_rate_p95": stats(np.abs(local_data[:, 26]))["p95"],
        "local_planner_steering_jerk_p95": stats(np.abs(local_data[:, 27]))["p95"],
        "local_planner_compute_p95_ms": stats(local_data[:, 32])["p95"],
        "local_planner_rate_hz": float((count - 1) / duration) if count > 1 else math.nan,
    }

    def longest_mask_duration(mask):
        mask = np.asarray(mask, dtype=bool)
        longest_duration = 0.0
        active_start = None
        for index, active in enumerate(mask):
            if active and active_start is None:
                active_start = index
            if active_start is not None and (not active or index == mask.size - 1):
                end = index if active else max(index - 1, active_start)
                longest_duration = max(
                    longest_duration,
                    float(t[end] - t[active_start]),
                )
                active_start = None
        return longest_duration

    recovery_start = len(LOCAL_PLANNER_BASE_FIELDS) + len(
        LOCAL_PLANNER_REJECTION_FIELDS
    )
    if local_data.shape[1] >= recovery_start + len(LOCAL_PLANNER_RECOVERY_FIELDS):
        recovery_index = {
            name: recovery_start + offset
            for offset, name in enumerate(LOCAL_PLANNER_RECOVERY_FIELDS)
        }
        mode = local_data[:, recovery_index["planner_mode"]].astype(int)
        attempted = local_data[:, recovery_index["global_reacquisition_attempted"]] > 0.5
        successful = local_data[:, recovery_index["global_reacquisition_success"]] > 0.5
        reset_detected = local_data[:, recovery_index["reset_detected"]] > 0.5
        gap_active = local_data[:, recovery_index["gap_emergency_active"]] > 0.5
        result.update({
            "planner_normal_rate": float(np.mean(mode == 0)),
            "planner_degraded_rate": float(np.mean(mode == 1)),
            "planner_recovery_rate": float(np.mean(mode == 2)),
            "planner_emergency_brake_rate": float(np.mean(mode == 3)),
            "gap_emergency_rate": float(np.mean(gap_active)),
            "mode_transition_count": int(np.sum(np.diff(mode) != 0)),
            "reset_event_count": int(np.sum(reset_detected)),
            "detected_reset_count": int(np.sum(reset_detected)),
            "global_reacquisition_count": int(np.sum(attempted)),
            "global_reacquisition_success_rate": (
                float(np.sum(successful & attempted) / np.sum(attempted))
                if np.any(attempted)
                else math.nan
            ),
            "progress_reinitialized_count": int(np.sum(
                local_data[:, recovery_index["progress_reinitialized"]] > 0.5
            )),
            "progress_reversed_longest_duration_s": longest_mask_duration(
                local_data[:, 15].astype(int) == 11
            ),
            "too_far_longest_duration_s": longest_mask_duration(
                local_data[:, 15].astype(int) == 9
            ),
            "degraded_longest_duration_s": longest_mask_duration(mode == 1),
            "recovery_longest_duration_s": longest_mask_duration(mode == 2),
            "gap_emergency_longest_duration_s": longest_mask_duration(gap_active),
        })
    rejection_start = 34
    for offset, name in enumerate(LOCAL_PLANNER_REJECTION_FIELDS):
        column = rejection_start + offset
        result[f"local_rejection_{name.lower()}_count"] = (
            int(round(float(np.nansum(local_data[:, column]))))
            if column < local_data.shape[1]
            else 0
        )
    return result


def _longest_true_duration(timestamps, mask):
    timestamps = np.asarray(timestamps, dtype=float).ravel()
    mask = np.asarray(mask, dtype=bool).ravel()
    count = min(timestamps.size, mask.size)
    if count == 0 or not np.any(mask[:count]):
        return 0.0
    timestamps = timestamps[:count]
    mask = mask[:count]
    valid = np.isfinite(timestamps)
    timestamps = timestamps[valid]
    mask = mask[valid]
    if timestamps.size == 0 or not np.any(mask):
        return 0.0
    positive_dt = np.diff(timestamps)
    positive_dt = positive_dt[np.isfinite(positive_dt) & (positive_dt > 0.0)]
    nominal_dt = float(np.median(positive_dt)) if positive_dt.size else 0.0
    gap_limit = max(5.0 * nominal_dt, 0.10)
    longest = 0.0
    current = 0.0
    previous_t = math.nan
    previous_true = False
    for timestamp, is_true in zip(timestamps, mask):
        if not is_true:
            current = 0.0
            previous_true = False
            previous_t = float(timestamp)
            continue
        dt = float(timestamp - previous_t) if math.isfinite(previous_t) else math.inf
        if previous_true and 0.0 < dt <= gap_limit:
            current += dt
        else:
            current = nominal_dt
        longest = max(longest, current)
        previous_true = True
        previous_t = float(timestamp)
    return float(longest)


def _correlation(left, right):
    left = np.asarray(left, dtype=float).ravel()
    right = np.asarray(right, dtype=float).ravel()
    count = min(left.size, right.size)
    if count < 2:
        return math.nan
    left = left[:count]
    right = right[:count]
    valid = np.isfinite(left) & np.isfinite(right)
    left = left[valid]
    right = right[valid]
    if left.size < 2 or np.std(left) <= 1e-12 or np.std(right) <= 1e-12:
        return math.nan
    return float(np.corrcoef(left, right)[0, 1])


def adaptive_direction_diagnostics(
    adaptive_t,
    stopping_margin,
    direction_clearance,
    target_t,
    target_angle,
):
    empty = {
        "target_angle_delta_abs_p95_rad": math.nan,
        "target_angle_delta_abs_p99_rad": math.nan,
        "target_angle_rate_abs_p95_radps": math.nan,
        "target_angle_rate_abs_p99_radps": math.nan,
        "direction_clearance_drop_rate_p95_mps": math.nan,
        "direction_clearance_drop_rate_p99_mps": math.nan,
        "negative_margin_target_angle_delta_correlation": math.nan,
        "negative_margin_target_angle_rate_correlation": math.nan,
        "stopping_margin_target_angle_rate_correlation": math.nan,
        "negative_margin_target_angle_delta_p95_rad": math.nan,
        "negative_margin_target_angle_rate_p95_radps": math.nan,
        "negative_margin_rapid_clearance_drop_rate": math.nan,
    }
    adaptive_t = np.asarray(adaptive_t, dtype=float).ravel()
    stopping_margin = np.asarray(stopping_margin, dtype=float).ravel()
    direction_clearance = np.asarray(direction_clearance, dtype=float).ravel()
    target_t, target_angle = _clean_time_series(target_t, target_angle)
    if adaptive_t.size < 2 or target_t.size < 2:
        return empty

    count = min(adaptive_t.size, stopping_margin.size, direction_clearance.size)
    adaptive_t = adaptive_t[:count]
    stopping_margin = stopping_margin[:count]
    direction_clearance = direction_clearance[:count]
    valid = (
        np.isfinite(adaptive_t)
        & np.isfinite(stopping_margin)
        & np.isfinite(direction_clearance)
    )
    adaptive_t = adaptive_t[valid]
    stopping_margin = stopping_margin[valid]
    direction_clearance = direction_clearance[valid]
    if adaptive_t.size < 2:
        return empty

    unwrapped_target = np.unwrap(np.asarray(target_angle, dtype=float))
    aligned_target = np.interp(adaptive_t, target_t, unwrapped_target)
    dt = np.diff(adaptive_t)
    target_delta = np.zeros(adaptive_t.size, dtype=float)
    target_rate = np.zeros(adaptive_t.size, dtype=float)
    clearance_drop_rate = np.zeros(adaptive_t.size, dtype=float)
    derivative_valid = np.isfinite(dt) & (dt > 1e-4)
    derivative_indexes = np.flatnonzero(derivative_valid) + 1
    target_delta[derivative_indexes] = np.abs(
        np.diff(aligned_target)[derivative_valid])
    target_rate[derivative_indexes] = (
        target_delta[derivative_indexes] / dt[derivative_valid]
    )
    clearance_drop_rate[derivative_indexes] = np.maximum(
        -np.diff(direction_clearance)[derivative_valid] / dt[derivative_valid],
        0.0,
    )
    negative = stopping_margin < 0.0
    rapid_threshold = stats(clearance_drop_rate)["p95"]
    negative_drop_rate = (
        float(np.mean(clearance_drop_rate[negative] >= rapid_threshold))
        if np.any(negative) and math.isfinite(rapid_threshold) and rapid_threshold > 0.0
        else 0.0 if np.any(negative) else math.nan
    )
    return {
        "target_angle_delta_abs_p95_rad": stats(target_delta)["p95"],
        "target_angle_delta_abs_p99_rad": stats(target_delta)["p99"],
        "target_angle_rate_abs_p95_radps": stats(target_rate)["p95"],
        "target_angle_rate_abs_p99_radps": stats(target_rate)["p99"],
        "direction_clearance_drop_rate_p95_mps": stats(clearance_drop_rate)["p95"],
        "direction_clearance_drop_rate_p99_mps": stats(clearance_drop_rate)["p99"],
        "negative_margin_target_angle_delta_correlation": _correlation(
            negative.astype(float), target_delta),
        "negative_margin_target_angle_rate_correlation": _correlation(
            negative.astype(float), target_rate),
        "stopping_margin_target_angle_rate_correlation": _correlation(
            stopping_margin, target_rate),
        "negative_margin_target_angle_delta_p95_rad": (
            stats(target_delta[negative])["p95"] if np.any(negative) else math.nan),
        "negative_margin_target_angle_rate_p95_radps": (
            stats(target_rate[negative])["p95"] if np.any(negative) else math.nan),
        "negative_margin_rapid_clearance_drop_rate": negative_drop_rate,
    }


def adaptive_speed_debug_summary(adaptive_data, timestamps=None):
    adaptive_data = np.asarray(adaptive_data, dtype=float)
    if adaptive_data.size == 0 or adaptive_data.ndim != 2:
        return {
            "adaptive_selected_guided_rate": math.nan,
            "adaptive_candidate_invalid_rate": math.nan,
            "adaptive_emergency_rate": math.nan,
            "adaptive_stopping_margin_min_m": math.nan,
            "adaptive_stopping_margin_p01_m": math.nan,
            "adaptive_negative_stopping_margin_rate": math.nan,
            "adaptive_longest_negative_margin_duration_s": math.nan,
            "adaptive_final_speed_max_mps": math.nan,
        }

    def col(index, default=math.nan):
        if adaptive_data.shape[1] <= index:
            return np.full(adaptive_data.shape[0], float(default), dtype=float)
        return adaptive_data[:, index]

    reasons = np.rint(col(13, default=-1.0)).astype(int)
    stopping_margins = col(22)
    negative_margin = stopping_margins < 0.0
    if timestamps is None:
        timestamps = np.arange(adaptive_data.shape[0], dtype=float)
    out = {
        "adaptive_selected_guided_rate": float(np.mean(np.rint(col(0)) == 1)),
        "adaptive_candidate_invalid_rate": float(np.mean(col(14) <= 0.5)),
        "adaptive_emergency_rate": float(np.mean(col(16) > 0.5)),
        "adaptive_stopping_margin_min_m": stats(stopping_margins)["min"],
        "adaptive_stopping_margin_p01_m": stats(stopping_margins)["p01"],
        "adaptive_negative_stopping_margin_rate": float(np.mean(negative_margin)),
        "adaptive_longest_negative_margin_duration_s": _longest_true_duration(
            timestamps, negative_margin),
        "adaptive_final_speed_p05_mps": stats(col(8))["p05"],
        "adaptive_final_speed_p50_mps": stats(col(8))["p50"],
        "adaptive_final_speed_p95_mps": stats(col(8))["p95"],
        "adaptive_final_speed_max_mps": stats(col(8))["max"],
        "adaptive_preview_curvature_p95_1pm": stats(np.abs(col(9)))["p95"],
        "adaptive_predicted_clearance_min_m": stats(col(10))["min"],
        "adaptive_front_clearance_min_m": stats(col(11))["min"],
        "adaptive_target_angle_delta_p95_rad": stats(np.abs(col(25)))["p95"],
        "adaptive_target_angle_rate_p95_radps": stats(np.abs(col(26)))["p95"],
        "adaptive_dynamic_half_angle_p95_deg": stats(col(27))["p95"],
        "adaptive_direction_clearance_min_m": stats(col(28))["min"],
        "adaptive_conservative_direction_clearance_min_m": stats(col(29))["min"],
    }
    reason_names = {
        0: "disabled",
        1: "hard",
        2: "curvature",
        3: "clearance",
        4: "stopping",
        5: "stability",
        6: "invalid_clearance",
    }
    for code, name in reason_names.items():
        out[f"adaptive_reason_{name}_rate"] = float(np.mean(reasons == code))
    return out


def longitudinal_signal_metrics(t, speed, sample_hz=100.0):
    grid_t, grid_speed = resample_signal(t, speed, sample_hz=sample_hz)
    if grid_t.size < 3:
        return {
            "longitudinal_acceleration_abs_p95_mps2": math.nan,
            "longitudinal_acceleration_abs_p99_mps2": math.nan,
            "longitudinal_jerk_abs_p95_mps3": math.nan,
            "longitudinal_jerk_abs_p99_mps3": math.nan,
            "braking_event_count": 0,
        }
    dt = 1.0 / float(sample_hz)
    acceleration = np.diff(grid_speed) / dt
    jerk = np.diff(acceleration) / dt
    braking = acceleration < -0.5
    braking_starts = braking & np.r_[True, ~braking[:-1]]
    return {
        "longitudinal_acceleration_abs_p95_mps2": stats(np.abs(acceleration))["p95"],
        "longitudinal_acceleration_abs_p99_mps2": stats(np.abs(acceleration))["p99"],
        "longitudinal_jerk_abs_p95_mps3": stats(np.abs(jerk))["p95"],
        "longitudinal_jerk_abs_p99_mps3": stats(np.abs(jerk))["p99"],
        "braking_event_count": int(np.count_nonzero(braking_starts)),
    }


def rate_p95(t, values):
    t = np.asarray(t, dtype=float)
    values = np.asarray(values, dtype=float)
    if t.size < 2 or values.size < 2:
        return math.nan
    dt = np.diff(t)
    dv = np.diff(values)
    valid = np.isfinite(dt) & np.isfinite(dv) & (dt > 1e-4)
    if not np.any(valid):
        return math.nan
    return stats(np.abs(dv[valid] / dt[valid]))["p95"]


def derivative_series_with_time(t, values):
    t = np.asarray(t, dtype=float)
    values = np.asarray(values, dtype=float)
    if t.size < 2 or values.size < 2:
        empty = np.asarray([], dtype=float)
        return empty, empty
    dt = np.diff(t)
    dv = np.diff(values)
    valid = np.isfinite(dt) & np.isfinite(dv) & (dt > 1e-4)
    if not np.any(valid):
        empty = np.asarray([], dtype=float)
        return empty, empty
    return t[1:][valid], dv[valid] / dt[valid]


def derivative_series(t, values):
    return derivative_series_with_time(t, values)[1]


def rms(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return math.nan
    return float(np.sqrt(np.mean(values * values)))


def straight_lateral_amplitude(lateral, curvature):
    lateral = np.asarray(lateral, dtype=float)
    curvature = np.asarray(curvature, dtype=float)
    if lateral.size == 0 or lateral.size != curvature.size:
        return math.nan
    curv_abs = np.abs(curvature)
    if not np.any(np.isfinite(curv_abs)):
        return math.nan
    threshold = min(0.04, max(0.015, float(np.nanpercentile(curv_abs, 35))))
    mask = np.isfinite(lateral) & np.isfinite(curv_abs) & (curv_abs <= threshold)
    if np.count_nonzero(mask) < 10:
        return math.nan
    values = lateral[mask]
    return float(np.nanpercentile(values, 95) - np.nanpercentile(values, 5))


def first_lap_time(t, progress, length):
    if t.size < 2 or progress.size < 2:
        return math.nan
    start = progress[0]
    target = start + length
    hit = np.where(progress >= target)[0]
    if hit.size == 0:
        return math.nan
    i = int(hit[0])
    if i == 0:
        return float(t[0])
    s0, s1 = progress[i - 1], progress[i]
    t0, t1 = t[i - 1], t[i]
    if abs(s1 - s0) < 1e-9:
        return float(t1 - t[0])
    alpha = (target - s0) / (s1 - s0)
    return float((t0 + alpha * (t1 - t0)) - t[0])


def detect_turn_segments(t, progress, lateral, curvature, speed, clearance=None):
    if len(t) < 20:
        return []
    if clearance is None or len(clearance) != len(t):
        clearance = np.full(len(t), math.nan, dtype=float)
    curv_abs = np.abs(curvature)
    threshold = max(0.08, float(np.nanpercentile(curv_abs, 70)))
    mask = curv_abs >= threshold
    segments = []
    start = None
    for i, ok in enumerate(mask):
        if ok and start is None:
            start = i
        if (not ok or i == len(mask) - 1) and start is not None:
            end = i if not ok else i + 1
            if end - start >= 12 and abs(progress[end - 1] - progress[start]) >= 1.5:
                segments.append((start, end))
            start = None

    turns = []
    for idx, (start, end) in enumerate(segments[:8], start=1):
        sl = slice(start, end)
        seg_curv = curvature[sl]
        sign = float(np.sign(np.nanmedian(seg_curv)))
        if sign == 0.0:
            sign = 1.0
        inside = sign * lateral[sl]
        seg_speed = speed[sl]
        n = end - start
        entry_slice = slice(0, max(2, n // 5))
        exit_slice = slice(max(0, n - max(2, n // 5)), n)
        apex_local = int(np.nanargmax(np.abs(seg_curv)))
        entry_inside = float(np.nanmedian(inside[entry_slice]))
        apex_inside = float(inside[apex_local])
        exit_inside = float(np.nanmedian(inside[exit_slice]))
        turn_score = apex_inside - 0.5 * (entry_inside + exit_inside)
        entry_speed = float(np.nanmedian(seg_speed[entry_slice]))
        phase_sequence_valid = bool(
            entry_inside <= -0.20
            and apex_inside >= 0.20
            and exit_inside <= -0.20
        )
        turns.append(
            {
                "turn_index": idx,
                "progress_start_m": float(progress[start]),
                "progress_end_m": float(progress[end - 1]),
                "turn_sign": sign,
                "entry_inside_offset_m": entry_inside,
                "apex_inside_offset_m": apex_inside,
                "exit_inside_offset_m": exit_inside,
                "phase_sequence_valid": int(phase_sequence_valid),
                "entry_speed_mps": entry_speed,
                "outside_inside_out_score_m": float(turn_score),
                "apex_speed_mps": float(seg_speed[apex_local]),
                "exit_speed_mps": float(np.nanmedian(seg_speed[exit_slice])),
                "minimum_clearance_m": float(np.nanmin(clearance[sl])),
                "max_abs_curvature_1pm": float(np.nanmax(np.abs(seg_curv))),
            }
        )
    return turns


def summarize_run(bag_dir, track, raceline=None, vehicle_width=0.29, vehicle_length=0.50):
    raw = deserialize_bag(bag_dir)
    drive = arr(raw["drive"], 3)
    odom = arr(raw["odom"], 6)
    scan = arr(raw["scan"], 4)
    ac = arr(raw["ac"], 1 + len(AC_FIELDS))
    racing = arr(raw["racing"], 1 + len(RACING_FIELDS))
    candidate = arr(raw["candidate"], 17)
    adaptive_speed = arr(raw["adaptive_speed"], 1 + len(ADAPTIVE_SPEED_FIELDS))
    local_planner = arr(raw["local_planner"], 1 + len(LOCAL_PLANNER_FIELDS))
    name = Path(bag_dir).name

    if drive.size:
        t0 = drive[0, 0]
    elif odom.size:
        t0 = odom[0, 0]
    else:
        t0 = 0.0
    for a in (drive, odom, scan, ac, racing, candidate, adaptive_speed, local_planner):
        if a.size:
            a[:, 0] -= t0

    xy = odom[:, 1:3] if odom.size else np.empty((0, 2), dtype=float)
    projection = nearest_track_projection(track, xy)
    odom_t = odom[:, 0] if odom.size else np.asarray([], dtype=float)
    odom_speed = odom[:, 3] if odom.size else np.asarray([], dtype=float)
    odom_yaw = odom[:, 5] if odom.size and odom.shape[1] > 5 else np.zeros_like(odom_t)
    progress = projection.s_unwrapped
    if progress.size:
        progress = progress - progress[0]
    lap_summary, lap_rows = compute_lap_summary(odom_t, progress, track["length"])
    lap_time = lap_summary["first_lap_time_s"]
    net_progress = float(progress[-1]) if progress.size else math.nan
    duration = read_metadata_duration(bag_dir)
    if duration is None:
        duration = float(max(
            (a[-1, 0] for a in (drive, odom, scan, ac, racing, candidate, adaptive_speed, local_planner) if a.size),
            default=0.0,
        ))
    estimated_lap = math.nan
    if math.isfinite(net_progress) and net_progress > 1.0 and duration > 0.0:
        estimated_lap = duration * track["length"] / net_progress
    if len(xy) > 1 and odom.size:
        odom_dt = np.diff(odom[:, 0])
        odom_dxy = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        jumps = int(np.count_nonzero((odom_dxy > 1.0) & (odom_dt < 0.08)))
        bag_gap_jumps = int(np.count_nonzero((odom_dxy > 1.0) & (odom_dt >= 0.08)))
    else:
        jumps = 0
        bag_gap_jumps = 0

    drive_t = drive[:, 0] if drive.size else np.asarray([], dtype=float)
    drive_speed = drive[:, 1] if drive.size else np.asarray([], dtype=float)
    drive_steer = drive[:, 2] if drive.size else np.asarray([], dtype=float)
    ac_data = ac[:, 1:] if ac.size else np.empty((0, len(AC_FIELDS)))
    racing_data = racing[:, 1:] if racing.size else np.empty((0, len(RACING_FIELDS)))
    candidate_data = candidate[:, 1:] if candidate.size else np.empty((0, 16))
    adaptive_data = (
        adaptive_speed[:, 1:]
        if adaptive_speed.size
        else np.empty((0, len(ADAPTIVE_SPEED_FIELDS)))
    )
    local_planner_data = (
        local_planner[:, 1:]
        if local_planner.size
        else np.empty((0, len(LOCAL_PLANNER_FIELDS)))
    )

    map_field = None
    if raw.get("map") is not None:
        map_field = occupancy_grid_distance_field(
            raw["map"]["occupancy"],
            raw["map"]["resolution"],
            raw["map"]["origin_xy"],
        )
    footprint_clearance = footprint_clearance_from_distance_field(
        xy,
        odom_yaw,
        map_field,
        vehicle_width=vehicle_width,
        vehicle_length=vehicle_length,
    )
    if footprint_clearance.size == 0:
        footprint_clearance = projection.clearance
    footprint_stats = stats(footprint_clearance)

    level_counts = {str(i): 0 for i in range(4)}
    if ac_data.size:
        levels = np.clip(np.rint(ac_data[:, 0]).astype(int), 0, 3)
        unique, counts = np.unique(levels, return_counts=True)
        level_counts.update({str(int(k)): int(v) for k, v in zip(unique, counts)})

    turns = detect_turn_segments(
        odom_t,
        progress,
        projection.lateral,
        projection.curvature,
        odom_speed,
        projection.clearance,
    )
    turn_score_mean = float(np.nanmean([t["outside_inside_out_score_m"] for t in turns])) if turns else math.nan
    apex_inside_mean = float(np.nanmean([t["apex_inside_offset_m"] for t in turns])) if turns else math.nan
    exit_speed_mean = float(np.nanmean([t["exit_speed_mps"] for t in turns])) if turns else math.nan
    turn_valid_rate = float(np.nanmean([t["phase_sequence_valid"] for t in turns])) if turns else math.nan

    scan_clearance = scan[:, 1] - 0.145 if scan.size else np.asarray([], dtype=float)
    scan_p05_clearance = scan[:, 2] - 0.145 if scan.size else np.asarray([], dtype=float)
    steering_metrics = steering_signal_metrics(drive_t, drive_steer, duration=duration, sample_hz=100.0)
    longitudinal_metrics = longitudinal_signal_metrics(drive_t, drive_speed, sample_hz=100.0)
    if racing_data.size:
        enabled = racing_data[:, 0] > 0.5
        local_clearance = np.minimum(racing_data[enabled, 9], racing_data[enabled, 10])
    else:
        local_clearance = np.asarray([], dtype=float)
    effective_duration = max(float(duration), 1e-6)
    straight_mask, straight_info = straight_segment_mask(
        progress,
        projection.curvature,
        projection.nearest_index,
    )
    straight_lateral = projection.lateral[straight_mask] if projection.lateral.size and straight_mask.size else np.asarray([])
    straight_steer = np.interp(odom_t, drive_t, drive_steer) if odom_t.size and drive_t.size else np.asarray([])
    if straight_mask.size and straight_steer.size == straight_mask.size:
        straight_duration = max(float(np.count_nonzero(straight_mask)) * 0.01, 1e-6)
        straight_steering_zc = zero_crossing_count(straight_steer[straight_mask], deadband=0.006)
    else:
        straight_duration = 1e-6
        straight_steering_zc = 0
    if candidate_data.size:
        selected_candidate = candidate_data[:, 8] if candidate_data.shape[1] > 8 else candidate_data[:, 2]
        selected_gap = candidate_data[:, 9] if candidate_data.shape[1] > 9 else candidate_data[:, 1]
        valid_selected = selected_candidate >= 0.0
        candidate_switches = (
            int(np.count_nonzero(np.diff(selected_candidate[valid_selected]) != 0))
            if np.count_nonzero(valid_selected) > 1
            else 0
        )
        valid_gap = selected_gap >= 0.0
        gap_switches = (
            int(np.count_nonzero(np.diff(selected_gap[valid_gap]) != 0))
            if np.count_nonzero(valid_gap) > 1
            else 0
        )
        advisor_used_rate = float(np.mean(candidate_data[:, 0] > 0.5))
    else:
        candidate_switches = 0
        gap_switches = 0
        advisor_used_rate = math.nan
    candidate_extra = candidate_debug_summary(candidate_data)
    adaptive_extra = adaptive_speed_debug_summary(
        adaptive_data,
        timestamps=adaptive_speed[:, 0] if adaptive_speed.size else None,
    )
    local_planner_extra = local_planner_debug_summary(
        local_planner_data,
        timestamps=local_planner[:, 0] if local_planner.size else None,
    )
    if adaptive_data.size and racing_data.size:
        adaptive_direction_extra = adaptive_direction_diagnostics(
            adaptive_speed[:, 0],
            adaptive_data[:, 22],
            adaptive_data[:, 11],
            racing[:, 0],
            racing_data[:, 5],
        )
    else:
        adaptive_direction_extra = adaptive_direction_diagnostics([], [], [], [], [])
    if raceline is not None and odom.size:
        raceline_metrics, raceline_series = raceline_tracking_metrics(
            raceline,
            xy=xy,
            yaw=odom_yaw,
            progress=progress,
            centerline_curvature=projection.curvature,
        )
    else:
        raceline_metrics = {}
        raceline_series = {"progress": np.asarray([]), "cross_track_error": np.asarray([]), "heading_error": np.asarray([])}
    if racing_data.size:
        racing_state = racing_data[:, 28] if racing_data.shape[1] > 28 else racing_data[:, 12]
        locked_direction = racing_data[:, 29] if racing_data.shape[1] > 29 else racing_data[:, 18]
        detected_direction = racing_data[:, 30] if racing_data.shape[1] > 30 else racing_data[:, 18]
        detected_switches = discrete_switch_count(detected_direction, deadband=0.1)
        locked_switches = discrete_switch_count(locked_direction, deadband=0.1)
        phase_switches = int(np.count_nonzero(np.diff(np.rint(racing_state).astype(int)) != 0)) if racing_state.size > 1 else 0
        target_sign_switches = discrete_switch_count(racing_data[:, 4], deadband=0.03)
        final_target_sign_switches = discrete_switch_count(racing_data[:, 8], deadband=0.006)
        fallback_state = racing_data[:, 17] > 0.5
        fallback_switches = int(np.count_nonzero(fallback_state[1:] != fallback_state[:-1])) if fallback_state.size > 1 else 0
    else:
        racing_state = np.asarray([], dtype=float)
        detected_switches = 0
        locked_switches = 0
        phase_switches = 0
        target_sign_switches = 0
        final_target_sign_switches = 0
        fallback_switches = 0
    if ac_data.size:
        ac_residual = ac_data[:, 18] if ac_data.shape[1] > 18 else np.asarray([], dtype=float)
        ac_residual_count = int(np.count_nonzero(np.abs(ac_residual) > 1e-4)) if ac_residual.size else 0
        ac_residual_sign_switches = discrete_switch_count(ac_residual, deadband=1e-4) if ac_residual.size else 0
    else:
        ac_residual_count = 0
        ac_residual_sign_switches = 0

    row = {
        "run": name,
        "duration_s": float(duration),
        "track_length_m": float(track["length"]),
        "msg_drive": int(raw["counts"].get("/drive", 0)),
        "msg_odom": int(raw["counts"].get("/odom", 0)),
        "msg_scan_racing": int(raw["counts"].get("/scan_racing", 0)),
        "msg_map": int(raw["counts"].get("/map", 0)),
        "msg_ac_debug": int(raw["counts"].get("/battle_fast2/ac_arps_debug", 0)),
        "msg_racing_debug": int(raw["counts"].get("/battle_fast2/racing_line_debug", 0)),
        "msg_candidate_debug": int(raw["counts"].get("/battle_fast2/candidate_debug", 0)),
        "msg_adaptive_speed_debug": int(
            raw["counts"].get("/battle_fast2/adaptive_speed_debug", 0)),
        "msg_local_planner_debug": int(
            raw["counts"].get("/battle_fast2/local_planner_debug", 0)),
        "drive_speed_mean_mps": stats(drive_speed)["mean"],
        "drive_speed_p95_mps": stats(drive_speed)["p95"],
        "drive_speed_max_mps": stats(drive_speed)["max"],
        "drive_speed_p05_mps": stats(drive_speed)["p05"],
        "drive_speed_p50_mps": stats(drive_speed)["p50"],
        "drive_speed_below_4p5_rate": float(np.mean(drive_speed < 4.5)) if drive_speed.size else math.nan,
        "drive_steer_abs_mean_rad": stats(np.abs(drive_steer))["mean"],
        "drive_steer_abs_max_rad": stats(np.abs(drive_steer))["max"],
        "drive_steer_delta_abs_p95_rad": stats(np.abs(np.diff(drive_steer)))["p95"] if drive_steer.size > 1 else math.nan,
        "drive_steering_rate_abs_p95_radps": steering_metrics["steering_rate_P95"],
        "drive_steering_rate_rms_radps": steering_metrics["steering_rate_RMS"],
        "drive_steering_rate_abs_p99_radps": steering_metrics["steering_rate_P99"],
        "drive_steering_rate_abs_max_radps": steering_metrics["steering_rate_max"],
        "drive_steering_jerk_rms_radps2": steering_metrics["steering_jerk_RMS"],
        "drive_steering_jerk_abs_p95_radps2": steering_metrics["steering_jerk_P95"],
        "drive_steering_jerk_abs_p99_radps2": steering_metrics["steering_jerk_P99"],
        "drive_steering_jerk_abs_max_radps2": steering_metrics["steering_jerk_max"],
        "drive_steering_zero_crossings_per_s": steering_metrics["steering_zero_crossings_per_s"],
        "odom_speed_mean_mps": stats(odom_speed)["mean"],
        "odom_speed_p05_mps": stats(odom_speed)["p05"],
        "odom_speed_p50_mps": stats(odom_speed)["p50"],
        "odom_speed_p95_mps": stats(odom_speed)["p95"],
        "odom_speed_max_mps": stats(odom_speed)["max"],
        "progress_m": net_progress,
        "laps_completed": float(net_progress / track["length"]) if math.isfinite(net_progress) else math.nan,
        "lap_time_s": lap_time,
        "first_lap_time_s": lap_summary["first_lap_time_s"],
        "fastest_lap_time_s": lap_summary["fastest_lap_time_s"],
        "mean_lap_time_s": lap_summary["mean_lap_time_s"],
        "lap_time_std_s": lap_summary["lap_time_std_s"],
        "lap_time_ci95_low_s": lap_summary["lap_time_ci95_low_s"],
        "lap_time_ci95_high_s": lap_summary["lap_time_ci95_high_s"],
        "valid_lap_count": lap_summary["valid_lap_count"],
        "completion_rate": float(lap_summary["valid_lap_count"] / max(math.floor(float(net_progress / track["length"])) if math.isfinite(net_progress) else 0, 1)),
        "estimated_lap_time_s": estimated_lap,
        "odom_reset_jumps": jumps,
        "odom_bag_gap_jumps": bag_gap_jumps,
        "centerline_lateral_abs_mean_m": stats(np.abs(projection.lateral))["mean"],
        "centerline_lateral_abs_p95_m": stats(np.abs(projection.lateral))["p95"],
        "straight_lateral_oscillation_p2p_m": float(np.nanpercentile(straight_lateral, 95) - np.nanpercentile(straight_lateral, 5)) if straight_lateral.size else math.nan,
        "straight_lateral_RMS_m": rms(straight_lateral),
        "straight_lateral_P95_m": stats(np.abs(straight_lateral))["p95"],
        "straight_steering_zero_crossings_per_s": float(straight_steering_zc / straight_duration),
        "straight_target_side_switches_per_s": math.nan,
        "straight_index_jump_count": straight_info["index_jump_count"],
        "minimum_footprint_clearance_m": footprint_stats["min"],
        "clearance_P01_m": footprint_stats["p01"],
        "clearance_P05_m": footprint_stats["p05"],
        "clearance_mean_m": footprint_stats["mean"],
        "map_min_clearance_m": footprint_stats["min"],
        "scan_min_clearance_m": stats(scan_clearance)["min"],
        "scan_p05_clearance_m": stats(scan_p05_clearance)["min"],
        "candidate_switches_per_s": float(candidate_switches / effective_duration),
        "gap_switches_per_s": float(gap_switches / effective_duration),
        "advisor_used_rate": advisor_used_rate,
        "guided_candidate_count_mean": candidate_extra["guided_candidate_count_mean"],
        "accepted_guided_count_mean": candidate_extra["accepted_guided_count_mean"],
        "selected_guided_rate": candidate_extra["selected_guided_rate"],
        "candidate_rejected_no_gain_mean": candidate_extra["candidate_rejected_no_gain_mean"],
        "candidate_rejected_clearance_mean": candidate_extra["candidate_rejected_clearance_mean"],
        "candidate_rejected_gain_disabled_mean": candidate_extra["candidate_rejected_gain_disabled_mean"],
        "advisor_rejected_rate": math.nan,
        "reject_reason_behind_vehicle": 0,
        "reject_reason_outside_safe_gap": 0,
        "reject_reason_inside_inflated_obstacle": 0,
        "reject_reason_heading_infeasible": 0,
        "reject_reason_reference_index_jump": 0,
        "reject_reason_advisor_timeout": 0,
        "reject_reason_pf_or_odom_invalid": 0,
        "turn_count": len(turns),
        "turn_oio_score_mean_m": turn_score_mean,
        "turn_oio_valid_rate": turn_valid_rate,
        "turn_apex_inside_mean_m": apex_inside_mean,
        "turn_exit_speed_mean_mps": exit_speed_mean,
        "ac_level_0_count": level_counts["0"],
        "ac_level_1_count": level_counts["1"],
        "ac_level_2_count": level_counts["2"],
        "ac_level_3_count": level_counts["3"],
        "ac_applied_rate": float(np.mean(ac_data[:, 5] > 0.5)) if ac_data.size else math.nan,
        "ac_speed_cap_rate": float(np.mean(ac_data[:, 14] > 0.5)) if ac_data.size else math.nan,
        "ac_risk_applied_rate": float(np.mean(ac_data[:, 15] > 0.5)) if ac_data.size else math.nan,
        "ac_base_speed_mean_mps": stats(ac_data[:, 1])["mean"] if ac_data.size else math.nan,
        "ac_base_speed_max_mps": stats(ac_data[:, 1])["max"] if ac_data.size else math.nan,
        "ac_suggested_speed_mean_mps": stats(ac_data[:, 2])["mean"] if ac_data.size else math.nan,
        "ac_suggested_speed_max_mps": stats(ac_data[:, 2])["max"] if ac_data.size else math.nan,
        "ac_measured_speed_mean_mps": stats(ac_data[:, 12])["mean"] if ac_data.size else math.nan,
        "ac_prediction_speed_mean_mps": stats(ac_data[:, 13])["mean"] if ac_data.size else math.nan,
        "ac_q_max_m": stats(ac_data[:, 8])["max"] if ac_data.size else math.nan,
        "ac_q_mean_m": stats(ac_data[:, 8])["mean"] if ac_data.size else math.nan,
        "ac_effective_radius_mean_m": stats(ac_data[:, 9])["mean"] if ac_data.size else math.nan,
        "ac_compute_p95_ms": stats(ac_data[:, 10])["p95"] if ac_data.size else math.nan,
        "ac_feasible_candidates_mean": stats(ac_data[:, 17])["mean"] if ac_data.size else math.nan,
        "ac_selected_residual_abs_max_rad": stats(np.abs(ac_data[:, 18]))["max"] if ac_data.size else math.nan,
        "ac_selected_residual_count": ac_residual_count,
        "ac_selected_residual_sign_switches_per_s": float(ac_residual_sign_switches / effective_duration),
        "ac_suggested_steer_delta_abs_max_rad": stats(np.abs(ac_data[:, 4] - ac_data[:, 3]))["max"] if ac_data.size else math.nan,
        "ac_l2_rate": float(np.mean(np.rint(ac_data[:, 0]).astype(int) == 2)) if ac_data.size else math.nan,
        "ac_prediction_error_p95_m": stats(ac_data[:, 22])["p95"] if ac_data.shape[1] > 22 else math.nan,
        "racing_enabled_rate": float(np.mean(racing_data[:, 0] > 0.5)) if racing_data.size else math.nan,
        "racing_confidence_mean": stats(racing_data[:, 1])["mean"] if racing_data.size else math.nan,
        "racing_track_width_mean_m": stats(racing_data[:, 2])["mean"] if racing_data.size else math.nan,
        "racing_curvature_abs_p95_1pm": stats(np.abs(racing_data[:, 3]))["p95"] if racing_data.size else math.nan,
        "racing_bias_mean_m": stats(racing_data[:, 4])["mean"] if racing_data.size else math.nan,
        "racing_bias_abs_p95_m": stats(np.abs(racing_data[:, 4]))["p95"] if racing_data.size else math.nan,
        "racing_local_min_clearance_m": stats(local_clearance)["min"],
        "racing_compute_p95_ms": stats(racing_data[:, 11])["p95"] if racing_data.size else math.nan,
        "racing_entry_phase_rate": float(np.mean(racing_data[:, 12] < -0.5)) if racing_data.size else math.nan,
        "racing_apex_phase_rate": float(np.mean(np.abs(racing_data[:, 12]) <= 0.5)) if racing_data.size else math.nan,
        "racing_exit_phase_rate": float(np.mean(racing_data[:, 12] > 0.5)) if racing_data.size else math.nan,
        "racing_angle_delta_abs_p95_rad": stats(np.abs(racing_data[:, 16]))["p95"] if racing_data.size else math.nan,
        "racing_fallback_rate": float(np.mean(racing_data[:, 17] > 0.5)) if racing_data.shape[1] > 17 else math.nan,
        "racing_usable_half_width_mean_m": stats(racing_data[:, 20])["mean"] if racing_data.shape[1] > 20 else math.nan,
        "racing_w_gap_mean": stats(racing_data[:, 25])["mean"] if racing_data.shape[1] > 25 else math.nan,
        "racing_w_center_mean": stats(racing_data[:, 26])["mean"] if racing_data.shape[1] > 26 else math.nan,
        "racing_w_racing_mean": stats(racing_data[:, 27])["mean"] if racing_data.shape[1] > 27 else math.nan,
        "racing_detected_corner_switches_per_s": float(detected_switches / effective_duration),
        "racing_locked_corner_switches_per_s": float(locked_switches / effective_duration),
        "racing_phase_switches_per_s": float(phase_switches / effective_duration),
        "racing_target_sign_switches_per_s": float(target_sign_switches / effective_duration),
        "racing_final_target_sign_switches_per_s": float(final_target_sign_switches / effective_duration),
        "racing_fallback_switches_per_s": float(fallback_switches / effective_duration),
        "racing_path_replan_rate_hz": float(np.sum(racing_data[:, 49] > 0.5) / effective_duration) if racing_data.shape[1] > 49 else math.nan,
        "racing_path_valid_rate": float(np.mean(racing_data[:, 51] > 0.5)) if racing_data.shape[1] > 51 else math.nan,
        "racing_controller_path_rate": float(np.mean(np.rint(racing_data[:, 52]).astype(int) == 1)) if racing_data.shape[1] > 52 else math.nan,
        "racing_controller_straight_hold_rate": float(np.mean(np.rint(racing_data[:, 52]).astype(int) == 2)) if racing_data.shape[1] > 52 else math.nan,
        "racing_actual_lateral_offset_abs_p95_m": stats(np.abs(racing_data[:, 55]))["p95"] if racing_data.shape[1] > 55 else math.nan,
        "racing_state_straight_rate": float(np.mean(np.rint(racing_state).astype(int) == 0)) if racing_state.size else math.nan,
        "racing_state_prepare_rate": float(np.mean(np.rint(racing_state).astype(int) == 1)) if racing_state.size else math.nan,
        "racing_state_turn_in_rate": float(np.mean(np.rint(racing_state).astype(int) == 2)) if racing_state.size else math.nan,
        "racing_state_apex_rate": float(np.mean(np.rint(racing_state).astype(int) == 3)) if racing_state.size else math.nan,
        "racing_state_exit_rate": float(np.mean(np.rint(racing_state).astype(int) == 4)) if racing_state.size else math.nan,
    }
    row.update(longitudinal_metrics)
    row.update(adaptive_extra)
    row.update(local_planner_extra)
    row.update(adaptive_direction_extra)
    if adaptive_data.size:
        hard_limit = adaptive_data[:, 1]
        final_speed = adaptive_data[:, 8]
        row["adaptive_near_hard_limit_rate"] = float(
            np.mean(final_speed >= 0.95 * np.maximum(hard_limit, 1e-6)))
    else:
        row["adaptive_near_hard_limit_rate"] = math.nan
    row.update(raceline_metrics)
    return {
        "name": name,
        "row": row,
        "laps": lap_rows,
        "turns": turns,
        "drive": drive,
        "odom": odom,
        "scan": scan,
        "ac": ac,
        "racing": racing,
        "adaptive_speed": adaptive_speed,
        "local_planner": local_planner,
        "projection": projection,
        "progress": progress,
        "footprint_clearance": footprint_clearance,
        "raceline_series": raceline_series,
    }


def write_csv(path, rows):
    if not rows:
        return
    fields = []
    seen = set()
    for row in rows:
        for field in row:
            if field not in seen:
                fields.append(field)
                seen.add(field)
    with Path(path).open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_turn_csv(path, results):
    rows = []
    for result in results:
        for turn in result["turns"]:
            row = {"run": result["name"]}
            row.update(turn)
            rows.append(row)
    if rows:
        write_csv(path, rows)


def write_lap_csv(path, results):
    rows = []
    for result in results:
        for lap in result.get("laps", []):
            row = {"run": result["name"]}
            row.update(lap)
            rows.append(row)
    if rows:
        write_csv(path, rows)


def plot_stride(length, max_points=8000):
    if length <= max_points:
        return 1
    return int(math.ceil(float(length) / float(max_points)))


def plot_trajectory(out_dir, track, results):
    plt.rcParams["agg.path.chunksize"] = 10000
    plt.figure(figsize=(9, 7))
    plt.plot(track["x"], track["y"], color="black", linewidth=1.5, label="centerline")
    for result in results:
        odom = result["odom"]
        if odom.size:
            stride = plot_stride(len(odom))
            plt.plot(odom[::stride, 1], odom[::stride, 2], linewidth=1.2, label=result["name"].replace("20260707_071034_racing_fix_", ""))
    plt.axis("equal")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Spielberg trajectory")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "trajectory_xy.png", dpi=180)
    plt.close()


def plot_progress(out_dir, results):
    plt.figure(figsize=(10, 6))
    for result in results:
        odom = result["odom"]
        progress = result["progress"]
        if odom.size and progress.size:
            stride = plot_stride(min(len(progress), len(odom)))
            plt.plot(progress[::stride], odom[::stride, 3], linewidth=1.1, label=result["name"].replace("20260707_071034_racing_fix_", ""))
    plt.xlabel("travel progress [m]")
    plt.ylabel("odom speed [m/s]")
    plt.title("Speed over track progress")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "speed_vs_progress.png", dpi=180)
    plt.close()

    plt.figure(figsize=(10, 6))
    for result in results:
        progress = result["progress"]
        lateral = result["projection"].lateral
        if progress.size and lateral.size:
            stride = plot_stride(min(len(progress), len(lateral)))
            plt.plot(progress[::stride], lateral[::stride], linewidth=1.1, label=result["name"].replace("20260707_071034_racing_fix_", ""))
    plt.axhline(0.0, color="black", linewidth=0.8)
    plt.xlabel("travel progress [m]")
    plt.ylabel("signed lateral offset from centerline [m]")
    plt.title("Trajectory lateral position")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "lateral_offset_vs_progress.png", dpi=180)
    plt.close()


def plot_raceline_tracking(out_dir, results):
    selected = [r for r in results if r.get("raceline_series", {}).get("progress", np.asarray([])).size]
    if not selected:
        return
    plt.figure(figsize=(10, 6))
    for result in selected:
        series = result["raceline_series"]
        stride = plot_stride(len(series["progress"]))
        plt.plot(
            series["progress"][::stride],
            series["cross_track_error"][::stride],
            linewidth=1.1,
            label=result["name"],
        )
    plt.axhline(0.0, color="black", linewidth=0.8)
    plt.xlabel("travel progress [m]")
    plt.ylabel("raceline cross-track error [m]")
    plt.title("Actual to global raceline cross-track error")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "raceline_cross_track_error_vs_progress.png", dpi=180)
    plt.close()

    plt.figure(figsize=(10, 6))
    for result in selected:
        series = result["raceline_series"]
        stride = plot_stride(len(series["progress"]))
        plt.plot(
            series["progress"][::stride],
            series["heading_error"][::stride],
            linewidth=1.1,
            label=result["name"],
        )
    plt.axhline(0.0, color="black", linewidth=0.8)
    plt.xlabel("travel progress [m]")
    plt.ylabel("heading error [rad]")
    plt.title("Actual to global raceline heading error")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "raceline_heading_error_vs_progress.png", dpi=180)
    plt.close()


def plot_ac(out_dir, results):
    labels = [r["name"].replace("20260707_071034_racing_fix_", "") for r in results]
    counts = np.asarray(
        [
            [
                r["row"]["ac_level_0_count"],
                r["row"]["ac_level_1_count"],
                r["row"]["ac_level_2_count"],
                r["row"]["ac_level_3_count"],
            ]
            for r in results
        ],
        dtype=float,
    )
    if counts.size == 0:
        return
    totals = np.maximum(np.sum(counts, axis=1), 1.0)
    frac = counts / totals[:, None]
    bottom = np.zeros(len(labels))
    colors = ["#4c78a8", "#f58518", "#54a24b", "#e45756"]
    plt.figure(figsize=(10, 6))
    for i in range(4):
        plt.bar(np.arange(len(labels)), frac[:, i], bottom=bottom, label=f"L{i}", color=colors[i])
        bottom += frac[:, i]
    plt.xticks(np.arange(len(labels)), labels, rotation=35, ha="right", fontsize=8)
    plt.ylabel("fraction")
    plt.title("AC-ARPS intervention level distribution")
    plt.legend()
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "ac_level_distribution.png", dpi=180)
    plt.close()

    plt.figure(figsize=(10, 6))
    for result in results:
        ac = result["ac"]
        if ac.size:
            plt.plot(ac[:, 0], ac[:, 9], linewidth=1.0, label=result["name"].replace("20260707_071034_racing_fix_", ""))
    plt.xlabel("time [s]")
    plt.ylabel("conformal margin q [m]")
    plt.title("Adaptive conformal margin")
    plt.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "ac_conformal_margin.png", dpi=180)
    plt.close()


def plot_racing_debug(out_dir, results):
    selected = [r for r in results if r["racing"].size]
    if not selected:
        return
    plt.figure(figsize=(10, 7))
    ax1 = plt.subplot(3, 1, 1)
    ax2 = plt.subplot(3, 1, 2, sharex=ax1)
    ax3 = plt.subplot(3, 1, 3, sharex=ax1)
    for result in selected:
        racing = result["racing"]
        label = result["name"].replace("20260707_071034_racing_fix_", "")
        ax1.plot(racing[:, 0], racing[:, 1 + 4], linewidth=1.0, label=label)
        ax2.plot(racing[:, 0], racing[:, 1 + 3], linewidth=1.0)
        ax3.plot(racing[:, 0], racing[:, 1 + 1], linewidth=1.0)
    ax1.set_ylabel("target bias [m]")
    ax2.set_ylabel("curvature [1/m]")
    ax3.set_ylabel("confidence")
    ax3.set_xlabel("time [s]")
    ax1.set_title("Local racing-line debug")
    ax1.legend(fontsize=7, loc="best")
    plt.tight_layout()
    plt.savefig(Path(out_dir) / "racing_line_debug.png", dpi=180)
    plt.close()


def plot_corner_details(out_dir, results):
    corner_dir = Path(out_dir) / "corners"
    corner_dir.mkdir(parents=True, exist_ok=True)
    for result in results:
        odom = result["odom"]
        progress = result["progress"]
        projection = result["projection"]
        if not result["turns"] or not odom.size or not progress.size:
            continue
        safe_name = result["name"].replace("/", "_")
        for turn in result["turns"]:
            start = turn["progress_start_m"]
            end = turn["progress_end_m"]
            mask = (progress >= start) & (progress <= end)
            if np.count_nonzero(mask) < 4:
                continue
            p = progress[mask] - start
            lateral = projection.lateral[mask]
            speed = odom[mask, 3]
            clearance = projection.clearance[mask]
            curvature = projection.curvature[mask]

            fig, axes = plt.subplots(4, 1, figsize=(9, 8), sharex=True)
            axes[0].plot(p, lateral, color="#4c78a8", linewidth=1.4)
            axes[0].axhline(0.0, color="black", linewidth=0.8)
            axes[0].set_ylabel("lateral [m]")
            axes[0].set_title(
                f"{result['name']} turn {turn['turn_index']} "
                f"valid={turn['phase_sequence_valid']}"
            )

            axes[1].plot(p, speed, color="#f58518", linewidth=1.4)
            axes[1].set_ylabel("speed [m/s]")

            axes[2].plot(p, clearance, color="#54a24b", linewidth=1.4)
            axes[2].axhline(0.40, color="#e45756", linestyle="--", linewidth=0.9)
            axes[2].set_ylabel("clearance [m]")

            axes[3].plot(p, curvature, color="#b279a2", linewidth=1.2)
            axes[3].axhline(0.0, color="black", linewidth=0.8)
            axes[3].set_ylabel("curvature")
            axes[3].set_xlabel("corner progress [m]")

            for ax in axes:
                ax.grid(True, alpha=0.25)
            fig.tight_layout()
            fig.savefig(
                corner_dir / f"{safe_name}_turn_{int(turn['turn_index']):02d}.png",
                dpi=160,
            )
            plt.close(fig)


def write_report(path, rows):
    wanted = [
        "run",
        "duration_s",
        "drive_speed_mean_mps",
        "drive_speed_max_mps",
        "first_lap_time_s",
        "mean_lap_time_s",
        "lap_time_std_s",
        "lap_time_ci95_low_s",
        "lap_time_ci95_high_s",
        "fastest_lap_time_s",
        "valid_lap_count",
        "completion_rate",
        "drive_steering_rate_rms_radps",
        "drive_steering_rate_abs_p95_radps",
        "drive_steering_rate_abs_p99_radps",
        "drive_steering_jerk_rms_radps2",
        "drive_steering_jerk_abs_p95_radps2",
        "drive_steering_jerk_abs_p99_radps2",
        "drive_steering_zero_crossings_per_s",
        "odom_speed_mean_mps",
        "odom_speed_p05_mps",
        "odom_speed_p50_mps",
        "odom_speed_p95_mps",
        "odom_speed_max_mps",
        "progress_m",
        "laps_completed",
        "minimum_footprint_clearance_m",
        "clearance_P01_m",
        "clearance_P05_m",
        "clearance_mean_m",
        "straight_lateral_oscillation_p2p_m",
        "straight_lateral_RMS_m",
        "straight_lateral_P95_m",
        "straight_steering_zero_crossings_per_s",
        "actual_to_raceline_cross_track_error_RMS",
        "actual_to_raceline_cross_track_error_P95",
        "actual_to_raceline_heading_error_RMS",
        "actual_to_raceline_heading_error_P95",
        "candidate_switches_per_s",
        "gap_switches_per_s",
        "advisor_used_rate",
        "advisor_rejected_rate",
        "turn_oio_score_mean_m",
        "turn_oio_valid_rate",
        "turn_apex_inside_mean_m",
        "turn_exit_speed_mean_mps",
        "ac_level_1_count",
        "ac_level_2_count",
        "ac_level_3_count",
        "ac_speed_cap_rate",
        "ac_risk_applied_rate",
        "ac_suggested_steer_delta_abs_max_rad",
        "ac_selected_residual_count",
        "ac_selected_residual_sign_switches_per_s",
        "ac_l2_rate",
        "ac_prediction_error_p95_m",
        "ac_q_max_m",
        "racing_enabled_rate",
        "racing_bias_abs_p95_m",
        "racing_local_min_clearance_m",
        "racing_entry_phase_rate",
        "racing_apex_phase_rate",
        "racing_exit_phase_rate",
        "racing_angle_delta_abs_p95_rad",
        "racing_fallback_rate",
        "racing_w_racing_mean",
        "racing_detected_corner_switches_per_s",
        "racing_locked_corner_switches_per_s",
        "racing_phase_switches_per_s",
        "racing_target_sign_switches_per_s",
        "racing_final_target_sign_switches_per_s",
        "racing_fallback_switches_per_s",
        "racing_path_replan_rate_hz",
        "racing_path_valid_rate",
        "racing_controller_path_rate",
        "racing_controller_straight_hold_rate",
        "racing_actual_lateral_offset_abs_p95_m",
        "racing_state_prepare_rate",
        "racing_state_turn_in_rate",
        "racing_state_apex_rate",
        "racing_state_exit_rate",
        "adaptive_candidate_invalid_rate",
        "adaptive_emergency_rate",
        "adaptive_stopping_margin_min_m",
        "adaptive_stopping_margin_p01_m",
        "adaptive_negative_stopping_margin_rate",
        "adaptive_longest_negative_margin_duration_s",
        "adaptive_final_speed_p05_mps",
        "adaptive_final_speed_p50_mps",
        "adaptive_final_speed_p95_mps",
        "adaptive_final_speed_max_mps",
        "adaptive_reason_hard_rate",
        "adaptive_reason_curvature_rate",
        "adaptive_reason_clearance_rate",
        "adaptive_reason_stopping_rate",
        "adaptive_reason_stability_rate",
        "adaptive_reason_invalid_clearance_rate",
        "adaptive_target_angle_delta_p95_rad",
        "adaptive_target_angle_rate_p95_radps",
        "adaptive_dynamic_half_angle_p95_deg",
        "adaptive_direction_clearance_min_m",
        "adaptive_conservative_direction_clearance_min_m",
        "target_angle_delta_abs_p95_rad",
        "target_angle_delta_abs_p99_rad",
        "target_angle_rate_abs_p95_radps",
        "target_angle_rate_abs_p99_radps",
        "direction_clearance_drop_rate_p95_mps",
        "direction_clearance_drop_rate_p99_mps",
        "negative_margin_target_angle_rate_correlation",
        "longitudinal_acceleration_abs_p95_mps2",
        "longitudinal_acceleration_abs_p99_mps2",
        "longitudinal_jerk_abs_p95_mps3",
        "longitudinal_jerk_abs_p99_mps3",
    ]
    lines = ["# Racing Validation Summary", ""]
    lines.append("| " + " | ".join(wanted) + " |")
    lines.append("| " + " | ".join(["---"] * len(wanted)) + " |")
    for row in rows:
        vals = []
        for key in wanted:
            value = row.get(key, "")
            if isinstance(value, float):
                vals.append("" if math.isnan(value) else f"{value:.3f}")
            else:
                vals.append(str(value))
        lines.append("| " + " | ".join(vals) + " |")
    lines.append("")
    lines.append("Debug arrays preserve the original first 12 AC-ARPS fields; new fields are appended.")
    Path(path).write_text("\n".join(lines))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bags", nargs="+", required=True)
    parser.add_argument("--centerline", required=True)
    parser.add_argument("--raceline", default="")
    parser.add_argument("--vehicle-width", type=float, default=0.29)
    parser.add_argument("--vehicle-length", type=float, default=0.50)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    track = load_centerline(args.centerline)
    raceline = load_raceline(args.raceline) if args.raceline else None
    bag_dirs = [Path(p) for p in args.bags]
    bag_dirs = [p for p in bag_dirs if p.is_dir()]
    bag_dirs.sort(key=lambda p: p.name)
    if not bag_dirs:
        raise SystemExit("no bag directories found")

    results = []
    for bag in bag_dirs:
        print(f"analyzing {bag}")
        results.append(
            summarize_run(
                bag,
                track,
                raceline=raceline,
                vehicle_width=args.vehicle_width,
                vehicle_length=args.vehicle_length,
            )
        )

    rows = [r["row"] for r in results]
    write_csv(out_dir / "summary.csv", rows)
    (out_dir / "summary.json").write_text(json.dumps(rows, indent=2, sort_keys=True))
    write_lap_csv(out_dir / "lap_metrics.csv", results)
    write_turn_csv(out_dir / "turn_metrics.csv", results)
    write_report(out_dir / "report.md", rows)
    plot_trajectory(out_dir, track, results)
    plot_progress(out_dir, results)
    plot_raceline_tracking(out_dir, results)
    plot_ac(out_dir, results)
    plot_racing_debug(out_dir, results)
    plot_corner_details(out_dir, results)
    print(f"wrote {out_dir}")


if __name__ == "__main__":
    main()
