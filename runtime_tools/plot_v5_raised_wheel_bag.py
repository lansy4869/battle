#!/usr/bin/env python3
"""Create a publication-quality diagnostic figure from a v5 rosbag.

The figure is intentionally designed for a raised-wheel experiment. It does
not plot odometry as a physical trajectory, because wheel-only odometry while
the chassis is suspended is not a valid global path.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sqlite3

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


COLORS = {
    "blue": "#0072B2",
    "orange": "#E69F00",
    "green": "#009E73",
    "red": "#D55E00",
    "purple": "#CC79A7",
    "gray": "#6B7280",
    "black": "#202124",
}

ADAPTIVE_REASON_NAMES = {
    6: "invalid_clearance",
}

ADAPTIVE_REASON_LABELS_ZH = {
    "invalid_clearance": "净空无效",
}


class SQLiteRosbag:
    """Minimal read-only ROS 2 SQLite bag reader with CDR deserialization."""

    def __init__(self, path):
        self.path = Path(path).resolve()
        self.connection = sqlite3.connect(
            "file:%s?mode=ro" % self.path,
            uri=True,
        )
        self.topics = {
            str(name): {
                "id": int(topic_id),
                "type": str(type_name),
            }
            for topic_id, name, type_name in self.connection.execute(
                "SELECT id, name, type FROM topics"
            )
        }
        self._message_types = {}

    def close(self):
        self.connection.close()

    def integrity_check(self):
        return str(
            self.connection.execute("PRAGMA integrity_check").fetchone()[0]
        )

    def database_summary(self):
        count, data_bytes, minimum, maximum = self.connection.execute(
            "SELECT COUNT(*), COALESCE(SUM(LENGTH(data)), 0), "
            "MIN(timestamp), MAX(timestamp) FROM messages"
        ).fetchone()
        return {
            "message_count": int(count),
            "serialized_data_bytes": int(data_bytes),
            "minimum_timestamp_ns": None if minimum is None else int(minimum),
            "maximum_timestamp_ns": None if maximum is None else int(maximum),
        }

    def topic_counts(self):
        return {
            str(name): int(count)
            for name, count in self.connection.execute(
                "SELECT topics.name, COUNT(messages.id) "
                "FROM topics LEFT JOIN messages "
                "ON messages.topic_id = topics.id "
                "GROUP BY topics.id ORDER BY topics.name"
            )
        }

    def topic_timestamps_ns(self, name):
        if name not in self.topics:
            raise KeyError("topic is not present in bag: %s" % name)
        topic_id = self.topics[name]["id"]
        return np.asarray(
            [
                int(row[0])
                for row in self.connection.execute(
                    "SELECT timestamp FROM messages "
                    "WHERE topic_id = ? ORDER BY timestamp",
                    (topic_id,),
                )
            ],
            dtype=np.int64,
        )

    def read_topic(self, name):
        if name not in self.topics:
            raise KeyError("topic is not present in bag: %s" % name)
        topic = self.topics[name]
        type_name = topic["type"]
        if type_name not in self._message_types:
            self._message_types[type_name] = get_message(type_name)
        message_type = self._message_types[type_name]
        return [
            (
                int(timestamp_ns) * 1.0e-9,
                deserialize_message(bytes(data), message_type),
            )
            for timestamp_ns, data in self.connection.execute(
                "SELECT timestamp, data FROM messages "
                "WHERE topic_id = ? ORDER BY timestamp",
                (topic["id"],),
            )
        ]


def resolve_database(path):
    candidate = Path(path).expanduser().resolve()
    if candidate.is_file() and candidate.suffix == ".db3":
        return candidate
    if not candidate.is_dir():
        raise FileNotFoundError("bag path does not exist: %s" % candidate)
    databases = sorted(candidate.glob("*.db3"))
    if len(databases) != 1:
        raise RuntimeError(
            "expected exactly one .db3 file under %s, found %d"
            % (candidate, len(databases))
        )
    return databases[0]


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def longest_true_run(times, values, maximum_gap_s=0.25):
    """Return the longest contiguous true interval as (start, end)."""
    times = np.asarray(times, dtype=float)
    values = np.asarray(values, dtype=bool)
    if times.size != values.size or times.size == 0:
        raise ValueError("boolean state series is empty or malformed")
    runs = []
    start = None
    previous = None
    for timestamp, value in zip(times, values):
        if value:
            if (
                start is None
                or previous is None
                or timestamp - previous > maximum_gap_s
            ):
                if start is not None and previous is not None:
                    runs.append((start, previous))
                start = timestamp
            previous = timestamp
        elif start is not None:
            runs.append((start, previous))
            start = None
            previous = None
    if start is not None and previous is not None:
        runs.append((start, previous))
    if not runs:
        raise RuntimeError("bag contains no armed interval")
    return max(runs, key=lambda run: run[1] - run[0])


def previous_hold(source_times, source_values, target_times):
    """Sample a step-like source at target timestamps using zero-order hold."""
    source_times = np.asarray(source_times, dtype=float)
    source_values = np.asarray(source_values, dtype=float)
    target_times = np.asarray(target_times, dtype=float)
    indices = np.searchsorted(source_times, target_times, side="right") - 1
    output = np.full(target_times.shape, np.nan, dtype=float)
    valid = indices >= 0
    output[valid] = source_values[indices[valid]]
    return output


def boolean_intervals(times, mask, lower, upper):
    """Convert sampled boolean evidence into merged display intervals."""
    times = np.asarray(times, dtype=float)
    mask = np.asarray(mask, dtype=bool)
    if times.size == 0 or not np.any(mask):
        return []
    typical_step = (
        float(np.median(np.diff(times))) if times.size > 1 else 0.1
    )
    typical_step = max(typical_step, 1.0e-3)
    intervals = []
    index = 0
    while index < times.size:
        if not mask[index]:
            index += 1
            continue
        end_index = index
        while (
            end_index + 1 < times.size
            and mask[end_index + 1]
            and times[end_index + 1] - times[end_index]
            <= 1.75 * typical_step
        ):
            end_index += 1
        start = max(lower, times[index] - 0.5 * typical_step)
        end = min(upper, times[end_index] + 0.5 * typical_step)
        intervals.append((start, end))
        index = end_index + 1
    return intervals


def active_report_window(candidate_timestamps_ns, report_mtime_ns, duration_s):
    """Align a probe window to the last candidate frame before its report."""
    candidate_timestamps_ns = np.asarray(candidate_timestamps_ns, dtype=np.int64)
    eligible = candidate_timestamps_ns[
        candidate_timestamps_ns <= int(report_mtime_ns)
    ]
    if eligible.size == 0:
        raise RuntimeError(
            "active report predates every /drive_v5_shadow candidate frame"
        )
    duration_ns = int(round(float(duration_s) * 1.0e9))
    if duration_ns <= 0:
        raise ValueError("active duration must be positive")
    sample_end_ns = int(eligible[-1])
    return sample_end_ns - duration_ns, sample_end_ns


def finite_statistics(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return None
    return {
        "count": int(values.size),
        "minimum": float(np.min(values)),
        "p05": float(np.percentile(values, 5)),
        "median": float(np.median(values)),
        "mean": float(np.mean(values)),
        "p95": float(np.percentile(values, 95)),
        "maximum": float(np.max(values)),
    }


def scalar_series(messages, extractor, start, end):
    selected = [
        (timestamp - start, float(extractor(message)))
        for timestamp, message in messages
        if start <= timestamp <= end
    ]
    if not selected:
        return np.array([], dtype=float), np.array([], dtype=float)
    return (
        np.asarray([item[0] for item in selected], dtype=float),
        np.asarray([item[1] for item in selected], dtype=float),
    )


def scan_series(messages, start, end):
    times = []
    minimum_ranges = []
    front_ranges = []
    finite_counts = []
    for timestamp, message in messages:
        if not start <= timestamp <= end:
            continue
        ranges = np.asarray(message.ranges, dtype=float)
        angles = float(message.angle_min) + np.arange(ranges.size) * float(
            message.angle_increment
        )
        valid = np.isfinite(ranges) & (ranges > 0.0)
        if not np.any(valid):
            continue
        front = valid & (np.abs(angles) <= math.radians(6.0))
        times.append(timestamp - start)
        minimum_ranges.append(float(np.min(ranges[valid])))
        front_ranges.append(
            float(np.min(ranges[front])) if np.any(front) else math.nan
        )
        finite_counts.append(int(np.count_nonzero(valid)))
    return {
        "time_s": np.asarray(times, dtype=float),
        "minimum_range_m": np.asarray(minimum_ranges, dtype=float),
        "front_minimum_m": np.asarray(front_ranges, dtype=float),
        "finite_count": np.asarray(finite_counts, dtype=float),
    }


def adaptive_series(messages, start, end):
    rows = []
    for timestamp, message in messages:
        if not start <= timestamp <= end:
            continue
        data = np.asarray(message.data, dtype=float)
        if data.size < 17:
            continue

        def value(index):
            return data[index] if index < data.size else math.nan

        rows.append(
            (
                timestamp - start,
                value(8),
                value(10),
                value(11),
                value(12),
                value(13),
                value(14),
                value(16),
                value(22),
                value(30),
                value(31),
                value(34),
                value(36),
            )
        )
    if not rows:
        raise RuntimeError("adaptive_speed_debug has no usable rows")
    matrix = np.asarray(rows, dtype=float)
    return {
        "time_s": matrix[:, 0],
        "final_speed_mps": matrix[:, 1],
        "minimum_clearance_m": matrix[:, 2],
        "front_clearance_m": matrix[:, 3],
        "required_stopping_distance_m": matrix[:, 4],
        "reason_code": matrix[:, 5],
        "candidate_valid": matrix[:, 6],
        "emergency": matrix[:, 7],
        "stopping_margin_m": matrix[:, 8],
        "recovery_active": matrix[:, 9],
        "recovery_speed_mps": matrix[:, 10],
        "recovery_minimum_clearance_m": matrix[:, 11],
        "recovery_reason_code": matrix[:, 12],
    }


def configure_matplotlib():
    cjk_font_path = Path(
        "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc"
    )
    selected = None
    if cjk_font_path.exists():
        entries = font_manager.createFontList([str(cjk_font_path)])
        known_files = {
            Path(entry.fname).resolve()
            for entry in font_manager.fontManager.ttflist
            if entry.fname
        }
        if cjk_font_path.resolve() not in known_files:
            font_manager.fontManager.ttflist.extend(entries)
        if entries:
            selected = entries[0].name

    available = {font.name for font in font_manager.fontManager.ttflist}
    preferred = (
        "Noto Serif CJK SC",
        "Noto Serif CJK JP",
        "Noto Sans CJK SC",
        "DejaVu Serif",
    )
    if selected is None:
        selected = next((name for name in preferred if name in available), None)
    if selected is None:
        selected = "DejaVu Sans"
    plt.rcParams.update(
        {
            "font.family": selected,
            "font.size": 7.4,
            "axes.titlesize": 8.2,
            "axes.labelsize": 7.8,
            "legend.fontsize": 6.4,
            "xtick.labelsize": 7.0,
            "ytick.labelsize": 7.0,
            "axes.linewidth": 0.7,
            "lines.linewidth": 1.05,
            "grid.linewidth": 0.45,
            "grid.alpha": 0.28,
            "axes.unicode_minus": False,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.facecolor": "white",
        }
    )
    return selected


def add_zero_spans(axis, intervals):
    for start, end in intervals:
        axis.axvspan(
            start,
            end,
            color=COLORS["red"],
            alpha=0.075,
            linewidth=0.0,
            zorder=0,
        )


def panel_label(axis, label):
    axis.text(
        0.01,
        1.025,
        label,
        transform=axis.transAxes,
        ha="left",
        va="bottom",
        fontweight="bold",
        fontsize=8.3,
    )


def combine_legend(axis, secondary=None, **kwargs):
    handles, labels = axis.get_legend_handles_labels()
    if secondary is not None:
        secondary_handles, secondary_labels = (
            secondary.get_legend_handles_labels()
        )
        handles += secondary_handles
        labels += secondary_labels
    return axis.legend(handles, labels, **kwargs)


def build_figure(data, metrics, output_prefix, dpi):
    metrics["matplotlib_font"] = configure_matplotlib()
    figure, axes = plt.subplots(2, 2, figsize=(7.25, 5.55))
    speed_axis, steering_axis, scan_axis, clearance_axis = axes.ravel()
    duration = float(metrics["sample_window_s"])
    ticks = np.arange(0.0, duration + 0.1, 10.0)

    for axis in axes.ravel():
        axis.set_xlim(0.0, duration)
        axis.set_xticks(ticks)
        axis.grid(True, color="#9CA3AF")
        axis.set_axisbelow(True)
        axis.tick_params(direction="in", length=2.8, width=0.6)
        axis.spines["top"].set_visible(False)
        axis.spines["right"].set_visible(False)

    command_limit = float(metrics["command_speed_limit_mps"])
    steering_limit = float(metrics["steering_limit_rad"])

    add_zero_spans(speed_axis, data["zero_intervals"])
    speed_axis.axhline(
        command_limit,
        color=COLORS["black"],
        linestyle=":",
        linewidth=0.85,
        label="%.2f m/s 命令上限" % command_limit,
        zorder=1,
    )
    speed_axis.step(
        data["candidate_time"],
        data["candidate_speed"],
        where="post",
        color=COLORS["blue"],
        linestyle="--",
        linewidth=1.0,
        label="v5 候选速度",
        zorder=3,
    )
    speed_axis.step(
        data["guard_time"],
        data["guard_speed"],
        where="post",
        color=COLORS["orange"],
        linewidth=0.85,
        alpha=0.86,
        label="Guard 授权输出",
        zorder=2,
    )
    speed_axis.plot(
        data["vesc_time"],
        data["vesc_speed_mps"],
        color=COLORS["green"],
        linewidth=0.85,
        alpha=0.82,
        label="VESC 架空轮等效速度",
        zorder=4,
    )
    speed_axis.set_ylim(
        -0.12,
        max(
            command_limit + 0.18,
            metrics["measured_speed"]["maximum"] + 0.05,
        ),
    )
    speed_axis.set_ylabel("速度 [m/s]")
    speed_axis.set_title("速度链路与架空轮响应", pad=8)
    panel_label(speed_axis, "(a)")
    speed_axis.legend(
        loc="lower right",
        frameon=True,
        framealpha=0.94,
        edgecolor="#D1D5DB",
        ncol=2,
        columnspacing=0.8,
        handlelength=2.3,
        fontsize=6.1,
    )
    speed_axis.text(
        0.018,
        0.95,
        "正速度候选 %.1f%%；架空轮等效峰值 %.3f m/s"
        % (
            100.0 * metrics["candidate_positive_rate"],
            metrics["measured_speed"]["maximum"],
        ),
        transform=speed_axis.transAxes,
        ha="left",
        va="top",
        fontsize=6.35,
        bbox={
            "boxstyle": "round,pad=0.25",
            "facecolor": "white",
            "edgecolor": "#D1D5DB",
            "alpha": 0.92,
        },
    )

    steering_axis.axhspan(
        steering_limit,
        0.5,
        color=COLORS["orange"],
        alpha=0.055,
        linewidth=0.0,
    )
    steering_axis.axhspan(
        -0.5,
        -steering_limit,
        color=COLORS["orange"],
        alpha=0.055,
        linewidth=0.0,
    )
    steering_axis.step(
        data["candidate_time"],
        data["candidate_steering"],
        where="post",
        color=COLORS["gray"],
        linewidth=0.85,
        linestyle="--",
        label="v5 候选转角",
    )
    steering_axis.step(
        data["guard_time"],
        data["guard_steering"],
        where="post",
        color=COLORS["blue"],
        linewidth=1.0,
        label="Guard 限幅转角",
    )
    steering_axis.axhline(
        steering_limit,
        color=COLORS["orange"],
        linestyle=":",
        linewidth=0.8,
        label="Guard 硬限幅 ±%.2f rad" % steering_limit,
    )
    steering_axis.axhline(
        -steering_limit,
        color=COLORS["orange"],
        linestyle=":",
        linewidth=0.8,
    )
    candidate_abs_max = max(
        abs(metrics["candidate_steering"]["minimum"]),
        abs(metrics["candidate_steering"]["maximum"]),
    )
    steering_axis.set_ylim(
        -max(0.45, candidate_abs_max + 0.03),
        max(0.45, candidate_abs_max + 0.03),
    )
    steering_axis.set_ylabel("转角 [rad]")
    steering_axis.set_title("候选转角与硬安全限幅", pad=8)
    panel_label(steering_axis, "(b)")
    steering_axis.legend(
        loc="lower right",
        frameon=True,
        framealpha=0.94,
        edgecolor="#D1D5DB",
        fontsize=6.15,
    )
    steering_axis.text(
        0.018,
        0.95,
        "候选越限 %.1f%%；Guard 越限 %.1f%%\n电压 %.1f–%.1f V；故障码 %s"
        % (
            100.0 * metrics["candidate_steering_limit_exceed_rate"],
            100.0 * metrics["guard_steering_limit_violation_rate"],
            metrics["voltage"]["minimum"],
            metrics["voltage"]["maximum"],
            ",".join(str(code) for code in metrics["fault_codes"]),
        ),
        transform=steering_axis.transAxes,
        ha="left",
        va="top",
        fontsize=6.35,
        bbox={
            "boxstyle": "round,pad=0.25",
            "facecolor": "white",
            "edgecolor": "#D1D5DB",
            "alpha": 0.92,
        },
    )

    scan_axis.plot(
        data["raw_scan"]["time_s"],
        data["raw_scan"]["minimum_range_m"],
        color=COLORS["red"],
        linewidth=0.82,
        alpha=0.74,
        label="原始扫描最小距离",
    )
    scan_axis.plot(
        data["filtered_scan"]["time_s"],
        data["filtered_scan"]["minimum_range_m"],
        color=COLORS["blue"],
        linewidth=1.0,
        label="过滤后最小距离",
    )
    scan_axis.axhline(
        metrics["self_filter_radius_m"],
        color=COLORS["black"],
        linestyle=":",
        linewidth=0.85,
        label="架空自车滤波半径",
    )
    scan_upper = max(
        0.52,
        metrics["raw_scan_minimum"]["maximum"] + 0.03,
        metrics["filtered_scan_minimum"]["maximum"] + 0.03,
    )
    scan_axis.set_ylim(0.0, scan_upper)
    scan_axis.set_xlabel("有效窗口时间 [s]")
    scan_axis.set_ylabel("距离 [m]")
    scan_axis.set_title("激光自车回波过滤证据", pad=8)
    panel_label(scan_axis, "(c)")
    masked_axis = scan_axis.twinx()
    masked_axis.fill_between(
        data["masked_time"],
        0.0,
        data["masked_count"],
        color=COLORS["gray"],
        alpha=0.14,
        linewidth=0.0,
        label="每帧屏蔽波束数",
    )
    masked_axis.set_ylim(
        0.0,
        max(1.0, metrics["masked_beam_count"]["maximum"] * 1.08),
    )
    masked_axis.set_ylabel("")
    masked_axis.tick_params(
        axis="y",
        colors=COLORS["gray"],
        direction="in",
        length=2.8,
        width=0.6,
        labelsize=6.4,
    )
    masked_axis.spines["top"].set_visible(False)
    combine_legend(
        scan_axis,
        masked_axis,
        loc="upper right",
        frameon=True,
        framealpha=0.94,
        edgecolor="#D1D5DB",
        ncol=2,
        columnspacing=0.7,
        handlelength=2.0,
        fontsize=5.8,
    )
    scan_axis.text(
        0.018,
        0.05,
        "原始最小 %.3f m；过滤后最小 %.3f m"
        % (
            metrics["raw_scan_minimum"]["minimum"],
            metrics["filtered_scan_minimum"]["minimum"],
        ),
        transform=scan_axis.transAxes,
        ha="left",
        va="bottom",
        fontsize=6.25,
        bbox={
            "boxstyle": "round,pad=0.23",
            "facecolor": "white",
            "edgecolor": "#D1D5DB",
            "alpha": 0.92,
        },
    )

    adaptive_time = data["adaptive"]["time_s"]
    recovery_active = data["adaptive"]["recovery_active"] > 0.5
    clearance_axis.fill_between(
        adaptive_time,
        0.012,
        0.032,
        where=recovery_active,
        step="post",
        transform=clearance_axis.get_xaxis_transform(),
        color=COLORS["green"],
        alpha=0.52,
        linewidth=0.0,
        zorder=5,
    )
    clearance_axis.fill_between(
        data["candidate_time"],
        0.036,
        0.056,
        where=data["candidate_speed"]
        <= float(metrics["zero_speed_threshold_mps"]),
        step="post",
        transform=clearance_axis.get_xaxis_transform(),
        color=COLORS["red"],
        alpha=0.46,
        linewidth=0.0,
        zorder=5,
    )
    clearance_axis.plot(
        adaptive_time,
        data["adaptive"]["minimum_clearance_m"],
        color=COLORS["red"],
        linewidth=0.9,
        label="算法预测最小净空",
        zorder=3,
    )
    recovery_clearance = np.where(
        recovery_active,
        data["adaptive"]["recovery_minimum_clearance_m"],
        np.nan,
    )
    clearance_axis.plot(
        adaptive_time,
        recovery_clearance,
        color=COLORS["blue"],
        linewidth=0.85,
        alpha=0.78,
        label="恢复候选最小净空",
        zorder=2,
    )
    clearance_axis.axhline(
        metrics["main_clearance_threshold_m"],
        color=COLORS["orange"],
        linestyle=":",
        linewidth=0.8,
    )
    clearance_axis.axhline(
        metrics["recovery_clearance_threshold_m"],
        color=COLORS["purple"],
        linestyle="--",
        linewidth=0.8,
    )
    finite_recovery_clearance = recovery_clearance[
        np.isfinite(recovery_clearance)
    ]
    clearance_values = data["adaptive"]["minimum_clearance_m"]
    clearance_minimum = min(
        0.0,
        float(np.nanmin(clearance_values)),
        (
            float(np.min(finite_recovery_clearance))
            if finite_recovery_clearance.size
            else 0.0
        ),
    )
    clearance_maximum = max(
        metrics["recovery_clearance_threshold_m"],
        float(np.nanmax(clearance_values)),
        (
            float(np.max(finite_recovery_clearance))
            if finite_recovery_clearance.size
            else 0.0
        ),
    )
    clearance_axis.set_ylim(clearance_minimum - 0.012, clearance_maximum + 0.015)
    clearance_axis.set_xlabel("有效窗口时间 [s]")
    clearance_axis.set_ylabel("预测净空 [m]")
    clearance_axis.set_title("预测净空与恢复状态（架空诊断）", pad=8)
    panel_label(clearance_axis, "(d)")
    clearance_axis.legend(
        loc="upper right",
        frameon=True,
        framealpha=0.94,
        edgecolor="#D1D5DB",
        ncol=1,
        columnspacing=0.8,
        handlelength=2.1,
        fontsize=5.8,
    )
    clearance_axis.text(
        duration - 0.5,
        metrics["main_clearance_threshold_m"],
        "主路径门 %.2f m" % metrics["main_clearance_threshold_m"],
        ha="right",
        va="bottom",
        fontsize=5.3,
        color=COLORS["orange"],
    )
    clearance_axis.text(
        duration - 0.5,
        metrics["recovery_clearance_threshold_m"],
        "恢复门 %.2f m" % metrics["recovery_clearance_threshold_m"],
        ha="right",
        va="bottom",
        fontsize=5.3,
        color=COLORS["purple"],
    )
    clearance_axis.text(
        0.018,
        0.95,
        "%s %.1f%%；候选有效 %.1f%%\n紧急状态 %.1f%%；恢复激活 %.1f%%"
        % (
            metrics["adaptive_primary_reason_label_zh"],
            100.0 * metrics["adaptive_primary_reason_rate"],
            100.0 * metrics["adaptive_candidate_valid_rate"],
            100.0 * metrics["adaptive_emergency_rate"],
            100.0 * metrics["adaptive_recovery_active_rate"],
        ),
        transform=clearance_axis.transAxes,
        ha="left",
        va="top",
        fontsize=6.0,
        bbox={
            "boxstyle": "round,pad=0.23",
            "facecolor": "white",
            "edgecolor": "#D1D5DB",
            "alpha": 0.92,
        },
    )

    figure.suptitle(
        "冻结 v5：%.2f m/s 命令上限架空轮 60 s 验证"
        % command_limit,
        fontsize=9.6,
        fontweight="bold",
        y=0.992,
    )
    figure.text(
        0.5,
        0.008,
        (
            "架空工装数据不代表实车轨迹或地面避障性能；"
            "红/绿窄带分别表示零速候选与恢复激活。"
        ),
        ha="center",
        va="bottom",
        fontsize=7.1,
        color="#4B5563",
    )
    figure.subplots_adjust(
        left=0.083,
        right=0.917,
        bottom=0.105,
        top=0.922,
        hspace=0.35,
        wspace=0.37,
    )

    prefix = Path(output_prefix)
    png_path = Path(str(prefix) + ".png")
    pdf_path = Path(str(prefix) + ".pdf")
    figure.savefig(png_path, dpi=int(dpi), bbox_inches="tight")
    figure.savefig(pdf_path, bbox_inches="tight")
    plt.close(figure)
    return png_path, pdf_path


def create_outputs(parsed):
    database_path = resolve_database(parsed.bag)
    output_prefix = Path(parsed.output_prefix).expanduser().resolve()
    output_prefix.parent.mkdir(parents=True, exist_ok=True)
    output_paths = [
        Path(str(output_prefix) + ".png"),
        Path(str(output_prefix) + ".pdf"),
        Path(str(output_prefix) + "_metrics.json"),
    ]
    if not parsed.force:
        existing = [path for path in output_paths if path.exists()]
        if existing:
            raise FileExistsError(
                "refusing to overwrite existing output(s): %s"
                % ", ".join(str(path) for path in existing)
            )

    bag = SQLiteRosbag(database_path)
    try:
        integrity = bag.integrity_check()
        database_summary = bag.database_summary()
        if integrity != "ok" or database_summary["message_count"] <= 0:
            raise RuntimeError(
                "invalid bag: integrity=%s messages=%d"
                % (integrity, database_summary["message_count"])
            )

        candidate_messages = bag.read_topic("/drive_v5_shadow")
        active_report = None
        active_report_path = None
        if parsed.active_report:
            active_report_path = Path(parsed.active_report).expanduser().resolve()
            if not active_report_path.is_file():
                raise FileNotFoundError(
                    "active report does not exist: %s" % active_report_path
                )
            active_report = json.loads(
                active_report_path.read_text(encoding="utf-8")
            )
            sample_start_ns, sample_end_ns = active_report_window(
                bag.topic_timestamps_ns("/drive_v5_shadow"),
                active_report_path.stat().st_mtime_ns,
                parsed.active_duration_s,
            )
            sample_window_selection = (
                "active_report_last_candidate_aligned"
            )
        else:
            sample_start_ns = None
            sample_end_ns = None
            sample_window_selection = "longest_armed_interval_tail"

        armed_messages = bag.read_topic("/v5_hardware_guard/armed")
        armed_times = np.asarray(
            [timestamp for timestamp, _message in armed_messages],
            dtype=float,
        )
        armed_values = np.asarray(
            [bool(message.data) for _timestamp, message in armed_messages],
            dtype=bool,
        )
        authorization_start, authorization_end = longest_true_run(
            armed_times,
            armed_values,
        )
        if authorization_end - authorization_start < parsed.active_duration_s:
            raise RuntimeError(
                "armed interval %.3f s is shorter than requested %.3f s"
                % (
                    authorization_end - authorization_start,
                    parsed.active_duration_s,
                )
            )
        if sample_end_ns is None:
            sample_end = authorization_end
            sample_start = sample_end - float(parsed.active_duration_s)
            sample_end_ns = int(round(sample_end * 1.0e9))
            sample_start_ns = int(round(sample_start * 1.0e9))
        else:
            sample_start = sample_start_ns * 1.0e-9
            sample_end = sample_end_ns * 1.0e-9
            if (
                sample_start < authorization_start - 0.1
                or sample_end > authorization_end + 0.1
            ):
                raise RuntimeError(
                    "active-report window is outside the armed interval"
                )

        candidate_time, candidate_speed = scalar_series(
            candidate_messages,
            lambda message: message.drive.speed,
            sample_start,
            sample_end,
        )
        _unused, candidate_steering = scalar_series(
            candidate_messages,
            lambda message: message.drive.steering_angle,
            sample_start,
            sample_end,
        )
        guard_messages = bag.read_topic("/v5_hw/ackermann_cmd")
        guard_time, guard_speed = scalar_series(
            guard_messages,
            lambda message: message.drive.speed,
            sample_start,
            sample_end,
        )
        _unused, guard_steering = scalar_series(
            guard_messages,
            lambda message: message.drive.steering_angle,
            sample_start,
            sample_end,
        )
        vesc_messages = bag.read_topic("/v5_hw/sensors/core")
        vesc_time, vesc_erpm = scalar_series(
            vesc_messages,
            lambda message: message.state.speed,
            sample_start,
            sample_end,
        )
        _unused, voltage = scalar_series(
            vesc_messages,
            lambda message: message.state.voltage_input,
            sample_start,
            sample_end,
        )
        fault_codes = sorted(
            {
                int(message.state.fault_code)
                for timestamp, message in vesc_messages
                if sample_start <= timestamp <= sample_end
            }
        )
        vesc_speed_mps = vesc_erpm / float(parsed.speed_to_erpm_gain)
        held_guard_speed = previous_hold(
            guard_time,
            guard_speed,
            vesc_time,
        )
        tracking_error = vesc_speed_mps - held_guard_speed

        raw_scan = scan_series(
            bag.read_topic("/scan_raw"),
            sample_start,
            sample_end,
        )
        filtered_scan = scan_series(
            bag.read_topic("/scan"),
            sample_start,
            sample_end,
        )
        masked_time, masked_count = scalar_series(
            bag.read_topic("/v5_hw/scan_self_masked_count"),
            lambda message: message.data,
            sample_start,
            sample_end,
        )
        adaptive = adaptive_series(
            bag.read_topic("/battle_fast2/adaptive_speed_debug"),
            sample_start,
            sample_end,
        )
        joy_messages = bag.read_topic("/joy")
        joy_active = [
            message
            for timestamp, message in joy_messages
            if sample_start <= timestamp <= sample_end
        ]
        status_messages = bag.read_topic("/v5_hardware_guard/status")
        active_status_values = sorted(
            {
                str(message.data)
                for timestamp, message in status_messages
                if sample_start <= timestamp <= sample_end
            }
        )

        zero_mask = candidate_speed <= float(parsed.zero_speed_threshold_mps)
        zero_intervals = boolean_intervals(
            candidate_time,
            zero_mask,
            0.0,
            float(parsed.active_duration_s),
        )
        finite_error = tracking_error[np.isfinite(tracking_error)]
        positive_count = int(np.count_nonzero(~zero_mask))
        candidate_count = int(candidate_speed.size)
        command_speed_limit = parsed.command_speed_limit_mps
        if command_speed_limit is None and active_report is not None:
            command_speed_limit = active_report.get(
                "qualified_max_speed_mps"
            )
        if command_speed_limit is None:
            command_speed_limit = 1.2
        command_speed_limit = float(command_speed_limit)
        steering_limit = float(parsed.steering_limit_rad)
        candidate_steering_exceed = (
            np.abs(candidate_steering) > steering_limit + 1.0e-9
        )
        guard_steering_violation = (
            np.abs(guard_steering) > steering_limit + 1.0e-6
        )

        finite_reason = adaptive["reason_code"][
            np.isfinite(adaptive["reason_code"])
        ]
        reason_codes, reason_counts = np.unique(
            finite_reason.astype(int),
            return_counts=True,
        )
        reason_count_map = {
            str(int(code)): int(count)
            for code, count in zip(reason_codes, reason_counts)
        }
        primary_reason_rate = (
            0.0
            if finite_reason.size == 0
            else float(np.max(reason_counts)) / float(finite_reason.size)
        )
        reason_labels = [
            ADAPTIVE_REASON_NAMES.get(int(code), "reason_%d" % int(code))
            for code in reason_codes
        ]
        primary_reason_label = (
            "none"
            if reason_codes.size == 0
            else ADAPTIVE_REASON_NAMES.get(
                int(reason_codes[int(np.argmax(reason_counts))]),
                "reason_%d"
                % int(reason_codes[int(np.argmax(reason_counts))]),
            )
        )

        selected_topic_counts = {
            "adaptive_debug": int(adaptive["time_s"].size),
            "candidate": candidate_count,
            "guard_command": int(guard_time.size),
            "joy": int(len(joy_active)),
            "scan": int(filtered_scan["time_s"].size),
            "vesc_telemetry": int(vesc_time.size),
        }
        active_report_checks = {}
        active_report_match = None
        source_validation_verdict = None
        if active_report is not None:
            expected_counts = active_report.get("counts", {})
            for key in ("candidate", "adaptive_debug", "joy", "scan"):
                active_report_checks[key] = {
                    "actual": selected_topic_counts[key],
                    "expected": int(expected_counts[key]),
                    "match": (
                        selected_topic_counts[key] == int(expected_counts[key])
                    ),
                }
            active_report_checks["candidate_positive_count"] = {
                "actual": positive_count,
                "expected": int(active_report["candidate_positive_count"]),
                "match": (
                    positive_count
                    == int(active_report["candidate_positive_count"])
                ),
            }
            active_report_match = all(
                check["match"] for check in active_report_checks.values()
            )
            source_validation_verdict = (
                str(active_report.get("verdict"))
                if active_report_match
                else "WINDOW_MISMATCH"
            )
            if not active_report_match:
                raise RuntimeError(
                    "selected window does not reproduce active report: %s"
                    % json.dumps(active_report_checks, sort_keys=True)
                )

        metrics = {
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "source_database": str(database_path),
            "source_database_sha256": sha256_file(database_path),
            "active_report": (
                None if active_report_path is None else str(active_report_path)
            ),
            "active_report_sha256": (
                None
                if active_report_path is None
                else sha256_file(active_report_path)
            ),
            "source_validation_verdict": source_validation_verdict,
            "active_report_window_match": active_report_match,
            "active_report_window_checks": active_report_checks,
            "database_integrity_check": integrity,
            "database_message_count": database_summary["message_count"],
            "database_serialized_data_bytes": database_summary[
                "serialized_data_bytes"
            ],
            "topic_counts": bag.topic_counts(),
            "selected_topic_counts": selected_topic_counts,
            "sample_window_s": float(parsed.active_duration_s),
            "sample_window_selection": sample_window_selection,
            "sample_start_timestamp_ns": int(sample_start_ns),
            "sample_end_timestamp_ns": int(sample_end_ns),
            "authorization_window_s": float(
                authorization_end - authorization_start
            ),
            "candidate_count": candidate_count,
            "candidate_positive_count": positive_count,
            "candidate_positive_rate": (
                0.0
                if candidate_count == 0
                else positive_count / float(candidate_count)
            ),
            "zero_episode_count": len(zero_intervals),
            "zero_total_duration_s": float(
                sum(end - start for start, end in zero_intervals)
            ),
            "longest_zero_episode_s": (
                0.0
                if not zero_intervals
                else max(end - start for start, end in zero_intervals)
            ),
            "candidate_speed": finite_statistics(candidate_speed),
            "candidate_steering": finite_statistics(candidate_steering),
            "candidate_steering_limit_exceed_count": int(
                np.count_nonzero(candidate_steering_exceed)
            ),
            "candidate_steering_limit_exceed_rate": (
                0.0
                if candidate_steering.size == 0
                else float(np.mean(candidate_steering_exceed))
            ),
            "guard_speed": finite_statistics(guard_speed),
            "measured_speed": finite_statistics(vesc_speed_mps),
            "tracking_error": finite_statistics(tracking_error),
            "tracking_rmse_mps": (
                None
                if finite_error.size == 0
                else float(np.sqrt(np.mean(np.square(finite_error))))
            ),
            "guard_steering": finite_statistics(guard_steering),
            "guard_steering_limit_violation_count": int(
                np.count_nonzero(guard_steering_violation)
            ),
            "guard_steering_limit_violation_rate": (
                0.0
                if guard_steering.size == 0
                else float(np.mean(guard_steering_violation))
            ),
            "voltage": finite_statistics(voltage),
            "fault_codes": fault_codes,
            "deadman_sample_count": len(joy_active),
            "deadman_continuously_pressed": (
                bool(joy_active)
                and all(
                    len(message.buttons) > 5 and bool(message.buttons[5])
                    for message in joy_active
                )
            ),
            "guard_status_values": active_status_values,
            "raw_scan_minimum": finite_statistics(
                raw_scan["minimum_range_m"]
            ),
            "filtered_scan_minimum": finite_statistics(
                filtered_scan["minimum_range_m"]
            ),
            "masked_beam_count": finite_statistics(masked_count),
            "adaptive_minimum_clearance": finite_statistics(
                adaptive["minimum_clearance_m"]
            ),
            "adaptive_front_clearance": finite_statistics(
                adaptive["front_clearance_m"]
            ),
            "adaptive_reason_codes": sorted(
                float(value)
                for value in np.unique(adaptive["reason_code"])
                if np.isfinite(value)
            ),
            "adaptive_reason_code_counts": reason_count_map,
            "adaptive_reason_labels": reason_labels,
            "adaptive_primary_reason_label": primary_reason_label,
            "adaptive_primary_reason_label_zh": (
                ADAPTIVE_REASON_LABELS_ZH.get(
                    primary_reason_label,
                    primary_reason_label,
                )
            ),
            "adaptive_primary_reason_rate": primary_reason_rate,
            "adaptive_candidate_valid_rate": float(
                np.mean(adaptive["candidate_valid"] > 0.5)
            ),
            "adaptive_emergency_rate": float(
                np.mean(adaptive["emergency"] > 0.5)
            ),
            "adaptive_recovery_active_rate": float(
                np.mean(adaptive["recovery_active"] > 0.5)
            ),
            "adaptive_recovery_minimum_clearance": finite_statistics(
                adaptive["recovery_minimum_clearance_m"]
            ),
            "adaptive_recovery_reason_codes": sorted(
                float(value)
                for value in np.unique(adaptive["recovery_reason_code"])
                if np.isfinite(value)
            ),
            "command_speed_limit_mps": command_speed_limit,
            "steering_limit_rad": steering_limit,
            "main_clearance_threshold_m": float(
                parsed.main_clearance_threshold_m
            ),
            "recovery_clearance_threshold_m": float(
                parsed.recovery_clearance_threshold_m
            ),
            "zero_speed_threshold_mps": float(
                parsed.zero_speed_threshold_mps
            ),
            "self_filter_radius_m": float(parsed.self_filter_radius_m),
            "speed_to_erpm_gain": float(parsed.speed_to_erpm_gain),
            "raised_wheel_only": True,
            "odometry_trajectory_plotted": False,
        }

        data = {
            "candidate_time": candidate_time,
            "candidate_speed": candidate_speed,
            "candidate_steering": candidate_steering,
            "guard_time": guard_time,
            "guard_speed": guard_speed,
            "guard_steering": guard_steering,
            "vesc_time": vesc_time,
            "vesc_speed_mps": vesc_speed_mps,
            "tracking_error_mps": tracking_error,
            "raw_scan": raw_scan,
            "filtered_scan": filtered_scan,
            "masked_time": masked_time,
            "masked_count": masked_count,
            "adaptive": adaptive,
            "zero_intervals": zero_intervals,
        }
        png_path, pdf_path = build_figure(
            data,
            metrics,
            output_prefix,
            parsed.dpi,
        )
        metrics["outputs"] = {
            "png": str(png_path),
            "png_sha256": sha256_file(png_path),
            "pdf": str(pdf_path),
            "pdf_sha256": sha256_file(pdf_path),
        }
        metrics_path = Path(str(output_prefix) + "_metrics.json")
        metrics_path.write_text(
            json.dumps(metrics, ensure_ascii=False, indent=2, sort_keys=True)
            + "\n",
            encoding="utf-8",
        )
        return png_path, pdf_path, metrics_path, metrics
    finally:
        bag.close()


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Generate a publication-quality raised-wheel v5 diagnostic "
            "figure directly from a ROS 2 SQLite bag."
        )
    )
    parser.add_argument(
        "--bag",
        required=True,
        help="Rosbag directory or its single .db3 file.",
    )
    parser.add_argument(
        "--output-prefix",
        required=True,
        help="Output path without extension; writes PNG, PDF, and JSON.",
    )
    parser.add_argument(
        "--active-report",
        help=(
            "Optional active probe JSON. Its mtime anchors the last candidate "
            "frame, and stable topic counts are checked against the report."
        ),
    )
    parser.add_argument("--active-duration-s", type=float, default=60.0)
    parser.add_argument("--speed-to-erpm-gain", type=float, default=4614.0)
    parser.add_argument("--self-filter-radius-m", type=float, default=0.45)
    parser.add_argument("--zero-speed-threshold-mps", type=float, default=0.05)
    parser.add_argument("--command-speed-limit-mps", type=float)
    parser.add_argument("--steering-limit-rad", type=float, default=0.22)
    parser.add_argument(
        "--main-clearance-threshold-m",
        type=float,
        default=0.03,
    )
    parser.add_argument(
        "--recovery-clearance-threshold-m",
        type=float,
        default=0.08,
    )
    parser.add_argument("--dpi", type=int, default=400)
    parser.add_argument(
        "--force",
        action="store_true",
        help="Allow replacing existing plot outputs.",
    )
    return parser.parse_args()


def main():
    parsed = parse_args()
    png_path, pdf_path, metrics_path, metrics = create_outputs(parsed)
    print(
        json.dumps(
            {
                "status": "GENERATED",
                "source_validation_verdict": metrics[
                    "source_validation_verdict"
                ],
                "png": str(png_path),
                "pdf": str(pdf_path),
                "metrics": str(metrics_path),
                "candidate_positive_rate": metrics[
                    "candidate_positive_rate"
                ],
                "measured_speed_max_mps": metrics["measured_speed"][
                    "maximum"
                ],
                "sqlite_messages": metrics["database_message_count"],
            },
            ensure_ascii=False,
            indent=2,
            sort_keys=True,
        )
    )


if __name__ == "__main__":
    main()
