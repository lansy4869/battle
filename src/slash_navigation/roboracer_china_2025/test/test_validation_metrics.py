import math
import csv
import sys
from pathlib import Path

import numpy as np


WS_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS = WS_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_lap_summary_reports_named_lap_fields():
    from analyze_racing_validation_bags import compute_lap_summary

    t = np.asarray([0.0, 10.0, 20.0, 30.0, 40.0, 50.0])
    progress = np.asarray([0.0, 90.0, 200.0, 305.0, 402.0, 455.0])

    summary, rows = compute_lap_summary(t, progress, track_length=100.0)

    assert summary["valid_lap_count"] == 4
    assert math.isclose(summary["first_lap_time_s"], 10.90909090909091, rel_tol=1e-9)
    assert math.isclose(summary["fastest_lap_time_s"], 9.09090909090909, rel_tol=1e-9)
    assert "mean_lap_time_s" in summary
    assert "lap_time_std_s" in summary
    assert summary["lap_time_ci95_low_s"] < summary["mean_lap_time_s"]
    assert summary["lap_time_ci95_high_s"] > summary["mean_lap_time_s"]
    assert rows[0]["lap"] == 1


def test_lap_summary_single_lap_confidence_interval_is_not_fabricated():
    from analyze_racing_validation_bags import compute_lap_summary

    summary, _rows = compute_lap_summary(
        np.asarray([0.0, 10.0, 20.0]),
        np.asarray([0.0, 110.0, 190.0]),
        track_length=100.0,
    )

    assert summary["valid_lap_count"] == 1
    assert math.isnan(summary["lap_time_ci95_low_s"])
    assert math.isnan(summary["lap_time_ci95_high_s"])


def test_steering_derivatives_are_computed_after_100hz_resampling():
    from analyze_racing_validation_bags import steering_signal_metrics

    t = np.asarray([0.0, 0.0, 0.000001, 0.010, 0.020, 0.030, 0.040, 0.050])
    steer = np.asarray([0.0, 0.0, 0.50, 0.01, 0.02, 0.03, 0.04, 0.05])

    metrics = steering_signal_metrics(t, steer, duration=0.05, sample_hz=100.0)

    assert metrics["steering_rate_P95"] < 2.0
    assert metrics["steering_rate_P99"] < 2.0
    assert metrics["steering_jerk_P95"] < 1e-6
    assert metrics["steering_sample_count"] == 6


def test_footprint_clearance_uses_occupancy_grid_distance_field():
    from analyze_racing_validation_bags import (
        footprint_clearance_from_distance_field,
        occupancy_grid_distance_field,
    )

    occupancy = np.zeros((40, 40), dtype=np.int16)
    occupancy[0, :] = 100
    occupancy[-1, :] = 100
    occupancy[:, 0] = 100
    occupancy[:, -1] = 100
    field = occupancy_grid_distance_field(
        occupancy=occupancy,
        resolution=0.1,
        origin_xy=(0.0, 0.0),
        occupied_threshold=50,
    )

    clear = footprint_clearance_from_distance_field(
        points=np.asarray([[2.0, 2.0], [0.45, 2.0]], dtype=float),
        yaw=np.asarray([0.0, 0.0], dtype=float),
        distance_field=field,
        vehicle_width=0.30,
        vehicle_length=0.50,
    )

    assert clear[0] > 1.5
    assert 0.0 < clear[1] < 0.25


def test_straight_mask_excludes_corner_margins_and_index_jumps():
    from analyze_racing_validation_bags import straight_segment_mask

    progress = np.arange(0.0, 100.0, 1.0)
    curvature = np.zeros_like(progress)
    curvature[45:55] = 0.20
    nearest_index = np.arange(progress.size)
    nearest_index[20:] += 50

    mask, info = straight_segment_mask(
        progress,
        curvature,
        nearest_index,
        straight_curvature_threshold=0.03,
        corner_margin_m=5.0,
        index_jump_threshold=10,
    )

    assert info["index_jump_count"] == 1
    assert not mask[20]
    assert not np.any(mask[40:60])
    assert mask[10]
    assert mask[70]


def test_raceline_tracking_metrics_report_cross_track_and_heading_error():
    from analyze_racing_validation_bags import raceline_tracking_metrics

    s = np.linspace(0.0, 10.0, 11)
    raceline = {
        "s": s,
        "x": s,
        "y": np.zeros_like(s),
        "yaw": np.zeros_like(s),
        "length": 10.0,
    }
    xy = np.column_stack((s[:6], np.full(6, 0.20)))
    yaw = np.full(6, 0.10)
    progress = s[:6]
    curvature = np.zeros(6)
    curvature[3:5] = 0.2

    metrics, _series = raceline_tracking_metrics(
        raceline,
        xy=xy,
        yaw=yaw,
        progress=progress,
        centerline_curvature=curvature,
    )

    assert math.isclose(metrics["actual_to_raceline_cross_track_error_RMS"], 0.20, rel_tol=1e-9)
    assert math.isclose(metrics["actual_to_raceline_heading_error_RMS"], 0.10, rel_tol=1e-9)
    assert "straight_raceline_cross_track_error_RMS" in metrics
    assert "apex_region_raceline_heading_error_P95" in metrics


def test_candidate_debug_summary_reports_guided_use_and_rejects():
    from analyze_racing_validation_bags import candidate_debug_summary

    data = np.asarray(
        [
            [1.0, 50.0, 500.0, 0.0, 0.0, 0.0, 5.0, 0.0, 500.0, 50.0, 12.0, 2.0, 3.0, 4.0, 5.0, 1.0],
            [1.0, -1.0, 100.0, 0.0, 0.0, 0.0, 5.0, 0.0, 100.0, -1.0, 10.0, 0.0, 6.0, 2.0, 1.0, 0.0],
        ],
        dtype=float,
    )

    metrics = candidate_debug_summary(data)

    assert metrics["guided_candidate_count_mean"] == 11.0
    assert metrics["accepted_guided_count_mean"] == 1.0
    assert metrics["selected_guided_rate"] == 0.5
    assert metrics["candidate_rejected_no_gain_mean"] == 4.5
    assert metrics["candidate_rejected_clearance_mean"] == 3.0
    assert metrics["candidate_rejected_gain_disabled_mean"] == 3.0


def test_local_planner_debug_summary_reports_tracking_lateral_p95():
    from analyze_racing_validation_bags import local_planner_debug_summary

    data = np.zeros((3, 50), dtype=float)
    data[:, 18] = [0.10, -0.20, 0.30]

    metrics = local_planner_debug_summary(data, timestamps=[0.0, 0.1, 0.2])

    assert math.isclose(
        metrics["tracking_lateral_error_P95_m"],
        float(np.percentile([0.10, 0.20, 0.30], 95)),
        rel_tol=1e-9,
    )


def test_adaptive_speed_debug_summary_reports_reasons_and_safety_margins():
    from analyze_racing_validation_bags import adaptive_speed_debug_summary

    # Fields match /battle_fast2/adaptive_speed_debug, excluding timestamp.
    data = np.asarray(
        [
            [0, 6, 6, 6, 6, 6, 6, 5.8, 5.8, 0.01, 0.80, 10, 4, 1, 1, 8, 0, 0.1, 2, 0, 0, 1.0, 6.0],
            [1, 6, 4, 5, 6, 6, 4, 4.2, 4.2, 0.30, 0.60, 8, 4, 2, 1, 8, 0, 0.4, 20, 0, 1, -1.0, 4.0],
            [1, 6, 6, 6, 2, 6, 2, 3.0, 3.0, 0.01, 0.70, 2, 4, 4, 1, 8, 1, 1.5, 90, 2, 2, -3.0, -2.0],
            [0, 6, 6, 3, 6, 6, 0, 2.5, 2.5, 0.01, 0.42, 8, 4, 6, 0, 8, 1, 0.2, 3, 0, 0, -0.5, 4.0],
        ],
        dtype=float,
    )

    timestamps = np.asarray([0.00, 0.02, 0.04, 0.06])
    metrics = adaptive_speed_debug_summary(data, timestamps=timestamps)

    assert metrics["adaptive_selected_guided_rate"] == 0.5
    assert metrics["adaptive_candidate_invalid_rate"] == 0.25
    assert metrics["adaptive_emergency_rate"] == 0.5
    assert metrics["adaptive_reason_hard_rate"] == 0.25
    assert metrics["adaptive_reason_curvature_rate"] == 0.25
    assert metrics["adaptive_reason_stopping_rate"] == 0.25
    assert metrics["adaptive_reason_invalid_clearance_rate"] == 0.25
    assert metrics["adaptive_stopping_margin_min_m"] == -2.0
    assert metrics["adaptive_stopping_margin_p01_m"] < 0.0
    assert metrics["adaptive_negative_stopping_margin_rate"] == 0.25
    assert math.isclose(metrics["adaptive_longest_negative_margin_duration_s"], 0.02)
    assert metrics["adaptive_final_speed_max_mps"] == 5.8


def test_direction_change_diagnostics_align_target_and_clearance_by_time():
    from analyze_racing_validation_bags import adaptive_direction_diagnostics

    adaptive_t = np.arange(0.0, 0.12, 0.02)
    margins = np.asarray([0.5, 0.4, -0.1, -0.2, 0.3, 0.4])
    direction_clearance = np.asarray([5.0, 5.0, 4.0, 3.0, 3.1, 3.2])
    target_t = adaptive_t.copy()
    target_angle = np.asarray([0.0, 0.0, 0.1, 0.2, 0.2, 0.2])

    metrics = adaptive_direction_diagnostics(
        adaptive_t,
        margins,
        direction_clearance,
        target_t,
        target_angle,
    )

    assert metrics["target_angle_delta_abs_p95_rad"] > 0.09
    assert metrics["target_angle_rate_abs_p95_radps"] >= 5.0
    assert metrics["direction_clearance_drop_rate_p95_mps"] >= 50.0
    assert metrics["negative_margin_target_angle_rate_correlation"] > 0.0
    assert metrics["negative_margin_target_angle_rate_p95_radps"] >= 5.0


def test_dynamic_debug_fields_are_summarized_when_present():
    from analyze_racing_validation_bags import adaptive_speed_debug_summary

    base = np.zeros((2, 30), dtype=float)
    base[:, 14] = 1.0
    base[:, 22] = 1.0
    base[:, 23] = [0.10, 0.14]
    base[:, 24] = [0.08, 0.10]
    base[:, 25] = [0.02, 0.04]
    base[:, 26] = [1.0, 2.0]
    base[:, 27] = [7.0, 9.0]
    base[:, 28] = [4.0, 3.5]
    base[:, 29] = [3.8, 3.2]

    metrics = adaptive_speed_debug_summary(base)

    assert math.isclose(metrics["adaptive_target_angle_delta_p95_rad"], 0.039)
    assert math.isclose(metrics["adaptive_target_angle_rate_p95_radps"], 1.95)
    assert math.isclose(metrics["adaptive_dynamic_half_angle_p95_deg"], 8.9)
    assert metrics["adaptive_direction_clearance_min_m"] == 3.5
    assert metrics["adaptive_conservative_direction_clearance_min_m"] == 3.2


def test_longitudinal_metrics_report_acceleration_jerk_and_brake_events():
    from analyze_racing_validation_bags import longitudinal_signal_metrics

    t = np.arange(0.0, 1.01, 0.1)
    speed = np.asarray([5.0, 5.0, 4.8, 4.5, 4.2, 4.2, 4.4, 4.7, 5.0, 5.0, 5.0])

    metrics = longitudinal_signal_metrics(t, speed, sample_hz=10.0)

    assert metrics["longitudinal_acceleration_abs_p95_mps2"] > 0.0
    assert metrics["longitudinal_jerk_abs_p95_mps3"] > 0.0
    assert metrics["braking_event_count"] == 1


def test_write_csv_supports_mixed_legacy_and_adaptive_rows(tmp_path):
    from analyze_racing_validation_bags import write_csv

    output = tmp_path / "summary.csv"
    write_csv(
        output,
        [
            {"run": "legacy", "speed": 5.0},
            {"run": "adaptive", "speed": 6.0, "adaptive_margin": 0.1},
        ],
    )

    with output.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["adaptive_margin"] == ""
    assert rows[1]["adaptive_margin"] == "0.1"
