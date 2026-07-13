import math
import sys
from pathlib import Path

import numpy as np


WS_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS = WS_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_lap_aligned_segment_delta_reports_time_and_path_loss():
    from compare_progress_segments import build_lap_profiles, compare_profiles

    bins = np.asarray([0.0, 10.0, 20.0, 30.0])
    baseline = {
        "time": np.asarray([0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0]),
        "progress": np.asarray([0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0]),
        "path_length": np.asarray([0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0]),
        "speed": np.full(7, 5.0),
        "clearance": np.full(7, 0.55),
        "steering_activity": np.full(7, 0.20),
        "raceline_error": np.full(7, 0.10),
    }
    candidate = {
        "time": np.asarray([0.0, 5.2, 10.6, 15.9, 21.2, 26.4, 31.8]),
        "progress": np.asarray([0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0]),
        "path_length": np.asarray([0.0, 10.2, 20.7, 31.2, 41.5, 51.9, 62.4]),
        "speed": np.full(7, 4.8),
        "clearance": np.full(7, 0.50),
        "steering_activity": np.full(7, 0.28),
        "raceline_error": np.full(7, 0.18),
    }

    base_profiles = build_lap_profiles(baseline, bins, track_length=30.0)
    cand_profiles = build_lap_profiles(candidate, bins, track_length=30.0)
    rows = compare_profiles(base_profiles, cand_profiles)

    assert len(rows) == 3
    assert math.isclose(rows[0]["delta_time_s"], 0.25, abs_tol=1e-9)
    assert math.isclose(rows[1]["delta_path_length_m"], 0.45, abs_tol=1e-9)
    assert rows[2]["delta_speed_mps"] < 0.0
    assert rows[2]["delta_clearance_m"] < 0.0
    assert rows[2]["delta_steering_activity"] > 0.0
    assert rows[2]["delta_raceline_error_m"] > 0.0
    assert math.isclose(rows[2]["cumulative_delta_time_s"], 0.90, abs_tol=1e-9)


def test_corner_loss_summary_identifies_dominant_reason():
    from compare_progress_segments import summarize_corner_losses

    rows = [
        {
            "s_start_m": 0.0,
            "s_end_m": 10.0,
            "delta_time_s": 0.10,
            "delta_path_length_m": 0.05,
            "delta_speed_mps": -0.01,
            "delta_clearance_m": 0.02,
            "delta_steering_activity": 0.01,
            "delta_raceline_error_m": 0.02,
            "centerline_curvature_abs": 0.01,
        },
        {
            "s_start_m": 10.0,
            "s_end_m": 20.0,
            "delta_time_s": 0.40,
            "delta_path_length_m": 0.75,
            "delta_speed_mps": -0.02,
            "delta_clearance_m": -0.01,
            "delta_steering_activity": 0.03,
            "delta_raceline_error_m": 0.04,
            "centerline_curvature_abs": 0.15,
        },
        {
            "s_start_m": 20.0,
            "s_end_m": 30.0,
            "delta_time_s": 0.35,
            "delta_path_length_m": 0.55,
            "delta_speed_mps": -0.03,
            "delta_clearance_m": -0.02,
            "delta_steering_activity": 0.05,
            "delta_raceline_error_m": 0.05,
            "centerline_curvature_abs": 0.12,
        },
    ]

    corners = summarize_corner_losses(rows, curvature_threshold=0.08)

    assert len(corners) == 1
    assert corners[0]["corner_id"] == 1
    assert math.isclose(corners[0]["delta_time_s"], 0.75, abs_tol=1e-9)
    assert math.isclose(corners[0]["delta_path_length_m"], 1.30, abs_tol=1e-9)
    assert corners[0]["main_reason"] == "path_length_increase"


def test_apply_delta_gain_enables_only_measured_loss_segments():
    from apply_delta_gain_to_reference import apply_delta_gain

    reference_rows = [
        {"s": "89.0", "local_length_gain": "0.0", "advisor_gain_allowed": "0"},
        {"s": "91.0", "local_length_gain": "0.0", "advisor_gain_allowed": "0"},
        {"s": "93.0", "local_length_gain": "0.01", "advisor_gain_allowed": "0"},
        {"s": "98.0", "local_length_gain": "0.0", "advisor_gain_allowed": "0"},
    ]
    delta_rows = [
        {
            "s_start_m": "90.0",
            "s_end_m": "94.0",
            "delta_path_length_m": "0.232",
            "delta_time_s": "0.050",
        },
        {
            "s_start_m": "97.0",
            "s_end_m": "99.0",
            "delta_path_length_m": "0.005",
            "delta_time_s": "0.010",
        },
    ]

    updated, summary = apply_delta_gain(
        reference_rows,
        delta_rows,
        min_delta_path=0.02,
        min_delta_time=0.0,
        gain_scale=0.25,
    )

    assert updated[0]["advisor_gain_allowed"] == "0"
    assert updated[1]["advisor_gain_allowed"] == "1.000000000"
    assert math.isclose(float(updated[1]["local_length_gain"]), 0.058, abs_tol=1e-9)
    assert updated[2]["advisor_gain_allowed"] == "1.000000000"
    assert math.isclose(float(updated[2]["local_length_gain"]), 0.058, abs_tol=1e-9)
    assert updated[3]["advisor_gain_allowed"] == "0"
    assert summary["enabled_rows"] == 2
