import math
import sys
from pathlib import Path

import numpy as np


WS_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS = WS_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_decode_candidate_predictions_separates_base_guided_and_selected_angles():
    from analyze_candidate_segments import decode_candidate_predictions

    values = [
        100, -1, 90, 0.02, 0.0, 2.49, 0.82, 0,
        0, 0, 75, 0.08, 0.2, 2.45, 0.75, 0,
        500, 50, 88, 0.03, 0.1, 2.55, 0.78, 1,
        501, 51, 82, 0.07, 0.3, 3.95, 0.72, 0,
    ]

    decoded = decode_candidate_predictions(values)

    assert math.isclose(decoded["base_angle"], 0.02)
    assert np.allclose(decoded["guided_angles"], [0.03, 0.07])
    assert math.isclose(decoded["selected_angle"], 0.03)
    assert decoded["selected_candidate_id"] == 500


def test_segment_summary_reports_observed_debug_and_marks_legacy_gates_unavailable():
    from analyze_candidate_segments import summarize_segment_samples

    # candidate rows: time followed by the legacy 16-field debug payload.
    debug = np.asarray(
        [
            [0.0, 1, 50, 500, 0.1, 0.0, 0.0, 5.0, 1, 500, 50, 2, 1, 0, 0, 1, 1],
            [0.5, 1, -1, 100, 0.2, 0.0, 0.0, 5.0, 2, 100, -1, 3, 0, 1, 2, 0, 0],
            [1.0, 1, 50, 501, 0.1, 0.0, 0.0, 5.0, 3, 501, 50, 2, 2, 0, 1, 0, 1],
        ],
        dtype=float,
    )
    predictions = [
        {"base_angle": 0.01, "guided_angles": [0.03], "selected_angle": 0.03},
        {"base_angle": 0.02, "guided_angles": [0.04, 0.06], "selected_angle": 0.02},
        {"base_angle": 0.03, "guided_angles": [0.05], "selected_angle": 0.05},
    ]

    summary = summarize_segment_samples(debug, predictions, duration_s=1.0)

    assert math.isclose(summary["guided_candidate_count"], 7.0 / 3.0)
    assert math.isclose(summary["accepted_guided_count"], 1.0)
    assert math.isclose(summary["selected_guided_rate"], 2.0 / 3.0)
    assert math.isclose(summary["rejected_gain_disabled"], 1.0 / 3.0)
    assert math.isclose(summary["rejected_no_gain"], 1.0 / 3.0)
    assert math.isclose(summary["rejected_clearance"], 1.0)
    assert summary["rejected_safe_gap"] is None
    assert summary["rejected_angle_delta"] is None
    assert math.isclose(summary["base_candidate_angle"], 0.02)
    assert math.isclose(summary["guided_candidate_angle"], 0.045)
    assert math.isclose(summary["selected_candidate_angle"], 0.10 / 3.0)
    assert math.isclose(summary["candidate_switch_rate"], 2.0)


def test_classification_identifies_selected_guided_path_increase():
    from analyze_candidate_segments import classify_diagnosis

    diagnosis = classify_diagnosis(
        {
            "selected_guided_rate": 0.40,
            "local_delta_path_vs_A5": 0.22,
            "local_delta_time_vs_A5": 0.04,
            "drive_speed_mean": 5.0,
            "odom_speed_mean": 5.0,
        }
    )

    assert diagnosis["code"] == "B"
    assert "绕远" in diagnosis["reason"]
