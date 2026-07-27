import numpy as np

from plot_v5_raised_wheel_bag import (
    active_report_window,
    boolean_intervals,
    longest_true_run,
    previous_hold,
)


def test_longest_true_run_selects_contiguous_authorized_window():
    times = [0.0, 0.1, 0.2, 1.0, 1.1, 1.2, 1.3, 1.4]
    values = [False, True, False, True, True, True, True, False]
    assert longest_true_run(times, values) == (1.0, 1.3)


def test_previous_hold_preserves_step_values():
    sampled = previous_hold(
        [0.0, 1.0, 2.0],
        [0.0, 1.0, 0.0],
        [-0.1, 0.5, 1.5, 2.5],
    )
    assert np.isnan(sampled[0])
    assert np.allclose(sampled[1:], [0.0, 1.0, 0.0])


def test_boolean_intervals_merges_consecutive_zero_samples():
    intervals = boolean_intervals(
        [0.0, 0.1, 0.2, 0.3, 0.4],
        [False, True, True, False, True],
        0.0,
        0.45,
    )
    assert np.allclose(intervals[0], [0.05, 0.25])
    assert np.allclose(intervals[1], [0.35, 0.45])


def test_active_report_window_uses_last_candidate_before_report_mtime():
    start_ns, end_ns = active_report_window(
        [1_000_000_000, 2_000_000_000, 3_000_000_000],
        2_500_000_000,
        0.5,
    )
    assert start_ns == 1_500_000_000
    assert end_ns == 2_000_000_000
