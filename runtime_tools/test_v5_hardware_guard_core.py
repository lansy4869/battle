import math

from v5_hardware_guard_core import (
    Candidate,
    GuardConfig,
    GuardInputs,
    evaluate_guard,
)


CONFIG = GuardConfig()


def inputs(**changes):
    values = dict(
        now_s=10.0,
        candidate=Candidate(speed_mps=0.2, steering_rad=0.1),
        candidate_received_s=9.9,
        scan_received_s=9.9,
        odom_received_s=9.9,
        joy_received_s=9.9,
        deadman_pressed=True,
    )
    values.update(changes)
    return GuardInputs(**values)


def test_initial_state_is_zero_and_disarmed():
    decision = evaluate_guard(False, inputs(), CONFIG)
    assert not decision.allow
    assert (decision.speed_mps, decision.steering_rad) == (0.0, 0.0)
    assert decision.reason == "disarmed"


def test_fresh_evidence_and_deadman_authorize_candidate():
    decision = evaluate_guard(True, inputs(), CONFIG)
    assert decision.allow
    assert decision.speed_mps == 0.2
    assert decision.steering_rad == 0.1


def test_hard_limits_are_not_bypassable_by_candidate():
    decision = evaluate_guard(
        True,
        inputs(candidate=Candidate(speed_mps=3.2, steering_rad=-0.4189)),
        CONFIG,
    )
    assert decision.allow
    assert decision.speed_mps == 0.3
    assert decision.steering_rad == -0.22


def test_deadman_release_stops():
    decision = evaluate_guard(True, inputs(deadman_pressed=False), CONFIG)
    assert not decision.allow
    assert decision.reason == "deadman_released"


def test_each_stale_input_stops():
    cases = (
        ("candidate_received_s", "candidate_stale"),
        ("scan_received_s", "scan_stale"),
        ("odom_received_s", "odom_stale"),
        ("joy_received_s", "joy_stale"),
    )
    for field, reason in cases:
        decision = evaluate_guard(True, inputs(**{field: 9.0}), CONFIG)
        assert not decision.allow
        assert decision.reason == reason


def test_non_finite_candidate_stops():
    for candidate in (
        Candidate(math.nan, 0.0),
        Candidate(0.1, math.inf),
    ):
        decision = evaluate_guard(True, inputs(candidate=candidate), CONFIG)
        assert not decision.allow
        assert decision.reason == "candidate_non_finite"


def test_reverse_candidate_is_rejected():
    decision = evaluate_guard(
        True,
        inputs(candidate=Candidate(-0.01, 0.0)),
        CONFIG,
    )
    assert not decision.allow
    assert decision.reason == "reverse_rejected"
