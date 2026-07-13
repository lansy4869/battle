from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_temporal_corridor_contains_symmetric_point_metadata():
    text = (ROOT / "msg/CorridorSample.msg").read_text(encoding="utf-8")
    for side in ("left", "right"):
        for suffix in (
            "point", "confidence", "source", "age_s",
            "odom_distance_m", "support_count",
        ):
            assert "{}_{}".format(side, suffix) in text
    corridor = (ROOT / "msg/TemporalCorridor.msg").read_text(encoding="utf-8")
    assert "CorridorSample[] samples" in corridor
    assert "trusted_horizon_m" in corridor


def test_debug_and_profiling_expose_acceptance_metrics():
    debug = (ROOT / "msg/PlannerDebug.msg").read_text(encoding="utf-8")
    profiling = (ROOT / "msg/PlannerProfiling.msg").read_text(encoding="utf-8")
    for field in (
        "method_variant", "candidate_total", "candidate_feasible",
        "committed_valid", "fallback", "emergency_brake",
        "minimum_clearance_m", "visibility_speed_limit_mps",
        "remaining_length_speed_limit_mps", "ttc_speed_limit_mps",
        "steering_rate_speed_limit_mps", "selected_speed_limit_mps",
        "minimum_ttc_s", "trajectory_switched",
        "trusted_horizon_violated", "history_conflict_count",
        "history_rejection_count", "limit_violation_count",
    ):
        assert field in debug
    for field in (
        "scan_age_ms", "odom_age_ms", "e2e_delay_ms", "corridor_ms",
        "tier0_ms", "tier1_ms", "tier2_ms", "tier3_ms", "tier4_ms",
        "planning_ms", "tracking_ms", "total_ms", "deadline_ms",
        "deadline_missed", "sensor_pipeline_ms", "command_transport_ms",
        "actuator_response_ms", "utility_per_compute_ms",
        "ground_segmentation_ms", "pointcloud_to_scan_ms", "ros_transport_ms",
        "predicted_e2e_delay_ms",
        "age_pressure", "delay_pressure", "braking_pressure",
        "allocated_candidate_count", "allocated_corridor_history_ms",
    ):
        assert field in profiling
