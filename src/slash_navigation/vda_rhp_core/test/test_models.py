import math
from dataclasses import FrozenInstanceError, fields, is_dataclass, replace

import pytest

import vda_rhp_core
from vda_rhp_core.models import (
    BoundarySample,
    PlannerResult,
    Point2D,
    PoseDelta2D,
    TemporalCorridor,
    Trajectory,
    TrajectorySample,
    VehicleState,
)


MODEL_TYPES = (
    Point2D,
    PoseDelta2D,
    BoundarySample,
    TemporalCorridor,
    TrajectorySample,
    Trajectory,
    VehicleState,
    PlannerResult,
)


def _boundary(s_m, y_m=1.0):
    return BoundarySample(
        s_m,
        Point2D(s_m, y_m),
        "current_scan",
        0.0,
        0.0,
        3,
        1.0,
    )


def _corridor(stations=(0.0, 1.0)):
    return TemporalCorridor(
        tuple(_boundary(station, 1.0) for station in stations),
        tuple(_boundary(station, -1.0) for station in stations),
        1.0,
        0.5,
        "both",
        True,
        False,
        0,
        True,
        True,
    )


def _trajectory_sample():
    return TrajectorySample(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def _trajectory():
    return Trajectory((_trajectory_sample(),), 0.5, 1.0, 2.0, "base_link")


def test_public_package_exports_the_complete_model_contract():
    assert tuple(vda_rhp_core.__all__) == tuple(model.__name__ for model in MODEL_TYPES)
    assert tuple(getattr(vda_rhp_core, name) for name in vda_rhp_core.__all__) == MODEL_TYPES


@pytest.mark.parametrize("model_type", MODEL_TYPES)
def test_domain_models_are_frozen_dataclasses(model_type):
    assert is_dataclass(model_type)
    assert model_type.__dataclass_params__.frozen


def test_frozen_models_reject_field_assignment():
    point = Point2D(1.0, 2.0)
    with pytest.raises(FrozenInstanceError):
        point.x = 3.0


@pytest.mark.parametrize("field_name", ("x", "y"))
def test_point_rejects_non_finite_values(field_name):
    with pytest.raises(ValueError, match="finite"):
        replace(Point2D(0.0, 0.0), **{field_name: math.inf})


@pytest.mark.parametrize(
    "field_name",
    ("dx_m", "dy_m", "dyaw_rad", "dt_s", "accumulated_distance_m"),
)
def test_pose_delta_rejects_non_finite_values(field_name):
    pose_delta = PoseDelta2D(0.0, 0.0, 0.0, 0.1, 0.2)
    with pytest.raises(ValueError, match="finite"):
        replace(pose_delta, **{field_name: math.nan})


@pytest.mark.parametrize("field_name", ("dt_s", "accumulated_distance_m"))
def test_pose_delta_rejects_negative_durations_and_distances(field_name):
    pose_delta = PoseDelta2D(0.0, 0.0, 0.0, 0.1, 0.2)
    with pytest.raises(ValueError, match="non-negative"):
        replace(pose_delta, **{field_name: -0.1})


def test_boundary_sample_rejects_confidence_outside_unit_interval():
    with pytest.raises(ValueError, match="confidence"):
        BoundarySample(0.0, Point2D(1.0, 0.5), "current_scan", 0.0, 0.0, 3, 1.1)


@pytest.mark.parametrize(
    "field_name",
    ("s_m", "age_s", "odom_distance_m", "confidence"),
)
def test_boundary_sample_rejects_non_finite_values(field_name):
    with pytest.raises(ValueError, match="finite"):
        replace(_boundary(0.0), **{field_name: math.nan})


@pytest.mark.parametrize("field_name", ("age_s", "odom_distance_m", "support_count"))
def test_boundary_sample_rejects_negative_metadata(field_name):
    with pytest.raises(ValueError, match="non-negative"):
        replace(_boundary(0.0), **{field_name: -1})


def test_boundary_sample_rejects_non_finite_support_count():
    with pytest.raises(ValueError, match="finite"):
        replace(_boundary(0.0), support_count=math.nan)


def test_corridor_requires_paired_stations():
    left = _boundary(0.0)
    with pytest.raises(ValueError, match="paired stations"):
        TemporalCorridor((left,), (), 0.0, 1.0, "both", False, False, 0, True, True)


def test_corridor_requires_matching_station_values():
    with pytest.raises(ValueError, match="paired stations"):
        TemporalCorridor(
            (_boundary(0.0), _boundary(1.0)),
            (_boundary(0.0, -1.0), _boundary(1.1, -1.0)),
            1.0,
            1.0,
            "both",
            False,
            False,
            0,
            True,
            True,
        )


@pytest.mark.parametrize("stations", ((0.0, 0.0), (1.0, 0.0)))
def test_corridor_requires_strictly_increasing_stations(stations):
    with pytest.raises(ValueError, match="strictly increasing"):
        _corridor(stations)


@pytest.mark.parametrize("field_name", ("trusted_horizon_m", "minimum_confidence"))
def test_corridor_rejects_non_finite_aggregate_values(field_name):
    with pytest.raises(ValueError, match="finite"):
        replace(_corridor(), **{field_name: math.nan})


def test_corridor_rejects_negative_horizon_and_history_count():
    with pytest.raises(ValueError, match="trusted horizon"):
        replace(_corridor(), trusted_horizon_m=-0.1)
    with pytest.raises(ValueError, match="history"):
        replace(_corridor(), history_segment_count=-1)


def test_corridor_rejects_non_finite_history_count():
    with pytest.raises(ValueError, match="finite"):
        replace(_corridor(), history_segment_count=math.nan)


@pytest.mark.parametrize("confidence", (-0.1, 1.1))
def test_corridor_rejects_minimum_confidence_outside_unit_interval(confidence):
    with pytest.raises(ValueError, match="minimum confidence"):
        replace(_corridor(), minimum_confidence=confidence)


@pytest.mark.parametrize(
    "field_name",
    ("s_m", "x_m", "y_m", "yaw_rad", "curvature_inv_m", "speed_mps"),
)
def test_trajectory_sample_rejects_non_finite_values(field_name):
    with pytest.raises(ValueError, match="finite"):
        replace(_trajectory_sample(), **{field_name: math.nan})


def test_trajectory_sample_rejects_negative_speed():
    with pytest.raises(ValueError, match="speed"):
        replace(_trajectory_sample(), speed_mps=-0.1)


@pytest.mark.parametrize(
    "field_name", ("minimum_clearance_m", "cost", "reference_stamp_s")
)
def test_trajectory_rejects_non_finite_aggregate_values(field_name):
    with pytest.raises(ValueError, match="finite"):
        replace(_trajectory(), **{field_name: math.inf})


@pytest.mark.parametrize(
    "field_name", ("minimum_clearance_m", "cost", "reference_stamp_s")
)
def test_trajectory_rejects_negative_aggregate_values(field_name):
    with pytest.raises(ValueError, match="non-negative"):
        replace(_trajectory(), **{field_name: -0.1})


@pytest.mark.parametrize("frame_id", ("", "   "))
def test_trajectory_requires_a_non_empty_frame(frame_id):
    with pytest.raises(ValueError, match="frame"):
        replace(_trajectory(), frame_id=frame_id)


@pytest.mark.parametrize("field_name", ("speed_mps", "steering_rad", "yaw_rate_radps"))
def test_vehicle_state_rejects_non_finite_values(field_name):
    vehicle = VehicleState(1.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="finite"):
        replace(vehicle, **{field_name: math.nan})


def test_vehicle_state_rejects_negative_speed_but_allows_signed_motion_rates():
    with pytest.raises(ValueError, match="speed"):
        VehicleState(-0.1, 0.0, 0.0)
    assert VehicleState(1.0, -0.1, -0.2) == VehicleState(1.0, -0.1, -0.2)


@pytest.mark.parametrize(
    "field_name", ("candidate_total", "candidate_feasible", "highest_completed_tier")
)
def test_planner_result_rejects_negative_counts(field_name):
    result = PlannerResult(None, "failure", "none", 2, 1, 0)
    with pytest.raises(ValueError, match="non-negative"):
        replace(result, **{field_name: -1})


@pytest.mark.parametrize(
    "field_name", ("candidate_total", "candidate_feasible", "highest_completed_tier")
)
def test_planner_result_rejects_non_finite_counts(field_name):
    result = PlannerResult(None, "failure", "none", 2, 1, 0)
    with pytest.raises(ValueError, match="finite"):
        replace(result, **{field_name: math.nan})


def test_planner_result_rejects_more_feasible_than_total_candidates():
    with pytest.raises(ValueError, match="candidate"):
        PlannerResult(None, "failure", "none", 1, 2, 0)


def test_aggregate_models_reject_nonfinite_or_impossible_counts():
    with pytest.raises(ValueError, match="finite"):
        Trajectory((), math.nan, 0.0, 1.0, "base_link")
    with pytest.raises(ValueError, match="finite"):
        VehicleState(math.nan, 0.0, 0.0)
    with pytest.raises(ValueError, match="candidate"):
        PlannerResult(None, "failure", "none", 1, 2, 0)


def test_model_field_order_matches_the_phase_one_contract():
    assert tuple(field.name for field in fields(Point2D)) == ("x", "y")
    assert tuple(field.name for field in fields(PoseDelta2D)) == (
        "dx_m",
        "dy_m",
        "dyaw_rad",
        "dt_s",
        "accumulated_distance_m",
    )
    assert tuple(field.name for field in fields(BoundarySample)) == (
        "s_m",
        "point",
        "source",
        "age_s",
        "odom_distance_m",
        "support_count",
        "confidence",
    )
    assert tuple(field.name for field in fields(TemporalCorridor)) == (
        "left",
        "right",
        "trusted_horizon_m",
        "minimum_confidence",
        "current_observation",
        "continuous",
        "odom_degraded",
        "history_segment_count",
        "left_directly_observed",
        "right_directly_observed",
    )
    assert tuple(field.name for field in fields(TrajectorySample)) == (
        "s_m",
        "x_m",
        "y_m",
        "yaw_rad",
        "curvature_inv_m",
        "speed_mps",
    )
    assert tuple(field.name for field in fields(Trajectory)) == (
        "samples",
        "minimum_clearance_m",
        "cost",
        "reference_stamp_s",
        "frame_id",
    )
    assert tuple(field.name for field in fields(VehicleState)) == (
        "speed_mps",
        "steering_rad",
        "yaw_rate_radps",
    )
    assert tuple(field.name for field in fields(PlannerResult)) == (
        "trajectory",
        "mode",
        "failure_reason",
        "candidate_total",
        "candidate_feasible",
        "highest_completed_tier",
    )
