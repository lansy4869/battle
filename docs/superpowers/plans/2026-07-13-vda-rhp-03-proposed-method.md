# VDA-RHP Proposed Method Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement the minimum C1 provenance/trusted-horizon support needed to test the primary C2 visibility/latency/speed contribution, then add C3 deadline-aware allocation only after the frozen baseline and standalone C2 gates pass, without weakening any safety gate.

**Architecture:** `ConfidenceAwareCorridorBuilder` first supplies only explicit provenance, conflict precedence, and a continuous trusted horizon. `VisibilitySpeedEnvelope`, `EndToEndDelayEstimator`, and the ROS-free `ActuationStatePredictor` then form the primary C2 path from measured-derived delay, braking capability, path curvature, immutable vehicle limits, and current odom/command state to a monotone speed cap and actuation-time tracker state. After C2 is independently gated, `DeadlineAllocator` budgets validation, normal-offset QP, and speed-profile stages while `VdaRhpPlannerCore` retains a fully validated committed reference or conservative seed. A ROS-independent supervisor converts planner/tracker health into one of six observable degradation states.

**Tech Stack:** Python 3.8, NumPy, SciPy, OSQP, pytest, ROS 2 Foxy adapters from the preceding plans.

## Global Constraints

- Complete and freeze the baseline in `2026-07-13-vda-rhp-02-2025-functional-baseline.md` first.
- Require `NOVELTY_GATE: OPEN` and an approved C1/C2/C3 overlap decision before changing proposed-method code.
- Keep the `rhp_2025_functional` current-scan QP, committed-reference lifecycle, paper-shaped tracker, and speed policy byte-for-byte unchanged while implementing `vda_rhp_full`.
- Execute Tasks 1-2 as minimum viable C1/trusted-horizon support, Task 3 as the primary C2 contribution and standalone gate, and Tasks 4-8 only after both the baseline and C2 gate pass.
- Delay measurement, prediction, publication-time recapping, and compensation belong only to C2/`vda_rhp_full`; no task may retrofit them into `rhp_2025_functional`.
- The Plan-02 `PaperLtvTracker.track(state, reference, now_s)` implementation and signature remain byte-for-byte delay-free. Only the full-method adapter may pass a separately predicted actuation-time state into that unchanged tracker interface.
- Never lower `0.43 m` minimum footprint clearance, enlarge steering/curvature limits, shrink the footprint, reduce scan collision resolution, or raise the hardware limit through the allocator.
- A current scan conflict always dominates transformed history and shortens the trusted horizon.
- Invalid odom disables temporal fusion; it never increases confidence or speed.
- Use `time.monotonic()` or an injected monotonic clock for compute deadlines. Use message stamps only for transport age.
- Load command-transport and actuator-response P95 only from a versioned calibration artifact with source, timestamp, sample count, and hash; never invent a nominal delay.
- Never return a partially evaluated reference stage. Deadline fallback can return only a revalidated committed trajectory, a validated safe seed, or controlled braking.
- Keep all C1/C2/C3 logic in `vda_rhp_core`; ROS conversion and scheduling stay in `vda_rhp_planner`.
- Reuse the sole canonical `VehicleContract` from `src/slash_navigation/vda_rhp_core/vda_rhp_core/vehicle_contract.py`; the planner adapter and benchmark import that exact type and define no second contract.
- Keep the baseline evidence-output profile exactly `/vda_rhp/planner_debug`, `/vda_rhp/planner_profiling`, and `/vda_rhp/committed_trajectory`; the full-method profile is exactly those three plus `/vda_rhp/temporal_corridor`. These topics are output-only evidence and never privileged controller inputs.
- Run the full frozen-baseline test set after every contribution task.

---

### Task 1: Implement Minimum-Viable C1 Provenance and Conflict Handling

**Files:**
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/temporal_corridor.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/vda_rhp_full.yaml`
- Create: `src/slash_navigation/vda_rhp_core/test/test_confidence_aware_corridor.py`

**Interfaces:**
- `ConfidenceConfig(source_current, source_history, source_inferred, lambda_time, lambda_distance, minimum_confidence)`.
- `boundary_confidence(source_weight, age_s, odom_distance_m, support_factor, config) -> float`.
- `ConfidenceAwareCorridorBuilder.update(current, odom_delta, now_s) -> TemporalCorridor`.

- [ ] **Step 1: Write RED tests for the exact confidence equation**

```python
import math

import pytest

from vda_rhp_core.temporal_corridor import ConfidenceConfig, boundary_confidence


def test_confidence_matches_approved_deterministic_equation():
    config = ConfidenceConfig(
        source_current=1.0,
        source_history=0.8,
        source_inferred=0.5,
        lambda_time=1.2,
        lambda_distance=0.7,
        minimum_confidence=0.35,
    )
    actual = boundary_confidence("transformed_history", 0.2, 0.4, 0.75, config)
    expected = 0.8 * math.exp(-1.2 * 0.2) * math.exp(-0.7 * 0.4) * 0.75
    assert actual == pytest.approx(expected)


def test_confidence_never_increases_with_age_or_odom_distance():
    config = ConfidenceConfig()
    base = boundary_confidence("transformed_history", 0.0, 0.0, 1.0, config)
    older = boundary_confidence("transformed_history", 0.5, 0.0, 1.0, config)
    farther = boundary_confidence("transformed_history", 0.0, 1.0, 1.0, config)
    assert older <= base
    assert farther <= base


def test_support_normalization_and_inferred_provenance_are_explicit():
    config = ConfidenceConfig(minimum_full_support_count=5)
    assert support_factor(0, config) == 0.0
    assert support_factor(3, config) == pytest.approx(0.6)
    assert support_factor(8, config) == 1.0
    transformed = transform_boundary_sample(inferred_sample(), forward_delta(0.2))
    assert transformed.source == "inferred_boundary"
```

- [ ] **Step 2: Add RED fusion tests**

```python
def test_current_observation_overrides_conflicting_history_and_shortens_horizon():
    builder = make_confidence_builder(conflict_distance_m=0.30)
    builder.update(old_corridor_extending_to(8.0), zero_delta(), 1.0)
    fused = builder.update(current_corridor_with_wall_at(3.0), forward_delta(0.1), 1.1)
    assert fused.trusted_horizon_m <= 3.0
    assert all(sample.source != "transformed_history" for sample in fused.left if sample.point.x <= 3.0)


def test_odom_jump_clears_history_and_marks_degraded():
    builder = make_confidence_builder()
    builder.update(two_sided_corridor(), zero_delta(), 1.0)
    fused = builder.update(empty_corridor(), jump_delta(dx_m=2.0), 1.1)
    assert fused.left == ()
    assert fused.right == ()
    assert fused.odom_degraded
```

- [ ] **Step 3: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_confidence_aware_corridor.py -q
```

Expected: FAIL because the confidence-aware builder does not exist.

- [ ] **Step 4: Implement confidence, source precedence, and bounded history**

Use exactly:

```python
confidence = (
    source_weight
    * math.exp(-config.lambda_time * age_s)
    * math.exp(-config.lambda_distance * odom_distance_m)
    * support_factor
)
return min(1.0, max(0.0, confidence))
```

Set first experimental defaults to current `1.0`, history `0.8`, inferred `0.5`, `lambda_time=1.2 s^-1`, `lambda_distance=0.7 m^-1`, and minimum confidence `0.35`. Define `support_factor = clamp(support_count / minimum_full_support_count, 0, 1)` with `minimum_full_support_count=5`. An inferred point retains source `inferred_boundary` even after temporal transformation, so it receives inferred source weight plus time/distance decay; transformation must never promote it to history weight. Store every value in `vda_rhp_full.yaml`, not as hidden constants. Retain history only below `0.75 s` and `2.0 m` accumulated odom distance. Reject overlap conflicts above `0.30 m` lateral distance or `0.45 rad` heading error and truncate the continuous corridor at the first conflict station.

- [ ] **Step 5: Run GREEN plus frozen-baseline regressions and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core \
  src/slash_navigation/vda_rhp_planner/config/vda_rhp_full.yaml
git commit -m "feat: add confidence-aware temporal corridor"
```

Expected: all core tests pass and the baseline tests retain their previous expected values.

### Task 2: Complete the Minimum C1 Trusted-Horizon Dependency

**Files:**
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/trusted_horizon.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_trusted_horizon.py`

**Interfaces:**
- `compute_trusted_horizon(corridor, footprint, config) -> TrustedHorizonResult`.
- The result contains horizon, first rejection station, and a typed rejection reason.

- [ ] **Step 1: Write RED continuity and footprint tests**

```python
def test_horizon_stops_at_first_low_confidence_station():
    corridor = straight_corridor(stations=[0, 1, 2, 3, 4], confidences=[1, 1, 0.2, 1, 1])
    result = compute_trusted_horizon(corridor, footprint(), horizon_config(min_confidence=0.35))
    assert result.horizon_m == pytest.approx(1.0)
    assert result.reason == "LOW_CONFIDENCE"


def test_horizon_stops_before_width_cannot_fit_inflated_footprint():
    corridor = variable_width_corridor([(0.0, 2.0), (2.0, 2.0), (3.0, 0.70)])
    result = compute_trusted_horizon(corridor, footprint(width_m=0.29), horizon_config())
    assert result.horizon_m < 3.0
    assert result.reason == "INSUFFICIENT_WIDTH"


def test_untrusted_history_after_gap_cannot_extend_horizon():
    corridor = corridor_with_station_gap(gap_start_m=3.0, gap_end_m=4.0, history_end_m=8.0)
    result = compute_trusted_horizon(corridor, footprint(), horizon_config(max_gap_m=0.35))
    assert result.horizon_m <= 3.0
    assert result.reason == "DISCONTINUOUS"
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_trusted_horizon.py -q
```

Expected: FAIL because `trusted_horizon.py` does not exist.

- [ ] **Step 3: Implement a forward-only station scan**

Define trusted support as the closed interval `[0, L_trusted]`, where `L_trusted` is the last fully valid station before a failure. Iterate stations in increasing `s_m`; exclude the first station with confidence below threshold, gap above `0.35 m`, track width unable to contain the physical footprint plus immutable `0.43 m` clearance, current/history conflict, or non-finite geometry. Do not bridge a failed station with farther history. Return `0.0 m` when no forward station is valid.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: derive continuous trusted corridor horizon"
```

Stop C1 implementation at this tested provenance/conflict/trusted-horizon boundary until C2 has a measurable standalone result. Richer covariance models or additional historical-boundary policies are later C1 ablations, not prerequisites for the primary C2 gate.

### Task 3: Implement and Gate C2 Visibility-Latency-Speed Coupling and Actuation-Time Compensation

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/visibility_speed_envelope.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_visibility_speed_envelope.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/actuation_state_prediction.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_actuation_state_prediction.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/state_time_alignment.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_state_time_alignment.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/full_method_tracking.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_full_method_tracking.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/delay_estimator.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/delay_calibration.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_delay_estimator.py`
- Create: `docs/research/vda_rhp_c2_gate.md`

**Interfaces:**
- `visibility_speed_limit(trusted_horizon_m, delay_s, config) -> float`.
- `build_speed_envelope(trajectory, trusted_horizon_m, measured_delay_s, front_clearance_m, vehicle_state, config) -> SpeedEnvelope`.
- `SpeedEnvelope.selected_mps` is the minimum of all named gates.
- `EndToEndDelayEstimator.predict_before_frame(scan_age_s, planner_p95_s, tracker_p95_s) -> DelayPrediction` uses the hashed Plan-02 calibration; `observe_after_frame(actual_components) -> None` updates the proposed-method rolling window only.
- `align_state_to_tracker_invocation(samples, tracker_invocation, max_forward_s, vehicle_contract) -> AlignedVehicleState` is the only state-alignment entry point. It accepts `TimedVehicleState` samples and a tracker-invocation `MonotonicTimePoint` carrying the same boot-scoped basis ID, uses a two-point interpolation when bracketed or at most `0.020 s` of measured-speed/yaw-rate forward propagation when no right sample exists, and always returns a state stamped exactly at tracker invocation.
- `ActuationStateInput(aligned_state: AlignedVehicleState, acquisition_time: MonotonicTimePoint, tracker_invocation_time: MonotonicTimePoint, measured_acceleration_mps2, commanded_speed_mps, commanded_steering_rad, measured_e2e_delay_s)` is a finite immutable C2-only input. It rejects basis mismatch and any state stamp detached from tracker invocation; `acquisition_to_state_s` is a derived read-only property, never a caller-supplied duration.
- `predict_actuation_state(inputs, vehicle_contract) -> ActuationStatePrediction` retains full measured E2E delay in its input for audit but propagates only `measured_e2e_delay_s - inputs.acquisition_to_state_s`; it returns `predicted_state: VehicleState` plus that exact `propagated_delay_s`, has no ROS imports, and has no default/nominal delay.
- `track_full_method(inputs, vehicle_contract, tracker, reference, now_s, predictor) -> FullMethodTrackingResult` is the sole ROS-free C2 adapter: it invokes the predictor exactly once and passes only `prediction.predicted_state` to the unchanged tracker signature.

- [ ] **Step 1: Write RED closed-form and monotonicity tests**

```python
import inspect

import pytest

from vda_rhp_core.actuation_state_prediction import (
    ActuationStateInput,
    predict_actuation_state,
)
from vda_rhp_core.full_method_tracking import track_full_method
from vda_rhp_core.models import VehicleState
from vda_rhp_core.paper_ltv_tracker import PaperLtvTracker
from vda_rhp_core.state_time_alignment import (
    AlignedVehicleState,
    MonotonicTimePoint,
    TimedVehicleState,
    align_state_to_tracker_invocation,
)
from vda_rhp_core.visibility_speed_envelope import (
    SpeedEnvelopeConfig,
    build_speed_envelope,
    visibility_speed_limit,
)
from vda_rhp_planner.delay_estimator import EndToEndDelayEstimator


def config():
    return SpeedEnvelopeConfig(
        brake_deceleration_mps2=5.0,
        tracking_margin_m=0.20,
        footprint_margin_m=0.50,
        uncertainty_margin_m=0.30,
        lateral_acceleration_limit_mps2=6.0,
        hardware_speed_limit_mps=5.0,
    )


def test_visibility_limit_satisfies_stopping_equation_at_root():
    speed = visibility_speed_limit(5.0, 0.10, config())
    required = speed * 0.10 + speed * speed / 10.0 + 1.0
    assert required == pytest.approx(5.0, abs=1e-6)


@pytest.mark.parametrize("horizon_a,horizon_b", [(2.0, 3.0), (3.0, 8.0)])
def test_longer_trusted_horizon_never_reduces_visibility_limit(horizon_a, horizon_b):
    assert visibility_speed_limit(horizon_a, 0.1, config()) <= \
        visibility_speed_limit(horizon_b, 0.1, config())


@pytest.mark.parametrize("delay_a,delay_b", [(0.05, 0.10), (0.10, 0.30)])
def test_more_delay_never_increases_visibility_limit(delay_a, delay_b):
    assert visibility_speed_limit(5.0, delay_b, config()) <= \
        visibility_speed_limit(5.0, delay_a, config())
```

- [ ] **Step 2: Write RED minimum-gate test**

```python
def test_selected_speed_is_minimum_of_named_limits():
    envelope = build_speed_envelope(
        constant_curvature_trajectory(curvature_inv_m=0.50, remaining_m=6.0),
        trusted_horizon_m=8.0,
        measured_delay_s=0.10,
        front_clearance_m=6.0,
        vehicle_state=vehicle_state(speed_mps=2.0),
        config=config(),
    )
    assert envelope.selected_mps == min(
        envelope.visibility_mps,
        envelope.curvature_mps,
        envelope.remaining_length_mps,
        envelope.ttc_mps,
        envelope.steering_rate_mps,
        envelope.hardware_mps,
    )


def test_delay_estimator_rejects_missing_or_unhashed_calibration():
    with pytest.raises(ValueError, match="delay calibration"):
        EndToEndDelayEstimator.from_calibration(
            calibration(sample_count=0, artifact_sha256=""))


def test_baseline_tracker_signature_remains_delay_free():
    assert "delay" not in inspect.signature(PaperLtvTracker.track).parameters


def monotonic_time(seconds, basis_id="boot-7"):
    return MonotonicTimePoint(seconds=seconds, basis_id=basis_id)


def aligned_input(
        *, state=VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
        acquisition_s=1.00, invocation_s=1.10, e2e_s=0.18,
        acceleration=0.0, command_speed=2.0, command_steering=0.0,
        basis_id="boot-7"):
    invocation = monotonic_time(invocation_s, basis_id)
    return ActuationStateInput(
        aligned_state=AlignedVehicleState(state, invocation, "INTERPOLATED"),
        acquisition_time=monotonic_time(acquisition_s, basis_id),
        tracker_invocation_time=invocation,
        measured_acceleration_mps2=acceleration,
        commanded_speed_mps=command_speed,
        commanded_steering_rad=command_steering,
        measured_e2e_delay_s=e2e_s,
    )


def test_two_point_interpolation_stamps_exact_tracker_invocation():
    samples = (
        TimedVehicleState(
            VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
            monotonic_time(1.00)),
        TimedVehicleState(
            VehicleState(0.4, 0.0, 0.0, 2.0, 0.0, 0.0),
            monotonic_time(1.04)),
    )
    invocation = monotonic_time(1.02)
    aligned = align_state_to_tracker_invocation(
        samples, invocation, max_forward_s=0.020,
        vehicle_contract=vehicle_contract())
    assert aligned.stamp == invocation
    assert aligned.alignment_mode == "INTERPOLATED"
    assert aligned.state.x_m == pytest.approx(0.20)


def test_short_forward_propagation_is_bounded_and_exactly_stamped():
    invocation = monotonic_time(1.01)
    aligned = align_state_to_tracker_invocation(
        (TimedVehicleState(
            VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
            monotonic_time(1.00)),),
        invocation, max_forward_s=0.020,
        vehicle_contract=vehicle_contract())
    assert aligned.stamp == invocation
    assert aligned.alignment_mode == "SHORT_FORWARD"
    assert aligned.state.x_m == pytest.approx(0.02)


def test_state_alignment_rejects_older_latest_state():
    with pytest.raises(ValueError, match="older latest"):
        align_state_to_tracker_invocation(
            (TimedVehicleState(
                VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
                monotonic_time(1.00)),),
            monotonic_time(1.10), max_forward_s=0.020,
            vehicle_contract=vehicle_contract())


def test_state_alignment_rejects_mixed_monotonic_clock():
    with pytest.raises(ValueError, match="mixed monotonic clock"):
        align_state_to_tracker_invocation(
            (TimedVehicleState(
                VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
                monotonic_time(1.00, "boot-6")),),
            monotonic_time(1.01, "boot-7"), max_forward_s=0.020,
            vehicle_contract=vehicle_contract())


def test_zero_remaining_delay_returns_complete_original_vehicle_state():
    inputs = aligned_input(
        state=VehicleState(1.0, -2.0, 0.4, 2.0, 0.1, 0.7),
        acquisition_s=1.00, invocation_s=1.10, e2e_s=0.10,
        command_steering=0.1,
    )
    identity = predict_actuation_state(inputs, vehicle_contract())
    assert identity.predicted_state == inputs.aligned_state.state
    assert identity.propagated_delay_s == 0.0


def test_full_e2e_audit_value_propagates_only_remaining_delay():
    inputs = aligned_input(acquisition_s=1.00, invocation_s=1.10, e2e_s=0.18)
    propagated = predict_actuation_state(inputs, vehicle_contract())
    assert inputs.measured_e2e_delay_s == pytest.approx(0.18)
    assert inputs.acquisition_to_state_s == pytest.approx(0.10)
    assert propagated.predicted_state.x_m == pytest.approx(0.16)
    assert propagated.predicted_state.y_m == pytest.approx(0.0)
    assert propagated.propagated_delay_s == pytest.approx(0.08)


def test_prediction_respects_vehicle_acceleration_and_steering_rate_limits():
    inputs = aligned_input(
        acquisition_s=1.00, invocation_s=1.00, e2e_s=0.20,
        acceleration=100.0, command_speed=5.0, command_steering=0.42)
    predicted = predict_actuation_state(inputs, vehicle_contract())
    assert predicted.predicted_state.speed_mps <= \
        vehicle_contract().hardware_speed_limit_mps
    assert abs(predicted.predicted_state.steering_rad) <= \
        vehicle_contract().maximum_angle_rad
    assert abs(predicted.predicted_state.steering_rad - \
               inputs.aligned_state.state.steering_rad) \
        <= vehicle_contract().maximum_steering_rate_radps * 0.20


@pytest.mark.parametrize("delay", [-0.01, float("nan"), float("inf")])
def test_prediction_rejects_invalid_measured_delay(delay):
    with pytest.raises(ValueError, match="measured.*delay"):
        predict_actuation_state(
            aligned_input(
                acquisition_s=1.00, invocation_s=1.00, e2e_s=delay),
            vehicle_contract(),
        )


def test_input_rejects_state_stamp_detached_from_tracker_invocation():
    with pytest.raises(ValueError, match="aligned state.*tracker invocation"):
        ActuationStateInput(
            aligned_state=AlignedVehicleState(
                VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
                monotonic_time(1.01), "SHORT_FORWARD"),
            acquisition_time=monotonic_time(1.00),
            tracker_invocation_time=monotonic_time(1.02),
            measured_acceleration_mps2=0.0,
            commanded_speed_mps=2.0,
            commanded_steering_rad=0.0,
            measured_e2e_delay_s=0.10,
        )


def test_input_rejects_mixed_clock_or_e2e_shorter_than_derived_state_age():
    with pytest.raises(ValueError, match="same monotonic basis"):
        ActuationStateInput(
            aligned_state=AlignedVehicleState(
                VehicleState(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
                monotonic_time(1.10, "boot-7"), "INTERPOLATED"),
            acquisition_time=monotonic_time(1.00, "boot-6"),
            tracker_invocation_time=monotonic_time(1.10, "boot-7"),
            measured_acceleration_mps2=0.0,
            commanded_speed_mps=2.0,
            commanded_steering_rad=0.0,
            measured_e2e_delay_s=0.18,
        )
    with pytest.raises(ValueError, match="acquisition-to-state"):
        aligned_input(acquisition_s=1.00, invocation_s=1.10, e2e_s=0.09)


@pytest.mark.parametrize("speed_mps,steering_rad", [
    (-0.01, 0.0), (5.01, 0.0), (2.0, 0.421), (2.0, -0.421),
])
def test_prediction_rejects_commands_outside_canonical_bounds(
        speed_mps, steering_rad):
    with pytest.raises(ValueError, match="commanded.*canonical bounds"):
        predict_actuation_state(
            aligned_input(command_speed=speed_mps,
                          command_steering=steering_rad),
            vehicle_contract(),
        )


@pytest.mark.parametrize("speed_mps,steering_rad", [
    (float("nan"), 0.0), (float("inf"), 0.0),
    (2.0, float("nan")), (2.0, float("inf")),
])
def test_prediction_rejects_nonfinite_commands(speed_mps, steering_rad):
    with pytest.raises(ValueError, match="finite"):
        aligned_input(command_speed=speed_mps,
                      command_steering=steering_rad)


def test_ros_free_full_method_adapter_passes_prediction_to_unchanged_tracker():
    predictor = RecordingActuationStatePredictor()
    tracker = RecordingPaperLtvTracker()
    result = track_full_method(
        inputs=aligned_input(),
        vehicle_contract=vehicle_contract(),
        tracker=tracker,
        reference=curved_reference(),
        now_s=1.0,
        predictor=predictor,
    )
    assert predictor.call_count == 1
    assert result.prediction.propagated_delay_s == pytest.approx(0.08)
    assert tracker.last_state == result.prediction.predicted_state
    assert result.tracking == tracker.last_result
    assert "delay" not in inspect.signature(PaperLtvTracker.track).parameters
```

- [ ] **Step 3: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_visibility_speed_envelope.py \
  src/slash_navigation/vda_rhp_core/test/test_state_time_alignment.py \
  src/slash_navigation/vda_rhp_core/test/test_actuation_state_prediction.py \
  src/slash_navigation/vda_rhp_core/test/test_full_method_tracking.py \
  src/slash_navigation/vda_rhp_planner/test/test_delay_estimator.py -q
```

Expected: FAIL because the speed envelope, stamped state-time alignment, actuation-time state predictor, and full-method tracking adapter do not exist.

- [ ] **Step 4: Implement the positive quadratic root and named gates**

Let available distance be:

```python
available = max(
    0.0,
    trusted_horizon_m
    - config.tracking_margin_m
    - config.footprint_margin_m
    - config.uncertainty_margin_m,
)
```

Return the positive root:

```python
root = (
    -config.brake_deceleration_mps2 * delay_s
    + math.sqrt(
        (config.brake_deceleration_mps2 * delay_s) ** 2
        + 2.0 * config.brake_deceleration_mps2 * available
    )
)
```

The curvature gate is `sqrt(a_y_max / max(abs(kappa), epsilon))`. Compute and report visibility, curvature, committed remaining length, TTC, steering-rate, and hardware limits separately, then select their minimum. Reject negative/non-finite delay and non-finite trajectory values instead of clamping them to optimistic values.

Use the same positive braking root with `committed_remaining_m` for the remaining-length gate. Define the front-clearance/TTC gate as:

```python
ttc_limit = max(
    0.0,
    (front_clearance_m - config.footprint_margin_m)
    / (config.minimum_ttc_s + measured_delay_s),
)
```

For steering rate, compute `delta(s)=atan(wheelbase_m * curvature(s))` and `abs(d_delta/ds)` on the sampled path, then use `max_steering_rate_radps / max(abs(d_delta/ds), epsilon)`. Test each gate independently by making it the unique minimum. When current speed exceeds `selected_mps`, report `overspeed_mps` and `required_deceleration_mps2`; do not pretend the cap is already achieved.

Load command-transport and actuator-response P95 from the hashed Plan-02 artifact with at least 500 samples. Before each `vda_rhp_full` frame, predict delay as the maximum of rolling observed E2E P95 and `scan age + planner P95 + tracker P95 + calibrated command/actuator P95`. After planning/tracking, observe the actual components. Immediately before proposed-method publication, recompute the C2 cap with actual elapsed time plus calibrated transport/actuator terms. The estimator must reject missing, stale, zero-sample, non-finite, or hash-mismatched calibration. It is never instantiated by the baseline variant.

Define the monotonic time and stamped-state types exactly once in `state_time_alignment.py`:

```python
from typing import Tuple


@dataclass(frozen=True)
class MonotonicTimePoint:
    seconds: float
    basis_id: str

    def __post_init__(self):
        if not math.isfinite(self.seconds) or not self.basis_id:
            raise ValueError("monotonic time point must be finite and named")


@dataclass(frozen=True)
class TimedVehicleState:
    state: VehicleState
    stamp: MonotonicTimePoint


@dataclass(frozen=True)
class AlignedVehicleState:
    state: VehicleState
    stamp: MonotonicTimePoint
    alignment_mode: str

    def __post_init__(self):
        if self.alignment_mode not in {"EXACT", "INTERPOLATED", "SHORT_FORWARD"}:
            raise ValueError("invalid state alignment mode")


def align_state_to_tracker_invocation(
    samples: Tuple[TimedVehicleState, ...],
    tracker_invocation: MonotonicTimePoint,
    max_forward_s: float,
    vehicle_contract: VehicleContract,
) -> AlignedVehicleState:
    if not samples:
        raise ValueError("state alignment requires a left sample")
    if not math.isfinite(max_forward_s) or not 0.0 <= max_forward_s <= 0.020:
        raise ValueError("short-forward bound must be within 0.020 s")
    if any(sample.stamp.basis_id != tracker_invocation.basis_id
           for sample in samples):
        raise ValueError("mixed monotonic clock basis")
    if any(right.stamp.seconds <= left.stamp.seconds
           for left, right in zip(samples, samples[1:])):
        raise ValueError("state samples must be strictly monotonic")
    left = next(
        (sample for sample in reversed(samples)
         if sample.stamp.seconds <= tracker_invocation.seconds), None)
    if left is None:
        raise ValueError("state alignment requires a left sample")
    if left.stamp == tracker_invocation:
        return AlignedVehicleState(left.state, tracker_invocation, "EXACT")
    right = next(
        (sample for sample in samples
         if sample.stamp.seconds > tracker_invocation.seconds), None)
    if right is not None:
        alpha = ((tracker_invocation.seconds - left.stamp.seconds) /
                 (right.stamp.seconds - left.stamp.seconds))
        yaw_delta = math.atan2(
            math.sin(right.state.yaw_rad - left.state.yaw_rad),
            math.cos(right.state.yaw_rad - left.state.yaw_rad))
        state = VehicleState(
            x_m=lerp(left.state.x_m, right.state.x_m, alpha),
            y_m=lerp(left.state.y_m, right.state.y_m, alpha),
            yaw_rad=wrap_angle(left.state.yaw_rad + alpha * yaw_delta),
            speed_mps=lerp(left.state.speed_mps, right.state.speed_mps, alpha),
            steering_rad=lerp(
                left.state.steering_rad, right.state.steering_rad, alpha),
            yaw_rate_radps=lerp(
                left.state.yaw_rate_radps, right.state.yaw_rate_radps, alpha),
        )
        return AlignedVehicleState(state, tracker_invocation, "INTERPOLATED")
    dt = tracker_invocation.seconds - left.stamp.seconds
    if not 0.0 < dt <= max_forward_s:
        raise ValueError("older latest state exceeds short-forward bound")
    midpoint_yaw = left.state.yaw_rad + 0.5 * left.state.yaw_rate_radps * dt
    state = VehicleState(
        x_m=left.state.x_m + left.state.speed_mps * math.cos(midpoint_yaw) * dt,
        y_m=left.state.y_m + left.state.speed_mps * math.sin(midpoint_yaw) * dt,
        yaw_rad=wrap_angle(
            left.state.yaw_rad + left.state.yaw_rate_radps * dt),
        speed_mps=left.state.speed_mps,
        steering_rad=left.state.steering_rad,
        yaw_rate_radps=left.state.yaw_rate_radps,
    )
    validate_vehicle_state(state, vehicle_contract)
    return AlignedVehicleState(state, tracker_invocation, "SHORT_FORWARD")
```

Interpolation must validate both source states and the interpolated output against `VehicleContract`; the abbreviated `lerp`, `wrap_angle`, and `validate_vehicle_state` helpers above are private, deterministic, and fail closed on non-finite values. A right sample after invocation selects interpolation; forward propagation is available only when no such right sample exists. Tests also cover missing-left, non-monotonic samples, shortest-angle yaw interpolation, and the exact `0.020 s` bound.

Define the ROS-free prediction types exactly once in `actuation_state_prediction.py`:

```python
@dataclass(frozen=True)
class ActuationStateInput:
    aligned_state: AlignedVehicleState
    acquisition_time: MonotonicTimePoint
    tracker_invocation_time: MonotonicTimePoint
    measured_acceleration_mps2: float
    commanded_speed_mps: float
    commanded_steering_rad: float
    measured_e2e_delay_s: float

    @property
    def acquisition_to_state_s(self) -> float:
        return self.tracker_invocation_time.seconds - self.acquisition_time.seconds

    def __post_init__(self):
        if not math.isfinite(self.measured_e2e_delay_s) or \
                self.measured_e2e_delay_s < 0.0:
            raise ValueError("measured E2E delay must be finite and non-negative")
        basis_ids = {
            self.aligned_state.stamp.basis_id,
            self.acquisition_time.basis_id,
            self.tracker_invocation_time.basis_id,
        }
        if len(basis_ids) != 1:
            raise ValueError("state times must use the same monotonic basis")
        if self.aligned_state.stamp != self.tracker_invocation_time:
            raise ValueError("aligned state stamp must equal tracker invocation")
        if not 0.0 <= self.acquisition_to_state_s <= self.measured_e2e_delay_s:
            raise ValueError(
                "derived acquisition-to-state time must be within E2E delay")
        values = (self.measured_acceleration_mps2, self.commanded_speed_mps,
                  self.commanded_steering_rad)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("actuation prediction input must be finite")


@dataclass(frozen=True)
class ActuationStatePrediction:
    predicted_state: VehicleState
    propagated_delay_s: float

    def __post_init__(self):
        if not math.isfinite(self.propagated_delay_s) or \
                self.propagated_delay_s < 0.0:
            raise ValueError("propagated delay must be finite and non-negative")


def predict_actuation_state(
    inputs: ActuationStateInput,
    vehicle_contract: VehicleContract,
) -> ActuationStatePrediction:
    if not math.isfinite(inputs.measured_e2e_delay_s) or \
            inputs.measured_e2e_delay_s < 0.0:
        raise ValueError("measured E2E delay must be finite and non-negative")
    if not 0.0 <= inputs.commanded_speed_mps <= \
            vehicle_contract.hardware_speed_limit_mps:
        raise ValueError("commanded speed is outside canonical bounds")
    if abs(inputs.commanded_steering_rad) > \
            vehicle_contract.maximum_angle_rad:
        raise ValueError("commanded steering is outside canonical bounds")
    state = inputs.aligned_state.state
    remaining_delay_s = (
        inputs.measured_e2e_delay_s - inputs.acquisition_to_state_s)
    if remaining_delay_s == 0.0:
        return ActuationStatePrediction(state, 0.0)
    dt = remaining_delay_s
    acceleration = min(
        vehicle_contract.maximum_acceleration_mps2,
        max(-vehicle_contract.conservative_brake_deceleration_mps2,
            inputs.measured_acceleration_mps2),
    )
    command_speed = inputs.commanded_speed_mps
    speed_low = min(state.speed_mps, command_speed)
    speed_high = max(state.speed_mps, command_speed)
    speed = min(speed_high, max(speed_low, state.speed_mps + acceleration * dt))
    steering_step = min(
        vehicle_contract.maximum_steering_rate_radps * dt,
        max(-vehicle_contract.maximum_steering_rate_radps * dt,
            inputs.commanded_steering_rad - state.steering_rad),
    )
    steering = min(vehicle_contract.maximum_angle_rad,
                   max(-vehicle_contract.maximum_angle_rad,
                       state.steering_rad + steering_step))
    mean_speed = 0.5 * (state.speed_mps + speed)
    model_yaw_rate = speed * math.tan(steering) / vehicle_contract.wheelbase_m
    mean_yaw_rate = 0.5 * (state.yaw_rate_radps + model_yaw_rate)
    midpoint_yaw = state.yaw_rad + 0.5 * mean_yaw_rate * dt
    predicted = VehicleState(
        x_m=state.x_m + mean_speed * math.cos(midpoint_yaw) * dt,
        y_m=state.y_m + mean_speed * math.sin(midpoint_yaw) * dt,
        yaw_rad=math.atan2(math.sin(state.yaw_rad + mean_yaw_rate * dt),
                           math.cos(state.yaw_rad + mean_yaw_rate * dt)),
        speed_mps=speed,
        steering_rad=steering,
        yaw_rate_radps=model_yaw_rate,
    )
    return ActuationStatePrediction(predicted, dt)
```

Implement `predict_actuation_state` over the estimator's full measured-derived `DelayPrediction.e2e_delay_s`, retained unchanged in `ActuationStateInput` for audit, but propagate only `remaining_delay_s = measured_e2e_delay_s - inputs.acquisition_to_state_s`. The property is derived only from the same-basis acquisition and tracker-invocation time points; an unstamped `VehicleState` or separately supplied duration is not representable. Validate canonical command bounds before the zero-remaining-delay branch: reject commanded speed outside `[0, hardware_speed_limit_mps]` and commanded steering outside `[-maximum_angle_rad, maximum_angle_rad]` instead of clamping either command. When remaining delay is exactly zero, return `ActuationStatePrediction(inputs.aligned_state.state, 0.0)` so every `VehicleState` field, including measured `yaw_rate_radps`, is identical. For nonzero remaining delay, clamp measured acceleration to the canonical braking/acceleration limits, advance speed without overshooting the validated command, and move steering toward the validated command by at most `maximum_steering_rate_radps * remaining_delay_s` before enforcing the propagated steering-angle bound. Use the trapezoidal yaw rate between current measured odom yaw rate and `v_pred * tan(delta_pred) / wheelbase`, then midpoint yaw to propagate `(x, y, yaw)`. Return every propagated value and the exact remaining delay; reject invalid state, command, contract, or time instead of substituting zero. This module owns the only actuation-time prediction type and function. It must not import or modify `PaperLtvTracker`, and the baseline adapter must never call it.

Define the adapter result and implementation exactly once in `full_method_tracking.py`:

```python
@dataclass(frozen=True)
class FullMethodTrackingResult:
    prediction: ActuationStatePrediction
    tracking: TrackingResult


def track_full_method(
    inputs: ActuationStateInput,
    vehicle_contract: VehicleContract,
    tracker: PaperLtvTracker,
    reference: ReferenceTrajectory,
    now_s: float,
    predictor: Callable[
        [ActuationStateInput, VehicleContract], ActuationStatePrediction
    ],
) -> FullMethodTrackingResult:
    prediction = predictor(inputs, vehicle_contract)
    tracking = tracker.track(prediction.predicted_state, reference, now_s)
    return FullMethodTrackingResult(prediction, tracking)
```

This pure adapter is the integration boundary available to the standalone C2 gate before C3 begins. It validates the predictor output type and tracker result, calls neither ROS nor a mutable global, and is never imported by the baseline adapter.

- [ ] **Step 5: Run GREEN, record the standalone C2 gate, and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test \
  src/slash_navigation/vda_rhp_planner/test -q
git add src/slash_navigation/vda_rhp_core \
  src/slash_navigation/vda_rhp_planner \
  docs/research/vda_rhp_c2_gate.md
git commit -m "feat: couple trusted visibility delay and speed"
```

`vda_rhp_c2_gate.md` must record the frozen baseline commit, calibration hash/count, minimum-C1 configuration, C2-only configuration, monotonicity tests, exact two-point interpolation and `<= 0.020 s` short-forward alignment at tracker invocation, older-latest/missing-left/non-monotonic/mixed-basis rejection, exact same-monotonic-clock delay-component accounting, the `0.18 - 0.10 = 0.08 s` no-double-count proof, complete-state zero-remaining-delay identity, nonzero remaining-delay propagation, canonical command-bound rejection, proof that the ROS-free `track_full_method` adapter consumes the typed prediction before C3, proof that the frozen baseline tracker remains delay-free, current-scan conflict cases, and paired C2-off/C2-on shadow or replay metrics. Mark `C2_GATE: PASS` only when every hard safety gate remains unchanged and C2 produces the predicted monotone speed response. A failed or missing C2 gate stops before Task 4.

### Task 4: Implement C3 Allocation Only After the Baseline and C2 Gates

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/deadline_allocator.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_deadline_allocator.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_c2_gate.py`

**Interfaces:**
- `AllocationInputs` contains the eight approved geometric/compute inputs plus `scan_age_s`, `predicted_e2e_delay_s`, and derived `required_braking_distance_m` needed by the approved C3 claim.
- `DeadlineAllocator.allocate(inputs) -> PlannerBudget`.
- `TierBudget.can_enter(tier) -> bool` reads its injected monotonic clock and checks predicted tier cost plus reserve before work begins.
- `PlannerBudget` carries corridor validation/history time, planning horizon, reference sampling distance, OSQP solve/polish time, speed-profile pass count, and publish/control reserve. It never selects discrete lateral or heading samples.

- [ ] **Step 1: Write RED policy and invariant tests**

```python
def test_short_horizon_allocates_validation_before_refinement():
    budget = allocator().allocate(inputs(trusted_horizon_m=2.0, width_variance=0.02))
    assert budget.qp_polish_iterations == 0
    assert budget.speed_profile_passes == budget.minimum_speed_profile_passes
    assert budget.corridor_validation_fraction > budget.qp_polish_fraction


def test_complex_corridor_increases_qp_budget_not_safety_resolution():
    budget = allocator().allocate(inputs(
        trusted_horizon_m=8.0,
        curvature_p95=0.5,
        width_variance=0.4,
    ))
    assert budget.qp_solve_budget_s > budget.minimum_qp_solve_budget_s
    assert budget.collision_check_ds_m <= 0.10
    assert budget.minimum_clearance_m == 0.43


def test_tier_cannot_start_after_deadline_with_injected_clock():
    clock = FakeClock([1.000, 1.008, 1.021])
    gate = TierBudget(frame_start_s=1.000, deadline_s=1.020, clock=clock)
    assert gate.can_enter(1)
    assert gate.can_enter(2)
    assert not gate.can_enter(3)


def test_boundary_history_budget_is_nonzero_when_short_horizon_needs_validation():
    budget = allocator().allocate(inputs(trusted_horizon_m=2.0, width_variance=0.02))
    assert budget.corridor_history_budget_s > 0.0
    assert budget.planning_horizon_m <= 2.0


def test_age_delay_and_braking_pressure_reduce_optional_compute():
    nominal = allocator().allocate(inputs(scan_age_s=0.01,
        predicted_e2e_delay_s=0.06, required_braking_distance_m=1.0))
    pressured = allocator().allocate(inputs(scan_age_s=0.12,
        predicted_e2e_delay_s=0.25, required_braking_distance_m=3.5))
    assert pressured.qp_polish_iterations <= nominal.qp_polish_iterations
    assert pressured.speed_profile_passes <= nominal.speed_profile_passes
    assert pressured.corridor_validation_fraction >= nominal.corridor_validation_fraction


def test_c3_refuses_to_start_without_frozen_baseline_and_c2_pass(tmp_path):
    with pytest.raises(ValueError, match="C2_GATE: PASS"):
        validate_c3_preflight(baseline_gate_path(), tmp_path / "missing_c2_gate.md")
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_c2_gate.py \
  src/slash_navigation/vda_rhp_core/test/test_deadline_allocator.py -q
```

Expected: FAIL because the allocator does not exist.

- [ ] **Step 3: Implement the deterministic allocation table**

Before allocation, validate the frozen Plan-02 baseline gate and exact `C2_GATE: PASS` document/configuration hashes. At frame start, allocate from the previous completed corridor summary before optional history fusion begins. Define scan period as the median positive source-stamp difference over the last 20 scans and reject it if it differs from the configured sensor period by more than `20%`. Define previous planner P95 as NumPy linear percentile over the last 100 completed frames after a 20-frame warmup. Compute corridor curvature P95 from absolute three-point Menger curvature on paired center stations and width variance as population variance over trusted stations. Compute `required_braking_distance_m` with the same C2 delay/braking equation; define age pressure as `scan_age/scan_period`, delay pressure as `predicted_e2e_delay/scan_period`, and braking pressure as `required_braking_distance/max(trusted_horizon, epsilon)`.

Use `frame_budget_s = beta * scan_period_s`, default `beta=0.70`, with `control_publish_reserve_s=0.005`. Preserve at least one safe seed, collision sampling no coarser than `0.10 m`, and all immutable safety values. Use three policy branches:

```text
trusted_horizon < stopping_distance + 1.0 m:
  current-scan safe reference only, no QP polish, one forward/backward speed pass,
  45% corridor validation reserve
curvature_p95 > 0.25 1/m or width_variance > 0.20 m^2:
  full normal-offset QP budget and up to 2 OSQP polish iterations
otherwise:
  nominal normal-offset QP budget and up to 3 speed-profile passes
```

As any age/delay/braking pressure rises, monotonically reduce optional OSQP polish and extra speed-profile passes and reserve more time for input/corridor validation; never increase optional compute under worse pressure. Reduce optional work when previous planner P95 exceeds `0.70 * scan_period`; never respond by reducing safety resolution, changing the normal-offset feasible bounds, or increasing timeouts. Estimate each tier's required time from its rolling 200-frame P99 plus `20%` guard. `can_enter` returns true only when remaining time covers that estimate plus publish/control reserve. Publish the three pressure values and allocation decision for ablation evidence.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add trusted-horizon deadline allocator"
```

### Task 5: Integrate the Tiered VDA-RHP Core

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/vda_rhp_core.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_vda_rhp_core.py`

**Interfaces:**
- `VdaRhpPlannerCore.plan(frame, deadline_s, predicted_e2e_delay_s) -> PlannerResult`.
- Tier 0 revalidates the committed path, Tier 1 builds the mandatory current-scan safe seed, Tier 2 completes the normal-offset QP, Tier 3 optionally completes OSQP polish/resampling, and Tier 4 completes the mandatory first and any allocated additional forward/backward speed-profile passes.

- [ ] **Step 1: Write RED tier completion tests with a fake clock**

```python
def test_deadline_after_tier_one_returns_only_validated_safe_seed():
    planner = make_vda_planner(clock=clock_expiring_after_tier(1))
    result = planner.plan(open_frame(), deadline_s=0.020,
                          predicted_e2e_delay_s=0.10)
    assert result.highest_completed_tier == 1
    assert result.mode == "DEADLINE_FALLBACK"
    assert result.debug.selected_reference_source == "TIER1_SAFE_SEED"
    assert result.profiling.speed_profile_passes_completed == 0
    assert result.trajectory.minimum_clearance_m >= 0.43


def test_full_budget_refines_geometry_and_speed():
    planner = make_vda_planner(clock=non_expiring_clock())
    result = planner.plan(curved_frame(), deadline_s=0.050,
                          predicted_e2e_delay_s=0.10)
    assert result.highest_completed_tier == 4
    assert result.mode == "NORMAL"
    assert result.reference_qp_feasible
    assert result.reference_valid
    assert result.debug.selected_reference_source == "TIER4_QP_NEW"
    assert result.profiling.reference_qp_status in {"solved", "solved inaccurate"}
    assert result.profiling.qp_polish_iterations_completed > 0
    assert result.profiling.speed_profile_passes_completed > 1


def test_predicted_delay_is_consumed_by_selected_speed_profile():
    fast = make_vda_planner(clock=non_expiring_clock()).plan(
        curved_frame(), deadline_s=0.050, predicted_e2e_delay_s=0.05)
    delayed = make_vda_planner(clock=non_expiring_clock()).plan(
        curved_frame(), deadline_s=0.050, predicted_e2e_delay_s=0.20)
    assert delayed.trajectory.samples[0].speed_mps <= fast.trajectory.samples[0].speed_mps


def test_no_valid_commit_or_seed_returns_explicit_no_feasible_result():
    planner = make_vda_planner(clock=non_expiring_clock())
    result = planner.plan(blocked_frame(), deadline_s=0.050,
                          predicted_e2e_delay_s=0.10)
    assert result.mode == "NO_FEASIBLE_TRAJECTORY"
    assert result.failure_reason == "NO_SAFE_SEED"
    assert result.debug.selected_reference_source == "NONE"


def test_deadline_fallback_commit_and_ordinary_reuse_are_distinguishable():
    deadline = make_vda_planner(
        committed=valid_commit(), clock=clock_expiring_before_tier(1)).plan(
            open_frame(), deadline_s=0.020, predicted_e2e_delay_s=0.10)
    reused = make_vda_planner(
        committed=valid_commit(), clock=non_expiring_clock()).plan(
            scan_where_commit_is_preferred(), deadline_s=0.050,
            predicted_e2e_delay_s=0.10)
    assert deadline.debug.selected_reference_source == \
        "DEADLINE_FALLBACK_COMMIT"
    assert reused.debug.selected_reference_source == "COMMITTED_REUSE"
    assert deadline.profiling.speed_profile_passes_completed == 0
    assert reused.profiling.speed_profile_passes_completed == 0
```

- [ ] **Step 2: Write RED safety-invariance test**

```python
def test_allocator_output_cannot_relax_vehicle_limits():
    planner = make_vda_planner(allocator=malicious_allocator(
        minimum_clearance_m=0.10,
        collision_check_ds_m=0.50,
    ))
    with pytest.raises(ValueError, match="immutable safety"):
        planner.plan(open_frame(), deadline_s=0.050,
                     predicted_e2e_delay_s=0.10)


def test_allocated_corridor_budget_is_consumed_before_reference_qp():
    corridor = RecordingCorridorBuilder()
    planner = make_vda_planner(corridor_builder=corridor,
                               clock=non_expiring_clock())
    result = planner.plan(curved_frame(), deadline_s=0.050,
                          predicted_e2e_delay_s=0.10)
    assert corridor.history_budget_s_received > 0.0
    assert result.highest_completed_tier >= 2
```

- [ ] **Step 3: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_vda_rhp_core.py -q
```

Expected: FAIL because `VdaRhpPlannerCore` does not exist.

- [ ] **Step 4: Implement tier commits as atomic replacements**

First build the mandatory current-scan corridor and validate raw-scan safety. Run the allocator from prior-frame statistics and the current pre-frame delay prediction. Tier 0 revalidates the committed path against the current scan. Tier 1 completes current-scan safe-seed construction. Before Tier 2, pass `corridor_history_budget_s` and the deadline token to temporal association/conflict validation; if that optional work expires, retain the complete current-scan corridor and seed. Tier 2 solves the bounded normal-offset QP using the allocated planning horizon, reference spacing, and QP time limit. Tier 3 may complete only the allocated OSQP polish iterations and reference resampling. Tier 4 completes the mandatory first and then any allocated additional forward/backward speed-profile passes. Every speed-profile call must receive `predicted_e2e_delay_s`; a zero/default value is forbidden.

Keep `best_complete_result` initialized to a revalidated committed trajectory or `None`, then atomically replace it with the validated Tier-1 seed when that seed is the safer complete result. Tiers 2 and 3 update only a private working geometry; they never replace the returnable result because they do not yet carry the required speed profile. Only after Tier 4 completes at least one whole forward/backward pass and every safety gate may the QP reference atomically replace `best_complete_result`. At each atomic selection, set the embedded typed `selected_reference_source` in the same replacement: `TIER4_QP_NEW` only for that new Tier-4 QP commit, `COMMITTED_REUSE` for an ordinary revalidated committed selection, `TIER1_SAFE_SEED` for the current-frame safe seed, `DEADLINE_FALLBACK_COMMIT` when a deadline forces return of the prior complete commit, and `NONE` when no valid result exists. Corridor association, the QP solve, each polish iteration, each resampling operation, and each complete forward/backward speed-profile pass must cooperatively check the deadline token at bounded boundaries; OSQP receives its remaining time limit. Discard a scan before work if its age already exceeds the configured input deadline. If predicted P99 plus reserve cannot fit, do not enter the stage. If a stage reaches the deadline, discard its partial work and return the previous complete result with `DEADLINE_FALLBACK`. If no complete result exists, return explicit controlled-braking failure.

Every success and failure constructs the canonical Plan-01 `PlannerResult` with exhaustive `PlannerDebugEvidence` and `PlannerProfiling` embedded. The planner core populates every planner-owned Debug field (validity, trusted horizon, gates, source/status, history/switch/violation counts) and `reference_qp_status`, `allocated_corridor_history_ms`, allocated/completed polish iterations, allocated/completed forward/backward passes, corridor/QP-solve/QP-polish/speed-profile timing, Tier 0-4 timing, and planning time directly at their owning stage, initially setting tracker-owned command/error values and tracking time to zero. Completed counts advance only after an entire iteration/pass commits. Universally require `0 <= speed_profile_passes_completed <= allocated_speed_profile_passes`; require a positive completion only when `selected_reference_source == TIER4_QP_NEW`, in which case Tier 4, feasible/valid reference-QP state, and at least one completed pass are mandatory. Reuse, Tier-1 seed, and deadline-fallback commit results may report zero completed passes because they did not newly execute/commit a Tier-4 speed-profile pass. After tracker/supervisor return, the adapter creates one immutable `dataclasses.replace` result copy whose embedded typed debug/profile copies add the command, tracking errors, final mode/flags, measured `tracking_ms`, and final `total_ms`, then wraps that final result in the canonical typed `PlannerEvidenceFrame` before either ROS evidence message is converted. No core or adapter may reconstruct or publish those values from a separate dictionary, mutable singleton, callback timer, or other side channel.

- [ ] **Step 5: Run GREEN, baseline regressions, and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: integrate tiered VDA-RHP planner core"
```

### Task 6: Implement the Reactive Safety Supervisor

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/reactive_safety_supervisor.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_reactive_safety_supervisor.py`

**Interfaces:**
- `ReactiveSafetySupervisor.decide(SupervisorInput(previous_command, requested_command, current_speed_mps, dt_s, tracker_success, planner_health)) -> SupervisorDecision`.
- States: `NORMAL`, `VISIBILITY_LIMITED`, `ODOM_DEGRADED`, `DEADLINE_FALLBACK`, `NO_FEASIBLE_TRAJECTORY`, `EMERGENCY_BRAKE`.

- [ ] **Step 1: Write RED precedence and finite-output tests**

```python
@pytest.mark.parametrize(
    "conditions,expected",
    [
        ({"emergency": True, "no_feasible": True}, "EMERGENCY_BRAKE"),
        ({"no_feasible": True, "odom_degraded": True}, "NO_FEASIBLE_TRAJECTORY"),
        ({"odom_degraded": True, "deadline_missed": True}, "ODOM_DEGRADED"),
        ({"deadline_missed": True, "visibility_limited": True}, "DEADLINE_FALLBACK"),
        ({"visibility_limited": True}, "VISIBILITY_LIMITED"),
        ({}, "NORMAL"),
    ],
)
def test_supervisor_state_precedence(conditions, expected):
    decision = supervisor().decide(supervisor_input(**conditions))
    assert decision.state == expected


def test_nonfinite_tracker_command_forces_emergency_zero_speed():
    decision = supervisor().decide(supervisor_input(command_speed=float("nan")))
    assert decision.state == "EMERGENCY_BRAKE"
    assert decision.speed_mps == 0.0
    assert math.isfinite(decision.steering_rad)


def test_odom_degraded_disables_history_and_caps_current_scan_seed_speed():
    decision = supervisor().decide(supervisor_input(odom_degraded=True, command_speed=3.0))
    assert decision.state == "ODOM_DEGRADED"
    assert not decision.temporal_history_allowed
    assert decision.speed_mps <= 1.0


def test_sudden_lower_visibility_cap_commands_maximum_safe_braking():
    decision = supervisor().decide(supervisor_input(
        current_speed=3.0,
        command_speed=3.0,
        visibility_speed_limit=1.0,
        previous_speed_command=3.0,
        dt_s=0.10,
    ))
    assert decision.state in ("VISIBILITY_LIMITED", "EMERGENCY_BRAKE")
    assert decision.speed_mps <= 3.0
    assert decision.applied_deceleration_mps2 == pytest.approx(5.0)


def test_steering_rate_uses_previous_command_and_dt():
    decision = supervisor().decide(supervisor_input(
        previous_steering=0.0,
        command_steering=0.42,
        dt_s=0.10,
    ))
    assert abs(decision.steering_rad) <= 0.14 + 1e-6


def test_tracker_failure_without_valid_commit_selects_controlled_braking():
    decision = supervisor().decide(supervisor_input(
        tracker_success=False,
        committed_valid=False,
        current_speed=2.0,
    ))
    assert decision.state == "NO_FEASIBLE_TRAJECTORY"
    assert decision.speed_mps < 2.0
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_reactive_safety_supervisor.py -q
```

Expected: FAIL because the supervisor does not exist.

- [ ] **Step 3: Implement precedence, final clamps, and watchdog decision**

Use the exact precedence in the test. Require finite `dt_s > 0`, previous command, current measured speed, requested command, and all speed gates. Apply visibility/hardware caps, steering angle, `maximum_steering_rate * dt_s`, `maximum_acceleration * dt_s`, and maximum-deceleration clamps at this final boundary. If current speed is above a newly reduced cap, request maximum validated braking and escalate to `EMERGENCY_BRAKE` when the current-speed stopping-distance constraint is already violated. Tracker failure with a revalidated committed command may select `DEADLINE_FALLBACK`; tracker failure without one selects controlled `NO_FEASIBLE_TRAJECTORY` braking. Stale scan or command watchdog expiry selects `EMERGENCY_BRAKE` with zero target speed; a bounded steering angle may be held briefly to avoid an instantaneous wheel snap.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add VDA-RHP degradation supervisor"
```

### Task 7: Wire Full-Method ROS Evidence Using the Existing C2 Delay Estimator

**Files:**
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/reactive_anytime_planner_node.py`
- Modify: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/message_conversions.py` (created once by Plan 02 Task 6)
- Create: `src/slash_navigation/vda_rhp_planner/launch/vda_rhp_shadow.launch.py`
- Modify: `src/slash_navigation/vda_rhp_planner/setup.py`
- Verify: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/delay_estimator.py` (created and tested once in Task 3)
- Modify: `src/slash_navigation/vda_rhp_planner/config/vda_rhp_full.yaml`
- Verify: `src/slash_navigation/vda_rhp_planner/config/delay_calibration.yaml` (created and hashed once in Task 3)
- Verify: `src/slash_navigation/vda_rhp_planner/test/test_delay_estimator.py` (owned by Task 3)
- Create: `src/slash_navigation/vda_rhp_planner/test/test_full_method_contract.py`

**Interfaces:**
- Shared conversion/profile validation accepts only `rhp_2025_functional` or `vda_rhp_full`; the new `reactive_anytime_planner_node` executable itself requires `method_variant=vda_rhp_full`, while the frozen Plan-02 executable remains the only baseline node.
- The node imports the Task-3 `EndToEndDelayEstimator`; this task does not define, calibrate, or test a second delay model.
- The node imports Task 3's sole ROS-free state aligner and `track_full_method` adapter, supplies `ActuationStateInput` only an exact-invocation-stamped `AlignedVehicleState`, same-basis acquisition/invocation `MonotonicTimePoint` values, and the full measured-derived finite E2E delay, and lets the input derive `acquisition_to_state_s` before propagating only the remaining delay into the unchanged `PaperLtvTracker.track(state, reference, now_s)` call.
- After tracking, the node creates one canonical `PlannerEvidenceFrame`; shared `message_conversions.py` accepts only that typed envelope, never a bare `PlannerResult` or loose adapter fields.
- Baseline output profile is exactly `/vda_rhp/planner_debug`, `/vda_rhp/planner_profiling`, and `/vda_rhp/committed_trajectory`.
- Full-method output profile is exactly the baseline profile plus `/vda_rhp/temporal_corridor`.
- These four topics are evidence outputs only and are never privileged controller inputs.
- Profiling publishes every per-stage timing, QP solve/polish timing, completed and allocated polish iterations, completed and allocated forward/backward speed-profile passes, and dropped-input count. It publishes no discrete-search count.

- [ ] **Step 1: Write RED identity, topic-profile, and delay-consumption integration tests**

```python
def test_final_publish_recomputes_cap_from_actual_elapsed_delay():
    command = finalize_command(
        selected_trajectory(), requested_speed_mps=3.0,
        actual_delay_s=0.25, trusted_horizon_m=3.0,
    )
    assert command.speed_mps <= visibility_limit(3.0, 0.25)


def test_full_method_debug_cannot_report_baseline_identity():
    debug, _ = convert_evidence(full_method_evidence_frame())
    assert debug.method_variant == "vda_rhp_full"
    assert debug.tracker_backend == debug.TRACKER_OSQP_MPC


def test_topic_profiles_are_exact_and_evidence_only():
    baseline = (
        "/vda_rhp/planner_debug",
        "/vda_rhp/planner_profiling",
        "/vda_rhp/committed_trajectory",
    )
    assert output_topics("rhp_2025_functional") == baseline
    assert output_topics("vda_rhp_full") == baseline + (
        "/vda_rhp/temporal_corridor",
    )
    assert set(controller_input_topics()).isdisjoint(
        set(output_topics("vda_rhp_full")))


def test_full_method_consumes_task3_prediction_and_reports_qp_stages():
    frame = run_one_full_frame(task3_calibrated_estimator())
    result = frame.final_result
    profiling = result.profiling
    assert isinstance(frame, PlannerEvidenceFrame)
    assert result.predicted_e2e_delay_consumed
    assert profiling.reference_qp_status in {"solved", "solved inaccurate"}
    assert profiling.qp_solve_ms >= 0.0
    assert profiling.qp_polish_ms >= 0.0
    assert profiling.speed_profile_ms >= 0.0
    assert profiling.qp_polish_iterations_completed <= \
        profiling.allocated_qp_polish_iterations
    assert profiling.speed_profile_passes_completed <= \
        profiling.allocated_speed_profile_passes
    assert profiling.allocated_corridor_history_ms >= 0.0


def test_tracker_aligned_state_consumes_only_remaining_delay_once():
    predictor = RecordingActuationStatePredictor()
    tracker = RecordingPaperLtvTracker()
    frame = run_one_full_frame(task3_calibrated_estimator(
        measured_e2e_p95_s=0.18), predictor=predictor, tracker=tracker,
        elapsed_to_tracker_s=0.10, calibrated_command_actuator_s=0.04)
    assert predictor.last_input.measured_e2e_delay_s == pytest.approx(0.18)
    assert predictor.last_input.aligned_state.stamp == \
        predictor.last_input.tracker_invocation_time
    assert predictor.last_input.acquisition_time.basis_id == \
        predictor.last_input.tracker_invocation_time.basis_id
    assert predictor.last_input.acquisition_to_state_s == pytest.approx(0.10)
    assert predictor.last_prediction.propagated_delay_s == pytest.approx(0.08)
    assert tracker.last_state == predictor.last_prediction.predicted_state
    assert frame.e2e_delay_ms == pytest.approx(180.0)
    assert frame.acquisition_to_state_ms == pytest.approx(100.0)
    assert frame.propagated_remaining_delay_ms == pytest.approx(80.0)
    assert frame.final_result.predicted_e2e_delay_consumed
    assert "delay" not in inspect.signature(PaperLtvTracker.track).parameters


def test_message_conversion_accepts_only_typed_evidence_envelope():
    result = full_method_result_with_profile(reference_qp_status="solved",
        qp_solve_ms=4.0, allocated_qp_polish_iterations=2,
        qp_polish_iterations_completed=1,
        allocated_speed_profile_passes=3,
        speed_profile_passes_completed=2, allocated_corridor_history_ms=6.0)
    frame = full_method_evidence_frame(final_result=result,
        scan_age_ms=20.0, predicted_e2e_delay_ms=180.0,
        e2e_delay_ms=180.0, acquisition_to_state_ms=100.0,
        propagated_remaining_delay_ms=80.0, deadline_ms=70.0,
        dropped_scan_count=3, planner_queue_depth=1)
    debug, message = convert_evidence(frame)
    assert tuple(PLANNER_DEBUG_PAYLOAD_FIELDS) == tuple(
        field.name for field in fields(PlannerDebugEvidence))
    for name in PLANNER_DEBUG_PAYLOAD_FIELDS:
        assert getattr(debug, name) == getattr(result.debug, name)
    for name in PLANNER_PROFILING_RESULT_FIELDS:
        assert getattr(message, name) == getattr(result.profiling, name)
    for name in PLANNER_PROFILING_FRAME_FIELDS:
        assert getattr(message, name) == getattr(frame, name)
    assert message.highest_completed_tier == result.highest_completed_tier
    assert message.scan_stamp == seconds_to_ros_time(frame.scan_stamp_s)
    assert message.odom_stamp == seconds_to_ros_time(frame.odom_stamp_s)
    with pytest.raises(TypeError):
        convert_evidence(result)
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_planner/test/test_full_method_contract.py -q
```

Expected: FAIL because the full-method node wiring, exact output profiles, and conversion do not exist. The Task-3 estimator test already passes and remains an unchanged regression.

- [ ] **Step 3: Implement configuration separation and evidence publication**

Instantiate only `VdaRhpPlannerCore` in the new full-method node and require `method_variant=vda_rhp_full`; do not add a second adapter path for `Rhp2025BaselineCore` or modify the frozen Plan-02 baseline executable. Shared message/profile conversion rejects any identity other than the two approved values. Import and use the Task-3 estimator and its already-hashed calibration without creating another estimator type or calibration file. Reject a missing, stale, zero-sample, or hash-mismatched delay calibration. Require the LaserScan header stamp to remain the original MID360/simulator acquisition stamp through ground segmentation and PointCloud conversion; reject zero/future stamps.

Before calling `VdaRhpPlannerCore.plan`, compute a conservative prediction as the maximum of rolling measured E2E P95 and `current scan age + allocated tier P99 + tracker P95 + calibrated command/actuator P95`; pass it through the required `predicted_e2e_delay_s` argument. Capture a boot-scoped wall/ROS-to-steady bridge once and convert scan acquisition, every odom state, and tracker invocation into `MonotonicTimePoint` values with that same immutable basis ID; a callback may not relabel timestamps from another basis. At tracker invocation, call Task 3's sole `align_state_to_tracker_invocation`: use the surrounding two `TimedVehicleState` samples when present, otherwise allow only its measured-speed/yaw-rate forward propagation of at most `0.020 s`. Both paths return `AlignedVehicleState.stamp == tracker_invocation_time`; reject an older latest sample, missing left sample, mixed basis, non-monotonic samples, or future-only state.

Set full `tracking_e2e_delay_s` to `max(measured-derived pre-frame prediction, (tracker_invocation_time - acquisition_time) + calibrated command-transport/actuator P95)`. Pass the aligned stamped state, the two same-basis time points, full delay, measured acceleration, and strictly validated canonical-bounds command into `ActuationStateInput`; callers cannot pass an independent `acquisition_to_state_s`. Require its derived `0 <= acquisition_to_state_s <= tracking_e2e_delay_s` and call `track_full_method` exactly once. Its ROS-free predictor consumes only `tracking_e2e_delay_s - acquisition_to_state_s`, so acquisition-to-state time is not counted twice, and passes the predicted state into the unchanged `PaperLtvTracker.track(state, reference, now_s)` signature. The baseline node never executes this path. After tracking, observe actual components. Immediately before publication, recompute the visibility envelope using actual elapsed time to that point plus calibrated command/actuator terms and pass the tighter cap into the supervisor. Add counters/tests that fail if a full-method frame plans, aligns, tracks, or publishes without consuming the valid stamped alignment, delay, and typed actuation prediction.

After tracking/supervision, create one immutable replacement of `PlannerResult` whose embedded `PlannerDebugEvidence` copy adds typed command, tracking errors, final mode/flags and violation counts and whose embedded profile copy adds measured tracking and total timing; then construct one canonical Plan-01 `PlannerEvidenceFrame` around that final result. Populate every typed adapter-owned field: acquisition/odom stamps and ages; predicted and selected full E2E delay; acquisition-to-state and propagated remaining delay; optional instrumented ground-segmentation/conversion/transport breakdown; calibrated command-transport/actuator components; frame deadline and miss; dropped/invalid scan/odom counts; queue depth; utility and the three pressure values. The Plan-02 shared `message_conversions.py` still consumes only this envelope and uses its exhaustive mapping tuples: every complete Debug field is copied from `frame.final_result.debug`, every core profiling field from `frame.final_result.profiling`, and every adapter profiling field from the envelope, with exhaustive per-field equality tests for both baseline and full variants. No bare `PlannerResult`, tuple return, loose dictionary, mutable callback accumulator, reconstructed planner/debug metric, or other evidence side channel is allowed. Publish the complete typed evidence every frame. Clear history and committed state on ROS clock rollback. Do not publish discrete-search-count telemetry.

`vda_rhp_full.yaml` must contain C1 defaults from Task 1, `beta=0.70`, the immutable `vehicle.yaml` reference, the Task-3 delay-calibration path and hash, full OSQP tracker backend, scan timeout `0.25 s`, odom timeout `0.25 s`, and output `/drive_vda_shadow`.

Register `vda_rhp_full = vda_rhp_planner.reactive_anytime_planner_node:main` and update `setup.py` so `vda_rhp_shadow.launch.py`, `vda_rhp_full.yaml`, and the existing Task-3 `delay_calibration.yaml` are installed into the planner package share directory. The new launch file starts only the full-method executable, defaults to `/drive_vda_shadow`, and rejects production-drive publication without the explicit gate. Configure the exact baseline and full-method output profiles above; add a graph-contract test proving no evidence output is consumed as a privileged controller input.

- [ ] **Step 4: Build, test, and inspect both variants**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_planner
source install/setup.bash
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test \
  src/slash_navigation/vda_rhp_planner/test -q
```

Expected: all tests pass and frozen baseline tests remain unchanged.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_planner
git commit -m "feat: expose full VDA-RHP ROS evidence"
```

### Task 8: Run the Non-Relayed Full-Method Shadow Gate

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_vda_rhp_shadow.yaml`
- Create: `docs/research/vda_rhp_shadow_gate.md`

- [ ] **Step 1: Create a 60-second shadow case in domain 142**

Set the controller ProcessSpec to `ros2 launch vda_rhp_planner vda_rhp_shadow.launch.py method_variant:=vda_rhp_full params_file:=/home/jetson/slash_ws/install/vda_rhp_planner/share/vda_rhp_planner/config/vda_rhp_full.yaml command_topic:=/drive_vda_shadow allow_production_drive:=false`. Use `relay_enabled: false`, `/drive_sim` for the bridge input, and exactly `/vda_rhp/planner_debug`, `/vda_rhp/planner_profiling`, `/vda_rhp/committed_trajectory`, and `/vda_rhp/temporal_corridor` as evidence outputs. Keep `auto_reset_on_collision: false`; prove none of those evidence topics is a controller input.

- [ ] **Step 2: Run from a fully stopped isolated state**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
scripts/run_vda_rhp_benchmark.sh \
  --manifest src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_vda_rhp_shadow.yaml \
  --results-root results/vda_rhp
```

Expected: 60 seconds of evidence with zero simulator motion because relay is disabled.

- [ ] **Step 3: Check the shadow hard gates**

Require all of:

```text
method_variant = vda_rhp_full on 100% of debug frames
tracker_backend = OSQP_MPC on 100% of command frames
reference_qp_feasible rate >= 80%
committed coverage >= 95%
QP solve, optional polish, and forward/backward speed-profile pass telemetry present on 100% of profiling frames
minimum clearance >= 0.43 m
NaN/Inf count = 0
planner deadline miss rate < 1%
scan and odom age slope magnitude < 0.01 s/s
no publisher to /drive or /drive_sim from the planner
```

- [ ] **Step 4: Record evidence and commit**

Write commands, commit, configuration hashes, topic graph, metric values, and any failed gate into `vda_rhp_shadow_gate.md`.

```bash
git add \
  src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_vda_rhp_shadow.yaml \
  docs/research/vda_rhp_shadow_gate.md
git commit -m "docs: record VDA-RHP shadow gate"
```

## Exit Criteria

- C1 confidence follows the approved deterministic equation and current observations dominate conflicts.
- Trusted horizon stops at the first low-confidence, discontinuous, conflicting, or footprint-infeasible station.
- Visibility speed limits are monotone non-increasing as horizon shrinks or measured delay grows.
- The allocator changes compute allocation but cannot change any safety or vehicle gate.
- Every deadline return is a fully validated committed path, safe seed, or explicit braking state.
- The supervisor emits exactly one of the six approved states and performs final finite/clamp/watchdog enforcement.
- ROS evidence proves method identity, tracker backend, stage timing, message age, reference-QP feasibility, polish/pass allocation and completion, and committed coverage.
- The 60-second shadow gate passes before any relay or hardware command is allowed.
