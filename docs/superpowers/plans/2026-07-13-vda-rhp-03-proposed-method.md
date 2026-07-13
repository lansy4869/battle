# VDA-RHP Proposed Method Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement the three approved contributions—confidence-aware temporal corridor, visibility/latency/speed coupling, and deadline-aware compute allocation—on top of the frozen 2025 functional baseline without weakening any safety gate.

**Architecture:** `ConfidenceAwareCorridorBuilder` fuses current, transformed-history, and inferred boundaries with explicit provenance and bounded lifetime. `VisibilitySpeedEnvelope` converts trusted horizon, measured end-to-end delay, braking capability, path curvature, and immutable vehicle limits into a monotone speed cap. `DeadlineAllocator` selects candidate density and refinement tiers before each frame, while `VdaRhpPlannerCore` always retains a fully validated committed path or conservative seed. A ROS-independent supervisor converts planner/tracker health into one of six observable degradation states.

**Tech Stack:** Python 3.8, NumPy, SciPy, OSQP, pytest, ROS 2 Foxy adapters from the preceding plans.

## Global Constraints

- Complete and freeze the baseline in `2026-07-13-vda-rhp-02-2025-functional-baseline.md` first.
- Require `NOVELTY_GATE: OPEN` and an approved C1/C2/C3 overlap decision before changing proposed-method code.
- Keep `rhp_2025_functional` configuration, candidate grid, and speed policy byte-for-byte unchanged while implementing `vda_rhp_full`.
- Never lower `0.43 m` minimum footprint clearance, enlarge steering/curvature limits, shrink the footprint, reduce scan collision resolution, or raise the hardware limit through the allocator.
- A current scan conflict always dominates transformed history and shortens the trusted horizon.
- Invalid odom disables temporal fusion; it never increases confidence or speed.
- Use `time.monotonic()` or an injected monotonic clock for compute deadlines. Use message stamps only for transport age.
- Load command-transport and actuator-response P95 only from a versioned calibration artifact with source, timestamp, sample count, and hash; never invent a nominal delay.
- Never return a partially evaluated candidate. Deadline fallback can return only a revalidated committed trajectory, a validated safe seed, or controlled braking.
- Keep all C1/C2/C3 logic in `vda_rhp_core`; ROS conversion and scheduling stay in `vda_rhp_planner`.
- Run the full frozen-baseline test set after every contribution task.

---

### Task 1: Implement C1 Point Confidence and Conflict Handling

**Files:**
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/temporal_corridor.py`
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

### Task 2: Compute Trusted Horizon from Continuous Corridor Support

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

### Task 3: Implement C2 Visibility-Latency-Speed Coupling

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/visibility_speed_envelope.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_visibility_speed_envelope.py`

**Interfaces:**
- `visibility_speed_limit(trusted_horizon_m, delay_s, config) -> float`.
- `build_speed_envelope(trajectory, trusted_horizon_m, measured_delay_s, front_clearance_m, vehicle_state, config) -> SpeedEnvelope`.
- `SpeedEnvelope.selected_mps` is the minimum of all named gates.

- [ ] **Step 1: Write RED closed-form and monotonicity tests**

```python
import pytest

from vda_rhp_core.visibility_speed_envelope import (
    SpeedEnvelopeConfig,
    visibility_speed_limit,
)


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
```

- [ ] **Step 3: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_visibility_speed_envelope.py -q
```

Expected: FAIL because the speed envelope does not exist.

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

- [ ] **Step 5: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: couple trusted visibility delay and speed"
```

### Task 4: Implement C3 Deterministic Deadline Allocation

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/deadline_allocator.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_deadline_allocator.py`

**Interfaces:**
- `AllocationInputs` contains the eight approved geometric/compute inputs plus `scan_age_s`, `predicted_e2e_delay_s`, and derived `required_braking_distance_m` needed by the approved C3 claim.
- `DeadlineAllocator.allocate(inputs) -> PlannerBudget`.
- `TierBudget.can_enter(tier) -> bool` reads its injected monotonic clock and checks predicted tier cost plus reserve before work begins.
- `PlannerBudget` explicitly carries `corridor_history_budget_s`, `planning_horizon_m`, `trajectory_ds_m`, candidate/heading/offset sets, and speed-refinement iterations.

- [ ] **Step 1: Write RED policy and invariant tests**

```python
def test_short_horizon_allocates_validation_before_refinement():
    budget = allocator().allocate(inputs(trusted_horizon_m=2.0, width_variance=0.02))
    assert budget.speed_refinement_iterations == 0
    assert budget.candidate_count == budget.minimum_safe_candidate_count
    assert budget.boundary_validation_fraction > budget.speed_refinement_fraction


def test_complex_corridor_increases_lateral_regions_not_safety_resolution():
    budget = allocator().allocate(inputs(
        trusted_horizon_m=8.0,
        curvature_p95=0.5,
        width_variance=0.4,
    ))
    assert len(budget.lateral_offset_regions) >= 3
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
    assert pressured.candidate_count <= nominal.candidate_count
    assert pressured.speed_refinement_iterations <= nominal.speed_refinement_iterations
    assert pressured.boundary_validation_fraction >= nominal.boundary_validation_fraction
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_deadline_allocator.py -q
```

Expected: FAIL because the allocator does not exist.

- [ ] **Step 3: Implement the deterministic allocation table**

At frame start, allocate from the previous completed corridor summary before optional history fusion begins. Define scan period as the median positive source-stamp difference over the last 20 scans and reject it if it differs from the configured sensor period by more than `20%`. Define previous planner P95 as NumPy linear percentile over the last 100 completed frames after a 20-frame warmup. Compute corridor curvature P95 from absolute three-point Menger curvature on paired center stations and width variance as population variance over trusted stations. Compute `required_braking_distance_m` with the same C2 delay/braking equation; define age pressure as `scan_age/scan_period`, delay pressure as `predicted_e2e_delay/scan_period`, and braking pressure as `required_braking_distance/max(trusted_horizon, epsilon)`.

Use `frame_budget_s = beta * scan_period_s`, default `beta=0.70`, with `control_publish_reserve_s=0.005`. Preserve at least one safe seed, collision sampling no coarser than `0.10 m`, and all immutable safety values. Use three policy branches:

```text
trusted_horizon < stopping_distance + 1.0 m:
  1 safe seed, no speed refinement, 45% boundary validation reserve
curvature_p95 > 0.25 1/m or width_variance > 0.20 m^2:
  9 coarse candidates, 3 lateral regions, 3 heading samples
otherwise:
  5 coarse candidates, 1 lateral region, up to 3 speed refinements
```

As any age/delay/braking pressure rises, monotonically reduce optional candidates/speed refinement and reserve more time for input/corridor validation; never increase optional compute under worse pressure. Reduce candidate count when previous planner P95 exceeds `0.70 * scan_period`; never respond by reducing safety resolution or increasing timeouts. Estimate each tier's required time from its rolling 200-frame P99 plus `20%` guard. `can_enter` returns true only when remaining time covers that estimate plus publish/control reserve. Publish the three pressure values and allocation decision for ablation evidence.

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
- Tier 0 validates committed path, Tier 1 builds safe seed, Tier 2 evaluates coarse candidates, Tier 3 refines geometry, Tier 4 refines speed.

- [ ] **Step 1: Write RED tier completion tests with a fake clock**

```python
def test_deadline_after_tier_one_returns_only_validated_safe_seed():
    planner = make_vda_planner(clock=clock_expiring_after_tier(1))
    result = planner.plan(open_frame(), deadline_s=0.020,
                          predicted_e2e_delay_s=0.10)
    assert result.highest_completed_tier == 1
    assert result.mode == "DEADLINE_FALLBACK"
    assert result.trajectory.minimum_clearance_m >= 0.43


def test_full_budget_refines_geometry_and_speed():
    planner = make_vda_planner(clock=non_expiring_clock())
    result = planner.plan(curved_frame(), deadline_s=0.050,
                          predicted_e2e_delay_s=0.10)
    assert result.highest_completed_tier == 4
    assert result.mode == "NORMAL"
    assert result.candidate_feasible > 0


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


def test_allocated_corridor_budget_is_consumed_before_coarse_candidates():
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

First build the mandatory current-scan corridor and validate raw-scan safety. Run the allocator from prior-frame statistics and the current pre-frame delay prediction. Tier 0 revalidates committed path against the current scan. Tier 1 completes current-scan safe-seed construction. Before Tier 2, pass `corridor_history_budget_s` and the deadline token to temporal association/conflict validation; if that optional work expires, retain the complete current-scan corridor and seed. Tier 2 uses the allocated planning horizon, trajectory spacing, offsets, headings, and candidate count. Tiers 3/4 consume only their allocated refinement values. Every speed-profile call must receive `predicted_e2e_delay_s`; a zero/default value is forbidden.

Keep `best_complete_result` initialized to a revalidated committed trajectory or `None`. After each tier completes and passes every safety gate, atomically replace it. All corridor association, candidate batches, and refinement loops must cooperatively check the deadline token at bounded batch boundaries; OSQP receives its remaining time limit. Discard a scan before work if its age already exceeds the configured input deadline. If predicted P99 plus reserve cannot fit, do not enter the tier. If a batch reaches the deadline, discard its partial work and return the previous complete result with `DEADLINE_FALLBACK`. If no complete result exists, return explicit controlled-braking failure.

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

### Task 7: Wire Full-Method ROS Evidence and Delay Measurement

**Files:**
- Modify: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/reactive_anytime_planner_node.py`
- Modify: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/message_conversions.py`
- Modify: `src/slash_navigation/vda_rhp_planner/setup.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/delay_estimator.py`
- Modify: `src/slash_navigation/vda_rhp_planner/config/vda_rhp_full.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/config/delay_calibration.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_delay_estimator.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_full_method_contract.py`

**Interfaces:**
- Parameter `method_variant` accepts only `rhp_2025_functional` or `vda_rhp_full`.
- `EndToEndDelayEstimator` computes `tau_e2e = sensor_pipeline_age + corridor + planning + tracking + calibrated_command_transport_p95 + calibrated_actuator_response_p95`. The aggregate sensor-pipeline age runs from original acquisition stamp to planner receipt and therefore already includes ground segmentation, PointCloud-to-LaserScan, and ROS transport without double counting.
- `predict_before_frame(scan_age_s, planner_budget, tracking_p95_s) -> DelayPrediction` returns a conservative value before geometry/speed planning; `observe_after_frame(actual_components) -> None` updates rolling windows.
- Profiling publishes every per-stage timing and dropped-input count.

- [ ] **Step 1: Write RED delay and identity tests**

```python
def test_end_to_end_delay_is_sum_of_measured_components():
    estimator = EndToEndDelayEstimator.from_calibration(calibration(
        command_transport_p95_s=0.003,
        actuator_response_p95_s=0.035,
        sample_count=500,
        artifact_sha256="4f8c7c8c3f5b1e0a4f2c39fe8f7d4fb65f1ea6eb12f27d43a8a597e3fded4bb2",
    ))
    estimate = estimator.update(
        scan_age_s=0.012,
        corridor_s=0.006,
        planning_s=0.020,
        tracking_s=0.004,
    )
    assert estimate.current_s == pytest.approx(0.080)


def test_observed_delay_updates_next_frame_prediction_and_core_input():
    estimator = calibrated_estimator()
    first = estimator.predict_before_frame(0.010, budget_p99_s=0.020,
                                           tracking_p95_s=0.004)
    estimator.observe_after_frame(sensor_pipeline_s=0.030, corridor_s=0.010,
                                  planning_s=0.040, tracking_s=0.008)
    second = estimator.predict_before_frame(0.010, budget_p99_s=0.020,
                                            tracking_p95_s=0.004)
    assert second.e2e_delay_s >= first.e2e_delay_s
    assert second.e2e_delay_s >= 0.030 + 0.010 + 0.040 + 0.008 + 0.003 + 0.035


def test_final_publish_recomputes_cap_from_actual_elapsed_delay():
    command = finalize_command(
        selected_trajectory(), requested_speed_mps=3.0,
        actual_delay_s=0.25, trusted_horizon_m=3.0,
    )
    assert command.speed_mps <= visibility_limit(3.0, 0.25)


def test_full_method_debug_cannot_report_baseline_identity():
    debug = convert_debug(full_method_result(), tracker_backend="osqp_mpc")
    assert debug.method_variant == "vda_rhp_full"
    assert debug.tracker_backend == debug.TRACKER_OSQP_MPC
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_planner/test/test_delay_estimator.py \
  src/slash_navigation/vda_rhp_planner/test/test_full_method_contract.py -q
```

Expected: FAIL because the estimator and full method conversion do not exist.

- [ ] **Step 3: Implement configuration separation and evidence publication**

Instantiate `Rhp2025BaselineCore` only for the baseline variant and `VdaRhpPlannerCore` only for the full variant. Reject unknown variants. Reject a missing, stale, zero-sample, or hash-mismatched delay calibration. Require the LaserScan header stamp to remain the original MID360/simulator acquisition stamp through ground segmentation and PointCloud conversion; reject zero/future stamps.

Before calling `VdaRhpPlannerCore.plan`, compute a conservative prediction as the maximum of rolling actual E2E P95 and `current scan age + allocated tier P99 + tracker P95 + calibrated command/actuator P95`; pass it through the required `predicted_e2e_delay_s` argument. After planning/tracking, observe actual components. Immediately before publication, recompute the visibility envelope using actual elapsed time to that point plus calibrated command/actuator terms and pass the tighter cap into the supervisor. Add a counter/test that fails if a VDA frame planned or published without consuming a valid prediction.

Publish acquisition-to-receipt sensor-pipeline age, optional instrumented ground-segmentation/conversion/transport breakdown, corridor/planning/tracking time, predicted and observed delay, calibrated command/actuator components, frame deadline, highest completed tier, deadline miss, and superseded input counts every frame. Clear history and committed state on ROS clock rollback.

`vda_rhp_full.yaml` must contain C1 defaults from Task 1, `beta=0.70`, the immutable `vehicle.yaml` reference, the delay-calibration path and hash, full OSQP tracker backend, scan timeout `0.25 s`, odom timeout `0.25 s`, and output `/drive_vda_shadow`.

Populate `delay_calibration.yaml` from the committed `results/vda_rhp/calibration/spielberg_sim_delay.yaml` artifact produced by Plan 02. Preserve its source bag hashes and sample count; do not substitute the illustrative values used by the unit-test fixture.

Update `setup.py` so `vda_rhp_full.yaml` and `delay_calibration.yaml` are installed into the planner package share directory used by launch.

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

Set the controller ProcessSpec to `ros2 launch vda_rhp_planner vda_rhp_shadow.launch.py method_variant:=vda_rhp_full params_file:=/home/jetson/slash_ws/install/vda_rhp_planner/share/vda_rhp_planner/config/vda_rhp_full.yaml command_topic:=/drive_vda_shadow allow_production_drive:=false`. Use `relay_enabled: false`, `/drive_sim` for the bridge input, and all approved evidence topics. Keep `auto_reset_on_collision: false`.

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
candidate_feasible rate >= 80%
committed coverage >= 95%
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
- ROS evidence proves method identity, tracker backend, stage timing, message age, candidate feasibility, and committed coverage.
- The 60-second shadow gate passes before any relay or hardware command is allowed.
