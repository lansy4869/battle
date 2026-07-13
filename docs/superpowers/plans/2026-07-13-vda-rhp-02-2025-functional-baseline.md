# 2025 Mapless RHP Functional Baseline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and freeze a clearly labeled functional reproduction of the publicly described 2025 mapless method: current-scan local corridor, short-term odom transformation, receding minimum-curvature trajectory, committed-path reuse, and constrained MPC tracking.

**Architecture:** `vda_rhp_core` implements scan validation, local boundary extraction, SE(2) history transformation, quintic trajectory candidates, safety gates, committed-path management, and a persistent OSQP tracker. `vda_rhp_planner` provides a latest-only ROS adapter and publishes only `/drive_vda_shadow`. The baseline deliberately excludes VDA-RHP confidence decay, visibility-delay speed coupling, and dynamic deadline allocation so later comparisons are causal.

**Tech Stack:** ROS 2 Foxy, Python 3.8, NumPy 1.22, SciPy 1.10, OSQP 0.6.7, pytest, F1TENTH gym.

## Global Constraints

- Complete `2026-07-13-vda-rhp-01-foundation-harness.md` first.
- Require `NOVELTY_GATE: OPEN` in `docs/research/vda_rhp/innovation_boundary.md`; if it is closed, stop before this plan and report the missing full-text evidence.
- Name this method `rhp_2025_functional`; never label it an exact reproduction while the evidence matrix marks B25 `PROVISIONAL`.
- Do not import ROS packages from `vda_rhp_core`.
- Do not subscribe to `/map`, TF global pose, a racerline, centerline, or simulator ground truth in the planner.
- Permit short-term odom only for relative transformations and actuation-delay prediction.
- Use the raw current scan for an independent footprint collision gate; history can never override a current obstacle.
- Fix the vehicle footprint, `0.43 m` minimum clearance, curvature, curvature-rate, steering, steering-rate, acceleration, and hardware-speed gates in `config/vehicle.yaml`.
- Do not reuse `src/slash_controller/simple_mpc/scripts/mpc_node.py`; it is global-waypoint coupled and is not a validated tracker for this method.
- Default output is `/drive_vda_shadow`; production `/drive` remains locked.
- Write a RED test, run it, implement only the required behavior, run GREEN, and commit each task.

---

### Task 1: Add Immutable Sensor Inputs and SE(2) Transforms

**Files:**
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/input_validation.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/se2.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_input_validation.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_se2.py`

**Interfaces:**
- `LaserScanFrame.from_sequences(...) -> LaserScanFrame` copies arrays and makes them read-only.
- `validate_odom_delta(delta, config) -> bool` rejects stale, discontinuous, or non-finite motion.
- `transform_history_point(point, ego_delta) -> Point2D` expresses an old base-frame point in the current base frame.

- [ ] **Step 1: Write RED tests for ownership and transform direction**

```python
import math

import numpy as np

from vda_rhp_core.input_validation import LaserScanFrame
from vda_rhp_core.models import Point2D, PoseDelta2D
from vda_rhp_core.se2 import transform_history_point


def test_scan_frame_copies_and_freezes_input_ranges():
    ranges = np.array([1.0, 2.0, 3.0])
    frame = LaserScanFrame.from_sequences(ranges, -0.1, 0.1, 10.0, "laser")
    ranges[0] = 9.0
    assert frame.ranges_m[0] == 1.0
    assert not frame.ranges_m.flags.writeable


def test_forward_ego_motion_moves_old_point_backward_in_current_frame():
    old = Point2D(3.0, 0.0)
    delta = PoseDelta2D(1.0, 0.0, 0.0, 0.1, 1.0)
    current = transform_history_point(old, delta)
    assert current == Point2D(2.0, 0.0)


def test_positive_ego_yaw_rotates_old_forward_point_to_current_right():
    old = Point2D(2.0, 0.0)
    delta = PoseDelta2D(0.0, 0.0, math.pi / 2.0, 0.1, 0.0)
    current = transform_history_point(old, delta)
    assert np.allclose((current.x, current.y), (0.0, -2.0), atol=1e-9)
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_input_validation.py \
  src/slash_navigation/vda_rhp_core/test/test_se2.py -q
```

Expected: FAIL because `LaserScanFrame` and `transform_history_point` do not exist.

- [ ] **Step 3: Implement validation and inverse ego transform**

Use the explicit transform:

```python
def transform_history_point(point, ego_delta):
    translated_x = point.x - ego_delta.dx_m
    translated_y = point.y - ego_delta.dy_m
    cosine = math.cos(-ego_delta.dyaw_rad)
    sine = math.sin(-ego_delta.dyaw_rad)
    return Point2D(
        cosine * translated_x - sine * translated_y,
        sine * translated_x + cosine * translated_y,
    )
```

`LaserScanFrame.from_sequences` must reject unequal geometry, fewer than three beams, non-positive angle increment, a non-finite stamp, and a blank frame. Preserve `NaN`/`Inf` range entries for the extractor to classify as invalid; do not silently turn them into free space.

`validate_odom_delta` must reject `dt_s <= 0`, `dt_s > 0.25`, translation above `1.0 m` per sample, yaw change above `0.6 rad` per sample, and any non-finite field. Put these thresholds in `OdomValidationConfig`.

- [ ] **Step 4: Run GREEN and the no-ROS guard**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
```

Expected: all core tests pass, including `test_no_ros_imports.py`.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add immutable inputs and SE2 history transforms"
```

### Task 2: Extract a Current-Scan Local Corridor

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/temporal_corridor.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_current_corridor.py`

**Interfaces:**
- `extract_current_boundaries(scan, config) -> BoundaryObservation`.
- `build_current_corridor(observation, config) -> TemporalCorridor`.
- Each sample is ordered by forward arc length and reports direct observation state.

- [ ] **Step 1: Write RED tests for two-sided, one-sided, and invalid scans**

```python
import math

import numpy as np

from vda_rhp_core.input_validation import LaserScanFrame
from vda_rhp_core.temporal_corridor import CorridorConfig, build_current_corridor


def corridor_scan(left_range=1.0, right_range=1.0):
    angles = np.linspace(-1.2, 1.2, 241)
    ranges = np.empty(angles.shape)
    ranges[angles >= 0.0] = left_range
    ranges[angles < 0.0] = right_range
    return LaserScanFrame.from_sequences(
        ranges, float(angles[0]), float(angles[1] - angles[0]), 1.0, "laser"
    )


def test_symmetric_scan_builds_continuous_two_sided_corridor():
    corridor = build_current_corridor(corridor_scan(), CorridorConfig())
    assert corridor.left_directly_observed
    assert corridor.right_directly_observed
    assert len(corridor.left) >= 5
    assert len(corridor.left) == len(corridor.right)


def test_missing_left_boundary_is_inferred_with_lower_source_weight():
    corridor = build_current_corridor(corridor_scan(left_range=np.inf), CorridorConfig())
    assert not corridor.left_directly_observed
    assert corridor.right_directly_observed
    assert all(sample.source == "inferred_boundary" for sample in corridor.left)


def test_all_invalid_scan_produces_empty_discontinuous_corridor():
    scan = corridor_scan()
    invalid = LaserScanFrame.from_sequences(
        np.full(scan.ranges_m.shape, np.nan), scan.angle_min_rad,
        scan.angle_increment_rad, scan.stamp_s, scan.frame_id,
    )
    corridor = build_current_corridor(invalid, CorridorConfig())
    assert corridor.left == ()
    assert corridor.right == ()
    assert corridor.trusted_horizon_m == 0.0


def test_rear_clutter_is_removed_and_laser_extrinsic_is_applied():
    angles = np.linspace(-math.pi, math.pi, 721)
    ranges = np.full(angles.shape, 2.0)
    scan = LaserScanFrame.from_sequences(
        ranges, float(angles[0]), float(angles[1] - angles[0]), 1.0, "laser"
    )
    corridor = build_current_corridor(scan, CorridorConfig(laser_x_offset_m=0.12))
    assert all(sample.point.x > 0.0 for sample in corridor.left + corridor.right)
    assert min(sample.point.x for sample in corridor.left + corridor.right) >= 0.12
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_current_corridor.py -q
```

Expected: FAIL because `temporal_corridor.py` does not exist.

- [ ] **Step 3: Implement deterministic boundary extraction**

Implement these stages as separate pure functions:

```text
sanitize finite ranges inside [range_min_m, range_max_m]
convert polar beams to laser-frame Cartesian points, then apply configured laser-to-base SE(2)
discard base-frame points with x <= 0 before side association
split points by signed y into left and right hypotheses
remove adjacent jumps above association_distance_m
order each side by forward x and resample at corridor_ds_m
pair sides by forward station
infer one missing side from median validated width and local normal
reject stations whose width is outside [minimum_track_width_m, maximum_track_width_m]
```

Use default baseline values only in `CorridorConfig`: `corridor_ds_m=0.20`, `association_distance_m=0.60`, `nominal_track_width_m=2.0`, `minimum_track_width_m=0.80`, `maximum_track_width_m=4.0`, `range_min_m=0.05`, `range_max_m=30.0`, `laser_x_offset_m=0.12`, `laser_y_offset_m=0.0`, and `laser_yaw_rad=0.0`. These are experiment parameters or measured extrinsics, not mutable safety gates.

For this baseline plan, direct points receive confidence `1.0`, inferred points receive `0.5`, and no age/distance decay is applied. This fixed behavior is required for the later C1 ablation.

- [ ] **Step 4: Run GREEN**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_current_corridor.py -q
```

Expected: `3 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: extract current-scan local corridor"
```

### Task 3: Add Fixed-TTL Odom-Transformed History for the Baseline

**Files:**
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/temporal_corridor.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_baseline_history.py`

**Interfaces:**
- `BaselineCorridorHistory.update(current, delta, now_s) -> TemporalCorridor`.
- `BaselineCorridorHistory.clear()` on odom discontinuity or time rollback.

- [ ] **Step 1: Write RED lifecycle tests**

```python
from vda_rhp_core.models import PoseDelta2D
from vda_rhp_core.temporal_corridor import BaselineCorridorHistory


def test_history_is_transformed_and_removed_after_fixed_ttl(two_sided_corridor):
    history = BaselineCorridorHistory(ttl_s=0.50)
    history.update(two_sided_corridor, PoseDelta2D(0, 0, 0, 0.1, 0), 1.0)
    moved = history.update(empty_corridor(), PoseDelta2D(0.2, 0, 0, 0.1, 0.2), 1.1)
    assert moved.left[0].point.x < two_sided_corridor.left[0].point.x
    expired = history.update(empty_corridor(), PoseDelta2D(0, 0, 0, 0.5, 0), 1.6)
    assert expired.left == ()


def test_new_observation_replaces_overlapping_history(two_sided_corridor):
    history = BaselineCorridorHistory(ttl_s=0.50)
    history.update(two_sided_corridor, PoseDelta2D(0, 0, 0, 0.1, 0), 1.0)
    fused = history.update(shift_corridor(two_sided_corridor, 0.15),
                           PoseDelta2D(0, 0, 0, 0.1, 0), 1.1)
    assert fused.left[0].source == "current_scan"
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_baseline_history.py -q
```

Expected: FAIL because `BaselineCorridorHistory` does not exist.

- [ ] **Step 3: Implement bounded history**

Store accepted boundary segments with their observation stamp. On update, transform old points with `transform_history_point`, discard points with `x <= 0`, age above `0.50 s`, or outside current scan range, then associate by `0.35 m` distance and `0.45 rad` tangent heading. Current observations replace associated history. Clear all state when odom validation fails or `now_s` moves backward.

Do not add exponential confidence decay, conflict-derived trusted horizon, or dynamic TTL in this baseline.

- [ ] **Step 4: Run GREEN and regression tests**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
```

Expected: all core tests pass.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add fixed TTL receding corridor baseline"
```

### Task 4: Generate C2 Quintic Candidates and Enforce Immutable Safety Gates

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/trajectory_geometry.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/footprint_collision.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_quintic_trajectory.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_footprint_collision.py`

**Interfaces:**
- `QuinticOffset.from_boundary_conditions(...)` fixes position, first derivative, and second derivative at both ends.
- `sample_candidate(centerline, offset, ds_m) -> Trajectory`.
- `validate_trajectory(scan, trajectory, vehicle_limits) -> FeasibilityResult`.

- [ ] **Step 1: Write RED geometry and gate tests**

```python
import numpy as np

from vda_rhp_core.trajectory_geometry import QuinticOffset


def test_quintic_satisfies_terminal_c2_boundary_conditions():
    polynomial = QuinticOffset.from_boundary_conditions(
        length_m=5.0,
        start=(0.0, 0.0, 0.0),
        end=(0.4, 0.0, 0.0),
    )
    assert np.allclose(polynomial.value_derivatives(0.0), (0.0, 0.0, 0.0))
    assert np.allclose(polynomial.value_derivatives(5.0), (0.4, 0.0, 0.0))


def test_trajectory_below_minimum_clearance_is_rejected(open_scan, straight_trajectory):
    result = validate_trajectory(
        shift_scan_wall(open_scan, clearance_m=0.42),
        straight_trajectory,
        fixed_vehicle_limits(minimum_clearance_m=0.43),
    )
    assert not result.feasible
    assert result.reason == "FOOTPRINT_CLEARANCE"


def test_curvature_and_curvature_rate_are_hard_rejections(open_scan):
    result = validate_trajectory(open_scan, sharp_trajectory(), fixed_vehicle_limits())
    assert not result.feasible
    assert result.reason in ("CURVATURE_LIMIT", "CURVATURE_RATE_LIMIT")
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_quintic_trajectory.py \
  src/slash_navigation/vda_rhp_core/test/test_footprint_collision.py -q
```

Expected: FAIL because the trajectory modules do not exist.

- [ ] **Step 3: Implement geometry and independent scan collision checking**

Solve the six quintic coefficients once from the six boundary constraints. Sample candidates at `0.10 m`, compute yaw and curvature from first/second Cartesian derivatives, and compute curvature rate using centered finite differences over arc length.

Represent the vehicle footprint as a `0.50 m x 0.29 m` rectangle with the laser offset `0.12 m`. At every trajectory sample, transform scan endpoints into the candidate vehicle frame and reject if any endpoint lies within the footprint inflated by `0.43 m`; also validate the footprint against both corridor sides. Reject non-forward `s`, duplicate samples, non-finite fields, absolute curvature above the steering-derived maximum, or curvature-rate above the fixed vehicle limit.

- [ ] **Step 4: Run GREEN**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_quintic_trajectory.py \
  src/slash_navigation/vda_rhp_core/test/test_footprint_collision.py -q
```

Expected: all geometry and safety-gate tests pass.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add C2 trajectories and immutable safety gates"
```

### Task 5: Implement the Frozen 2025 Functional Planner

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/committed_trajectory.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/rhp_2025_baseline.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_committed_trajectory.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_rhp_2025_baseline.py`

**Interfaces:**
- `CommittedTrajectory.transform_and_revalidate(delta, corridor, scan, limits)`.
- `Rhp2025BaselineCore.plan(scan, odom_delta, state, now_s) -> PlannerResult`.
- Baseline candidate grid is fixed by configuration and not deadline-adaptive.

- [ ] **Step 1: Write RED planner behavior tests**

```python
def test_open_corridor_returns_feasible_committed_trajectory():
    planner = make_baseline_planner()
    result = planner.plan(open_scan(), zero_odom_delta(), vehicle_state(1.0), 1.0)
    assert result.mode == "BASELINE_NEW_COMMIT"
    assert result.candidate_total >= 15
    assert result.candidate_feasible > 0
    assert result.trajectory.minimum_clearance_m >= 0.43


def test_valid_transformed_commit_is_reused_without_switching():
    planner = make_baseline_planner()
    first = planner.plan(open_scan(), zero_odom_delta(), vehicle_state(1.0), 1.0)
    second = planner.plan(open_scan(), forward_delta(0.1), vehicle_state(1.0), 1.1)
    assert first.trajectory.samples != second.trajectory.samples
    assert second.mode == "BASELINE_COMMITTED_REUSE"


def test_current_scan_obstacle_invalidates_old_commit():
    planner = make_baseline_planner()
    planner.plan(open_scan(), zero_odom_delta(), vehicle_state(1.0), 1.0)
    result = planner.plan(blocked_scan(), forward_delta(0.1), vehicle_state(1.0), 1.1)
    assert result.mode != "BASELINE_COMMITTED_REUSE"
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_committed_trajectory.py \
  src/slash_navigation/vda_rhp_core/test/test_rhp_2025_baseline.py -q
```

Expected: FAIL because the baseline planner does not exist.

- [ ] **Step 3: Implement fixed-grid receding planning**

Use a fixed `3 x 5` seed grid: terminal heading offsets `[-0.12, 0.0, 0.12] rad` and terminal lateral fractions `[-0.50, -0.25, 0.0, 0.25, 0.50]` of currently available half-width. Refine the three best feasible seeds with bounded SLSQP over terminal offset, terminal heading, and one intermediate offset control, using `maxiter=10`, `ftol=1e-4`, and the same immutable feasibility gates after every accepted refinement. Score by integrated squared curvature, integrated squared curvature rate, length, progress, and switch distance. Reuse a transformed committed trajectory when it remains valid and has at least `1.5 m` remaining.

Record in the claim matrix that this is a piecewise-quintic, bounded numerical minimum-curvature functional approximation unless the acquired 2025 full text proves the same parameterization and solver. Do not call it the paper's exact optimizer.

Assign a baseline speed profile from lateral acceleration, remaining length, front TTC, steering rate, and hardware speed. Do not include trusted-confidence horizon or measured end-to-end delay in this baseline speed calculation.

- [ ] **Step 4: Run GREEN and all core tests**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
```

Expected: all core tests pass.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: implement frozen 2025 RHP functional baseline"
```

### Task 6: Add a Persistent Delay-Aware OSQP Tracker

**Files:**
- Create: `requirements/jetson-foxy.txt`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/delay_aware_tracker.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/linear_mpc_tracker.py`
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_delay_aware_tracker.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_linear_mpc_tracker.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/mpc_tracker.yaml`

**Interfaces:**
- `PlanarState(x_m, y_m, yaw_rad, speed_mps, steering_rad, yaw_rate_radps)` extends the core model set for tracking.
- `predict_state_to_actuation(state, delay_s, wheelbase_m) -> PlanarState`.
- `LinearMpcTracker.track(state, trajectory, expected_delay_s, now_s) -> TrackingResult`.
- `TrackingResult` always contains finite bounded command or explicit failure.

- [ ] **Step 1: Write RED prediction, constraint, and failure tests**

```python
def test_state_prediction_advances_by_measured_delay():
    predicted = predict_state_to_actuation(
        planar_state(x=0.0, y=0.0, yaw=0.0, speed=2.0, steering=0.0),
        delay_s=0.10,
        wheelbase_m=0.25,
    )
    assert predicted.x_m == pytest.approx(0.20, abs=1e-6)


def test_mpc_command_respects_steering_rate_and_acceleration_limits():
    tracker = make_tracker(max_steering_rate=1.4, max_acceleration=3.0)
    result = tracker.track(planar_state(speed=1.0), curved_reference(), 0.08, 1.0)
    assert result.success
    assert abs(result.steering_rate_radps) <= 1.4 + 1e-6
    assert result.acceleration_mps2 <= 3.0 + 1e-6


def test_solver_failure_returns_explicit_failure_not_nan(monkeypatch):
    tracker = make_tracker()
    monkeypatch.setattr(tracker, "_solve", lambda: "primal infeasible")
    result = tracker.track(planar_state(speed=1.0), straight_reference(), 0.08, 1.0)
    assert not result.success
    assert result.failure_reason == "MPC_INFEASIBLE"
    assert math.isfinite(result.speed_mps)
    assert math.isfinite(result.steering_rad)
```

- [ ] **Step 2: Run RED and dependency preflight**

```bash
cd /home/jetson/slash_ws
python3 -c 'import osqp; assert osqp.__version__ == "0.6.7.post3"'
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_delay_aware_tracker.py \
  src/slash_navigation/vda_rhp_core/test/test_linear_mpc_tracker.py -q
```

Expected: OSQP preflight passes; pytest fails because the tracker modules do not exist.

- [ ] **Step 3: Implement the tracker with a fixed sparse problem**

Pin `osqp==0.6.7.post3` in `requirements/jetson-foxy.txt`. Use the error state `[e_y, e_heading, speed, steering]`, control `[acceleration, steering_rate]`, `N=10`, and `dt=0.05 s`. Linearize the kinematic bicycle error model at each reference sample:

```text
e_y_dot       = v_ref * e_heading
e_heading_dot = v / wheelbase * tan(steering) - v_ref * curvature_ref
speed_dot     = acceleration
steering_dot  = steering_rate
```

Use `wheelbase=0.25 m`, stage `Q=diag(30,12,2,1)`, terminal `Qf=diag(60,24,4,2)`, input `R=diag(0.5,0.2)`, and input-difference `Rd=diag(0.1,0.4)`. Constrain speed to `[0, reference_speed_limit]`, acceleration to `[-5,3] m/s²`, steering to `[-0.42,0.42] rad`, and steering rate to `[-1.40,1.40] rad/s`. Put every value in `mpc_tracker.yaml` and test that it matches the immutable vehicle contract.

Create one OSQP workspace in the tracker constructor, update only numeric vectors/matrix values per cycle, and warm-start from the previous solution. Configure `eps_abs=1e-3`, `eps_rel=1e-3`, `max_iter=1000`, `polish=true`, and `time_limit=0.015 s`. Enforce the same bounds inside the QP and again on the returned first control.

Record solver status and elapsed monotonic time. Treat all statuses except `solved` and `solved inaccurate`, a missed tracker deadline, or a non-finite solution as explicit failure. Add straight-zero-error and constant-curvature steady-state tests; the latter must converge near `atan(wheelbase * curvature_ref)` without exceeding bounds.

- [ ] **Step 4: Run GREEN and repeated-solve stability test**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest \
  src/slash_navigation/vda_rhp_core/test/test_delay_aware_tracker.py \
  src/slash_navigation/vda_rhp_core/test/test_linear_mpc_tracker.py -q
```

Expected: all tracker tests pass, including 500 repeated solves without workspace reconstruction or non-finite output.

- [ ] **Step 5: Commit**

```bash
git add requirements/jetson-foxy.txt src/slash_navigation/vda_rhp_core
git commit -m "feat: add persistent OSQP trajectory tracker"
```

### Task 7: Add the Latest-Only Baseline ROS Adapter

**Files:**
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/message_conversions.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/latest_snapshot.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/odom_time_buffer.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/reactive_anytime_planner_node.py`
- Create: `src/slash_navigation/vda_rhp_planner/launch/vda_rhp_shadow.launch.py`
- Modify: `src/slash_navigation/vda_rhp_planner/config/vehicle.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/config/rhp_2025_baseline.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/README.md`
- Modify: `src/slash_navigation/vda_rhp_planner/setup.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_latest_snapshot.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_odom_time_buffer.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_shadow_launch_contract.py`

**Interfaces:**
- Inputs: `/scan` `LaserScan`, `/odom` `Odometry` with depth-one best-effort QoS.
- Outputs: the four approved evidence topics and `/drive_vda_shadow`.
- Planner worker consumes only the newest generation; tracker timer runs independently.
- Every scan uses odom interpolated at its acquisition stamp; every tracker tick transforms the `base_link@reference_stamp` trajectory into current predicted `base_link`.

- [ ] **Step 1: Write RED concurrency and launch-contract tests**

```python
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vda_rhp_core.odom_time_buffer import OdomTimeBuffer, StampedOdomState
from vda_rhp_planner.latest_snapshot import LatestSnapshot


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch/vda_rhp_shadow.launch.py"


def scan(sequence):
    return SimpleNamespace(sequence=sequence)


def odom_state(stamp_s, x, yaw):
    return StampedOdomState(stamp_s, x, 0.0, yaw, 1.0, 0.0, 0.0)


def test_snapshot_overwrites_busy_frame_and_counts_superseded_input():
    snapshot = LatestSnapshot()
    snapshot.replace_scan(scan(sequence=1))
    snapshot.mark_planning_started()
    snapshot.replace_scan(scan(sequence=2))
    snapshot.replace_scan(scan(sequence=3))
    assert snapshot.take_latest().sequence == 3
    assert snapshot.superseded_scan_count == 2


def test_launch_defaults_to_shadow_and_contains_no_global_inputs():
    text = LAUNCH_FILE.read_text(encoding="utf-8")
    assert 'default_value="/drive_vda_shadow"' in text
    assert 'default_value="false"' in text and "allow_production_drive" in text
    for forbidden in ("map_topic", "raceline", "centerline_csv", "global_frame"):
        assert forbidden not in text


def test_odom_buffer_interpolates_at_scan_stamp_and_handles_yaw_wrap():
    buffer = OdomTimeBuffer(max_history_s=1.0, max_bracket_gap_s=0.05)
    buffer.add(odom_state(1.00, x=0.0, yaw=3.13))
    buffer.add(odom_state(1.04, x=0.4, yaw=-3.13))
    state = buffer.interpolate(1.02)
    assert state.x_m == pytest.approx(0.2)
    assert abs(abs(state.yaw_rad) - math.pi) < 0.02


def test_scan_without_bracketing_odom_is_rejected_not_extrapolated_far():
    buffer = OdomTimeBuffer(max_history_s=1.0, max_extrapolation_s=0.02)
    buffer.add(odom_state(1.00, x=0.0, yaw=0.0))
    with pytest.raises(ValueError, match="bracketing odom"):
        buffer.interpolate(1.10)
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest \
  src/slash_navigation/vda_rhp_planner/test/test_latest_snapshot.py \
  src/slash_navigation/vda_rhp_planner/test/test_shadow_launch_contract.py \
  src/slash_navigation/vda_rhp_core/test/test_odom_time_buffer.py -q
```

Expected: FAIL because the adapter and launch file do not exist.

- [ ] **Step 3: Implement callback/worker separation and shadow lock**

The scan callback validates and replaces only the newest immutable scan. The odom callback appends finite stamped states to a bounded `1.0 s` `OdomTimeBuffer`. Before planning, interpolate odom at the scan acquisition stamp with maximum bracket gap `0.05 s` and maximum extrapolation `0.02 s`; reject the frame otherwise. Compute history/commit transform from the previous accepted scan stamp to the current scan stamp, never from unrelated latest odom.

A `Condition` wakes one planner worker; planning runs outside the lock. A mutually exclusive tracker callback group runs at `50 Hz`. On every tracker tick, transform the committed trajectory from its recorded `base_link@reference_stamp` using the odom buffer and then predict to actuation time. If this transform is unavailable or stale, route to controlled braking. Use `MultiThreadedExecutor(num_threads=3)`. Configure scan as `BEST_EFFORT`, `KEEP_LAST`, depth `1`; configure the odom subscription/buffer so all samples needed for interpolation are retained without running planning in the callback.

Reject node startup if the resolved command topic is `/drive` while `allow_production_drive` is false. Route every tracker result through a baseline safety gate: stale scan/odom, ROS clock rollback, worker exception, `MPC_INFEASIBLE`, solver timeout, non-finite result, or shutdown commands bounded controlled braking and then a finite zero-speed command. Never publish the finite non-zero diagnostic fallback carried by a failed `TrackingResult`. Publish `method_variant="rhp_2025_functional"` and `tracker_backend=TRACKER_OSQP_MPC` in every debug message.

Register `reactive_anytime_planner = vda_rhp_planner.reactive_anytime_planner_node:main` in `setup.py`, install `launch/vda_rhp_shadow.launch.py`, `vehicle.yaml`, `mpc_tracker.yaml`, and `rhp_2025_baseline.yaml` through `data_files`, and declare the OSQP preflight requirement in the package README without inventing a nonexistent rosdep key.

- [ ] **Step 4: Build, test, and inspect launch arguments**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_planner
source install/setup.bash
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest src/slash_navigation/vda_rhp_planner/test -q
ros2 launch vda_rhp_planner vda_rhp_shadow.launch.py --show-args
```

Expected: tests pass; launch args show `/scan`, `/odom`, `/drive_vda_shadow`, `rhp_2025_functional`, and `allow_production_drive:=false`.

- [ ] **Step 5: Commit**

```bash
git add src/slash_navigation/vda_rhp_planner
git commit -m "feat: add latest-only 2025 baseline ROS adapter"
```

### Task 8: Freeze the Functional Baseline with Shadow Evidence

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_shadow.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_30s.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_60s.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_120s.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_lap.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_disparity_lap.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_two_stage_lap.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/campaigns/rhp_2025_public_trends.yaml`
- Create: `results/vda_rhp/calibration/spielberg_sim_delay.yaml`
- Create: `docs/research/rhp_2025_functional_baseline_gate.md`

- [ ] **Step 1: Add a 30-second non-relayed case**

Set the manifest identity explicitly to `run_id: rhp_2025_gate`, `method: rhp_2025_functional`, `track: spielberg`, `seed: 25`, and `ros_domain_id: 141`. Replace the foundation controller ProcessSpec argv with:

```yaml
argv:
  - ros2
  - launch
  - vda_rhp_planner
  - vda_rhp_shadow.launch.py
  - method_variant:=rhp_2025_functional
  - params_file:=/home/jetson/slash_ws/install/vda_rhp_planner/share/vda_rhp_planner/config/rhp_2025_baseline.yaml
  - command_topic:=/drive_vda_shadow
  - allow_production_drive:=false
```

Leave `relay_enabled: false`. Record `/scan`, relative `/odom`, all VDA evidence topics, `/drive_vda_shadow`, evaluation ground truth, and `/f1tenth_gym/experiment_status`.

- [ ] **Step 2: Run the case in isolated domain 141**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
scripts/run_vda_rhp_benchmark.sh \
  --manifest src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_rhp_2025_shadow.yaml \
  --results-root results/vda_rhp
```

Expected: the bridge and planner run for 30 seconds; `/drive_sim` remains zero because no relay is enabled; the resolved manifest reports method `rhp_2025_functional`, seed `25`, and domain `141`.

- [ ] **Step 3: Inspect graph isolation and message identity**

In the case domain, capture:

```bash
ros2 node info /reactive_anytime_planner
ros2 topic info -v /drive_vda_shadow
ros2 topic info -v /drive_sim
ros2 topic echo /vda_rhp/planner_debug --once
```

Expected: the planner has no `/map`, racerline, centerline, or ground-truth subscription; debug identifies `rhp_2025_functional` and OSQP MPC; no planner publishes `/drive_sim`.

- [ ] **Step 4: Run closed-loop 30/60/120-second and complete-lap gates**

Create the four closed-loop manifests with the same method, track, seed, sensor contract, and safety gates. Set `relay_enabled: true`; use durations `30`, `60`, `120`, and `300 s` for the lap case, where the lap case stops after the first complete lap. The runner must connect `/drive_vda_shadow` only to `/drive_sim` after five ready samples and graph acceptance.

Run the four cases sequentially from fully stopped simulator states. Require collision/reset `0`, no NaN/Inf, minimum footprint clearance at least `0.43 m`, non-zero progress, committed trajectory coverage at least `95%`, and OSQP MPC identity on every executed command. The lap case must finish at least one complete lap.

- [ ] **Step 5: Match full-paper MCO/AUT comparison trends before adding C1/C2/C3**

Pre-register a reproduction campaign on the paper's MCO and AUT tracks for Disparity Extender, 2024 Two-Stage functional, and 2025 RHP functional, using six laps per method/track as described by the paper and identical sensor/safety contracts. Use map bases `/home/jetson/simple_f1tenth_drl/maps/mco` and `/home/jetson/simple_f1tenth_drl/maps/aut`, paired with `mco_centerline.csv` and `aut_centerline.csv` in the same directory; record all asset hashes. Run:

```bash
scripts/run_vda_rhp_benchmark.sh \
  --campaign src/slash_sim/vda_rhp_benchmark/config/campaigns/rhp_2025_public_trends.yaml \
  --results-root results/vda_rhp/rhp_2025_public_trends \
  --entrypoint vda_rhp_run_campaign
```

Compare completion, lap/progress, and safety ordering against every full-paper B25 trend row in `claim_source_matrix.csv`. Every primary trend must be `MATCH` with its source locator and tolerance declared before execution. `MISMATCH`, `NOT_COMPARABLE`, missing track assets, or missing source parameters blocks baseline freeze and Plan 03; it may not be waived by prose.

- [ ] **Step 6: Record the baseline gate**

Write commit, exact configurations, graph output, 30/60/120/lap metrics, candidate feasibility, committed coverage, safety-gate values, tracker solve rate, comparison trend table, and all remaining reproduction differences into `rhp_2025_functional_baseline_gate.md`. Derive command-transport P95 from bridge telemetry and actuator-response P95 from simulator input-to-odom response over at least 500 commands; save values, sample count, source bags, timestamps, and source hashes in `spielberg_sim_delay.yaml`. The document must use the phrase “functional reproduction”.

- [ ] **Step 7: Run regressions and commit**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon test --packages-select vda_rhp_msgs vda_rhp_core vda_rhp_planner
colcon test-result --verbose
git add \
  src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_*.yaml \
  results/vda_rhp/calibration/spielberg_sim_delay.yaml \
  docs/research/rhp_2025_functional_baseline_gate.md
git commit -m "docs: freeze 2025 RHP functional baseline"
```

Expected: zero failed tests and one committed baseline gate.

## Exit Criteria

- A current scan can produce a two-sided or explicitly inferred local corridor without global inputs.
- Short-term odom transforms only bounded recent history and clears it on invalid motion or clock rollback.
- The planner generates C2 quintic candidates, independently checks current-scan footprint clearance, and revalidates committed trajectories.
- The tracker uses persistent OSQP, compensates expected actuation delay, and returns explicit finite failure output.
- Debug evidence identifies `rhp_2025_functional` and OSQP MPC on every frame.
- The node uses latest-only snapshots and a separate planning worker, with no growing callback queue.
- The baseline passes shadow, 30-second, 60-second, 120-second, and complete-lap closed-loop gates.
- Comparison against DE and the 2024 functional baseline matches or explicitly resolves every full-paper trend before any C1, C2, or C3 implementation begins.
