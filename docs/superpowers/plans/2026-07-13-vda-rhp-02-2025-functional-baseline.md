# 2025 Mapless RHP Full-Text-Informed Functional Baseline Implementation Plan

> **Route update — 2026-07-17:** The user-selected, byte-frozen
> `/home/jetson/Downloads/battle_fast2_node.py` is now the authoritative
> performance baseline for the fastest Mapless RH thesis route. This document
> remains the reference for the paper-shaped functional reproduction, but new
> speed/safety optimization and A/B claims must compare against that frozen
> Battle baseline. See
> `docs/research/vda_rhp/2026-07-17-mapless-rh-battle-baseline-and-hybrid.md`
> for the exact SHA256, formal single-lap evidence, current hybrid architecture,
> claim boundary, and multi-seed route.

> **Execution priority update — 2026-07-15:** This document remains the full
> reference plan, but its task order is superseded by
> `2026-07-15-vda-rhp-fast-simulation-masters-route.md`. The active route now
> builds one moving vertical slice at a time and uses scan-consistency adaptive
> trajectory handoff as the sole initial master's contribution.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and freeze an independently implemented, full-text-informed functional reproduction of Kusuma & Kim (2025): current-scan local geometry, clean-room normal-offset minimum-curvature QP, forward/backward speed profiling, odometry-transformed committed reference, published regeneration thresholds, and paper-shaped constrained tracking.

**Architecture:** `vda_rhp_core` owns ROS-free scan geometry, reference optimization, committed-reference lifecycle, speed profiling, and a persistent OSQP LTV tracker. `vda_rhp_planner` owns only latest-input ROS adaptation, evidence publication, and fail-closed command gating. The baseline deliberately excludes every C1/C2/C3 mechanism so later comparisons are causal.

**Tech Stack:** ROS 2 Foxy, Python 3.8, NumPy 1.22, SciPy 1.10, `osqp==0.6.7.post3`, PyYAML, pytest, F1TENTH gym, SQLite3 benchmark evidence.

## Execution Status Snapshot — 2026-07-16

The complete moving vertical slice is implemented: current-scan corridor
extraction, clean-room minimum-curvature QP, forward/backward speed profiling,
odometry-frame committed references, the paper-shaped `N=5`, `T=0.125 s`
tracker, and fail-closed benchmark evaluation. Because CasADi/IPOPT was not
available, tracking uses a persistent OSQP LTV approximation; this remains a
declared reason that the result is a functional reproduction rather than an
exact reproduction. The detailed task checkboxes below are retained as the
original implementation procedure, not as the current completion ledger.

The fixed baseline and proposed adaptive mode now each have a terminal MCO
`60 s` PASS and a terminal complete-lap PASS under the same vehicle, speed,
safety, track, and seed settings. All four records have zero collisions and
zero resets.

| Metric | Fixed `60 s` | Fixed complete-lap | Adaptive `60 s` | Adaptive complete-lap | Declared gate |
| --- | ---: | ---: | ---: | ---: | ---: |
| terminal verdict | PASS | PASS | PASS | PASS | all gates PASS |
| progress delta | `46.120 m` | `194.398 m` | `46.092 m` | `205.184 m` | reported |
| lap count | `0` | `1` | `0` | `1` | complete-lap cases require at least one |
| collision / reset count | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0` | zero |
| minimum clearance | `0.6132 m` | `0.4962 m` | `0.5881 m` | `0.5022 m` | at least `0.43 m` |
| candidate feasible rate | `99.55%` | `96.24%` | `97.96%` | `96.08%` | at least `90%` |
| committed coverage | `100.00%` | `99.79%` | `100.00%` | `99.58%` | at least `95%` |
| handoff discontinuity P95 | `0.0491 m` | `0.0718 m` | `0.0401 m` | `0.0639 m` | at most `0.10 m` |
| deadline-miss rate | `0.455%` | `0.970%` | `0.454%` | `0.338%` | below `1%` |
| emergency-brake / fallback rate | `0.455% / 0.455%` | `1.561% / 1.561%` | `0.680% / 0.680%` | `0.886% / 0.886%` | at most `2% / 5%` |
| lateral-error RMS | `0.0138 m` | `0.0232 m` | `0.0148 m` | `0.0194 m` | at most `0.08 m` |
| heading-error RMS | `0.0210 rad` | `0.0702 rad` | `0.0234 rad` | `0.0529 rad` | reported |
| MPC success rate | `100.00%` | `99.96%` | `100.00%` | `100.00%` | at least `95%` |
| MPC solve-time P95 | `3.235 ms` | `3.214 ms` | `3.272 ms` | `3.134 ms` | below `125 ms` |
| planner latency P95 | `97.250 ms` | `97.526 ms` | `93.419 ms` | `91.520 ms` | below `125 ms` via deadline gate |
| adaptive evaluation rate | unavailable | unavailable | `90.70%` | `89.58%` | at least `80%` when enabled |
| adaptive consistency-valid rate | unavailable | unavailable | `97.00%` | `87.14%` | at least `80%` when enabled |
| adaptive trigger / switch rate | unavailable | unavailable | `1.000% / 0.907%` | `0.801% / 0.717%` | each at least `0.1%` when enabled |
| trigger-to-switch success | unavailable | unavailable | `100.00%` | `100.00%` | `100%` when enabled |

The first fixed lap crossed at simulation time `311.020 s`; the first adaptive
lap crossed at `297.720 s`. The adaptive time is `4.28%` lower in this single
seed pair. Its handoff-discontinuity P95 is `18.3%` lower in the `60 s` pair
and `10.9%` lower in the complete-lap pair. These are engineering observations
only, not statistical or thesis conclusions.

Formal evidence directories, each containing immutable bag bindings,
`metrics.json`, and terminal `verdict.md`, are:

- fixed `60 s`: `results/vda_rhp_mco_fixed_60s_v48_hybrid_wall_certificate/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/`;
- fixed lap: `results/vda_rhp_mco_fixed_lap_v46_terminal_sliver_recovery/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/`;
- adaptive `60 s`: `results/vda_rhp_mco_adaptive_60s_v53_fast_finite_validation/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/`;
- adaptive lap: `results/vda_rhp_mco_adaptive_lap_v50_fast_finite_validation/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/`.

The adaptive complete-lap bag contains 17 audited early triggers. Their exact
pre-switch committed progress lies in `[0.300551, 0.323966]`, inside the frozen
`[0.30, 0.325)` authorization window. Maximum discontinuity among adaptive
triggers is `0.0663 m`, and the minimum fresh current-scan clearance at a
trigger is `0.5329 m`, above the stricter `0.53 m` early-switch reserve.

The final source state passed `1,432` tests (`519` core, `86` planner, `820`
benchmark, `7` message-contract) and a five-package `colcon` build. This closes
the first paper-shaped MCO simulation milestone. It does not establish exact
paper reproduction, multi-seed statistical benefit, AUT generalization, or
real-vehicle validity; those remain the next thesis-evaluation stage.

## Global Constraints

- Require `docs/research/vda_rhp/plan02_preflight.yaml` with `plan02_preflight_verdict: PASS`, exact protected-source hashes, matching vehicle surfaces, `NOVELTY_GATE: OPEN`, and `FULL_TEXT_REVIEW: COMPLETE` before the first implementation task.
- Use this exact label in baseline evidence: “Full-text-informed functional reproduction of Kusuma & Kim (2025), independently implemented; original source code and complete parameterization were unavailable. Not an exact reproduction.”
- Treat `docs/research/vda_rhp/claim_source_matrix.csv`, `upstream_sources.yaml`, and `THIRD_PARTY_NOTICES.md` as immutable source/reuse boundaries.
- Extract local centerline and widths from the current scan only. The baseline contains no odometry-transformed boundary history, historical-boundary confidence, confidence decay, or trusted-horizon fusion.
- Transform only the committed reference trajectory with odometry. Regenerate when normalized progress reaches `0.325` or displacement from the stored pose reaches `2.5 m`.
- Implement a clean-room cubic-spline normal-offset open-track minimum-curvature QP and forward/backward speed profile. Solve with installed `osqp==0.6.7.post3`; never import or vendor `quadprog`, `trajectory_planning_helpers`, CasADi, CVXPY, HPIPM, or upstream LGPL code.
- Shape the tracker as the paper specifies: state `(x, y, psi)`, control `(v, delta)`, `N=5`, `T=0.125 s`, section-dependent diagonal Q/R, finite state/control bounds, and first-control publication.
- Use a persistent OSQP LTV approximation because CasADi/IPOPT is unavailable. State this substitution prominently in code docs, configuration, debug evidence, and the baseline gate; it prevents exact reproduction.
- Do not add delay-state prediction, measured-delay compensation, visibility-delay speed coupling, dynamic deadline allocation, quintic trajectory sampling, nonlinear refinement, or alternative horizon/rate settings to this baseline.
- Keep `PaperLtvTracker.track(state, reference, now_s)` and the baseline adapter byte-for-byte independent of `actuation_state_prediction.py`; only Plan 03's full-method adapter may invoke that C2 primitive.
- Publish adapter-owned evidence only through the canonical ROS-free `PlannerEvidenceFrame`; baseline control never consumes its observed age/delay fields, and its propagated remaining delay is always zero.
- Import the one canonical `VehicleContract` from `src/slash_navigation/vda_rhp_core/vda_rhp_core/vehicle_contract.py`: length `0.50 m`, width `0.29 m`, `lf=lr=0.125 m`, wheelbase `0.25 m`, and laser offset/lidar distance `0.12 m`, with all unchanged F110 dynamics and immutable safety gates. Planner, bridge, and benchmark must use that exact type and define no local copy.
- Default command output remains `/drive_vda_shadow`. The baseline evidence profile publishes exactly `/vda_rhp/planner_debug`, `/vda_rhp/planner_profiling`, and `/vda_rhp/committed_trajectory`; it does not publish `/vda_rhp/temporal_corridor`. These three topics are evidence outputs only and are never privileged controller inputs. No baseline node subscribes to map, global TF, ground truth, centerline, racerline, simulator status, or its own evidence outputs.
- Apply TDD to every task: write a focused failing test, observe the expected RED cause, implement the smallest complete behavior, observe GREEN including frozen earlier tests, then commit.

---

### Task 1: Gate the Baseline and Define Current-Scan Local Geometry

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/scan_geometry.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_scan_geometry.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_plan02_preflight.py`
- Modify: `src/slash_navigation/vda_rhp_core/vda_rhp_core/__init__.py`

**Interfaces:**
- `LaserScanFrame(ranges, angle_min_rad, angle_increment_rad, range_min_m, range_max_m, stamp_s, frame_id)` is immutable and finite.
- `extract_current_scan_local_map(scan, config) -> CurrentScanLocalMap` returns paired current-frame segments `(x, y, left_width, right_width)` and direct-observation flags.
- No Task-1 type stores an odometry delta, history age, historical source, or confidence decay state.

- [ ] **Step 1: Write RED preflight and current-scan tests**

```python
def test_plan02_requires_machine_readable_pass_preflight(tmp_path):
    preflight = tmp_path / "plan02_preflight.yaml"
    preflight.write_text("schema_version: 1\nplan02_preflight_verdict: FAIL\n")
    with pytest.raises(ValueError, match="Plan 02 preflight"):
        validate_plan02_preflight(preflight)


@pytest.mark.parametrize("beam_count", [37, 181, 1080])
def test_current_scan_local_map_supports_variable_beam_counts(beam_count):
    local_map = extract_current_scan_local_map(two_wall_scan(beam_count), config())
    assert len(local_map.segments) >= 5
    assert all(segment.x_m >= 0.0 for segment in local_map.segments)


def test_local_map_has_no_odom_transformed_boundary_state():
    local_map = extract_current_scan_local_map(two_wall_scan(181), config())
    assert not hasattr(local_map, "history")
    assert not hasattr(local_map, "odom_delta")


@pytest.mark.parametrize("scan", [all_nan_scan(), all_inf_scan(), empty_scan()])
def test_invalid_scan_fails_closed(scan):
    with pytest.raises(ValueError, match="scan"):
        extract_current_scan_local_map(scan, config())
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_plan02_preflight.py \
  src/slash_navigation/vda_rhp_core/test/test_scan_geometry.py -q
```

Expected: preflight fixture fails closed as asserted; scan tests fail with `ModuleNotFoundError` for `vda_rhp_core.scan_geometry`.

- [ ] **Step 3: Implement preflight validation and clean-room scan geometry**

Validate the real preflight schema, evidence markers, exact OSQP version, all 13 protected file hashes, `vehicle_contract.json` hash, five matched runtime surfaces, zero failed foundation tests, and both PASS verdicts. Reject a stale foundation commit, malformed hash, missing key, duplicate protected path, or current protected-file mismatch.

Sanitize only finite ranges inside the declared sensor interval. Convert beams using their actual angle metadata and the `0.12 m` laser-to-base transform. Cluster contiguous Cartesian points with bounded Euclidean/heading jumps, classify left/right by signed base-frame lateral coordinate, order each boundary forward, associate stations monotonically, and compute center/width pairs. When one side is absent, infer it from the frozen nominal width and the observed boundary normal, marking that side inferred. Return explicit failure for no usable forward geometry, non-monotone stations, impossible width, or fewer than five paired segments.

This is an independently written scan-geometry subset guided only by the pinned `LocalMapGenerator.py` behavior oracle. It must not import benchmark baseline code or any forbidden runtime module.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_plan02_preflight.py \
  src/slash_navigation/vda_rhp_core/test/test_scan_geometry.py \
  src/slash_navigation/vda_rhp_core/test/test_upstream_sources.py -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add current-scan RHP local geometry"
```

### Task 2: Implement Paper-Shaped Reference Preprocessing and Clean-Room QP

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/reference_optimizer.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/speed_profile.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_reference_optimizer.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_speed_profile.py`

**Interfaces:**
- `prepare_reference_problem(local_map, config) -> ReferenceProblem` inserts the origin, removes negative-x segments, and applies the paper's point-count/outer-boundary schedule.
- `MinimumCurvatureOptimizer.solve(problem) -> OptimizedReference` reuses one OSQP workspace for a fixed sparsity pattern.
- `forward_backward_speed_profile(reference, initial_speed_mps, limits) -> ReferenceTrajectory` applies curvature/lateral and longitudinal acceleration limits.

- [ ] **Step 1: Write RED preprocessing, QP, and speed tests**

```python
def test_preprocessing_inserts_origin_and_removes_negative_x():
    problem = prepare_reference_problem(local_map_with_x((-1.0, 0.5, 1.0)), config())
    assert problem.segments[0].center == Point2D(0.0, 0.0)
    assert all(segment.center.x >= 0.0 for segment in problem.segments)


@pytest.mark.parametrize("count,section", [(9, "turning"), (10, "near_turn"),
                                             (11, "near_turn"),
                                             (30, "long_straight")])
def test_point_count_selects_documented_width_schedule(count, section):
    problem = prepare_reference_problem(curved_local_map(count), config())
    assert problem.section == section


def test_right_turn_near_section_zeros_inner_width_over_20_to_60_percent():
    problem = prepare_reference_problem(right_turn_local_map(20), config())
    modified = problem.segments[4:12]
    assert modified
    assert all(segment.right_width_m == 0.0 for segment in modified)


def test_qp_solution_respects_vehicle_width_and_reduces_curvature_cost():
    problem = prepare_reference_problem(s_curve_local_map(25), config())
    result = MinimumCurvatureOptimizer(config()).solve(problem)
    assert result.status in {"solved", "solved inaccurate"}
    assert result.curvature_cost <= problem.centerline_curvature_cost
    assert all(low <= alpha <= high for alpha, low, high in result.offset_bounds)


def test_forward_backward_profile_respects_every_acceleration_gate():
    trajectory = forward_backward_speed_profile(curved_reference(), 0.5, limits())
    assert all(sample.speed_mps <= curvature_limit(sample.curvature_inv_m)
               for sample in trajectory.samples)
    assert longitudinal_accelerations(trajectory) <= limits().maximum_acceleration_mps2
    assert longitudinal_decelerations(trajectory) <= limits().brake_deceleration_mps2
```

- [ ] **Step 2: Run RED and lock the solver version**

```bash
cd /home/jetson/slash_ws
python3 -c 'import osqp; assert osqp.__version__ == "0.6.7.post3"'
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_reference_optimizer.py \
  src/slash_navigation/vda_rhp_core/test/test_speed_profile.py -q
```

Expected: OSQP version assertion passes; pytest fails because the reference optimizer and speed-profile modules do not exist.

- [ ] **Step 3: Implement Algorithm-1 behavior without copying its solver stack**

Parameterize the cubic-spline centerline as `r_i = p_i + alpha_i n_i`. Bound each `alpha_i` by `[-left_width_i + vehicle_width/2, right_width_i - vehicle_width/2]`. Assemble the open-track curvature surrogate into symmetric `P`, linear `q`, and bound matrix `A`; symmetrize `P`, add only the documented numerical diagonal regularizer, reject a non-positive-semidefinite or non-finite problem, and solve directly with OSQP. Keep the first point fixed at the vehicle origin and constrain initial heading alignment. Never close the last segment to the first.

Use one engineering point-count policy for both width scheduling and tracker Q/R selection: `N < 10` is turning/no adjustment, `10 <= N < 30` is near-turn with ready/pre-turn/turn portions `0.2/0.4/0.4` and outer-boundary forcing over the 20%-to-60% interval, and `N >= 30` is long-straight, keeping the first 20% unchanged and applying centered-lane widths to the remaining 80%. Algorithm 1 and Algorithm 2 on pp. 3306-3308 use strict `<10` and `10<N<30` pseudocode and therefore leave equality ties under-specified; this shared engineering policy resolves them rather than claiming a source-exact value. Test `N=10` through both preprocessing and Q/R selection and disclose both equality ties in sensitivity evidence. Infer turn direction from signed centerline curvature and zero the inner-side feasible width only in the scheduled outer-boundary interval.

Generate speed first from the lateral-acceleration/curvature limit and hardware maximum, then run a forward pass using maximum longitudinal acceleration and a backward pass using conservative braking deceleration. Reject non-increasing arc length, non-finite curvature, negative speed, or an infeasible width. Record QP status, iterations, objective, regularizer, schedule branch, and every configured but not source-exact value.

- [ ] **Step 4: Run GREEN, forbidden-runtime scan, and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_scan_geometry.py \
  src/slash_navigation/vda_rhp_core/test/test_reference_optimizer.py \
  src/slash_navigation/vda_rhp_core/test/test_speed_profile.py \
  src/slash_navigation/vda_rhp_core/test/test_upstream_sources.py -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add clean-room RHP reference optimizer"
```

### Task 3: Implement the Published Committed-Reference Lifecycle

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/se2.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/committed_reference.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_committed_reference.py`

**Interfaces:**
- `relative_pose_transform(stored_pose, current_pose) -> SE2Transform` returns the transform from the stored vehicle frame into the current vehicle frame.
- `CommittedReference.transformed(current_pose) -> ReferenceTrajectory` transforms only reference samples.
- `CommittedReference.should_regenerate(current_pose) -> RegenerationDecision` reports progress, displacement, and the exact trigger.

- [ ] **Step 1: Write RED transform and threshold tests**

```python
def test_reference_is_inverse_ego_transformed_into_current_vehicle_frame():
    committed = commit(straight_reference(), pose(0.0, 0.0, 0.0))
    moved = committed.transformed(pose(1.0, 0.0, 0.0))
    assert moved.samples[0].x_m == pytest.approx(-1.0)


@pytest.mark.parametrize("progress,displacement,reason", [
    (0.3249, 2.499, "none"),
    (0.3250, 0.0, "progress"),
    (0.0, 2.500, "displacement"),
])
def test_regeneration_uses_published_or_thresholds(progress, displacement, reason):
    decision = committed_at(progress, displacement).should_regenerate(current_pose())
    assert decision.reason == reason


def test_odom_discontinuity_invalidates_commit_instead_of_transforming_boundaries():
    committed = commit(straight_reference(), pose(0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="odometry discontinuity"):
        committed.transformed(pose(float("nan"), 0.0, 0.0))
    assert "boundary" not in committed.__dict__
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_committed_reference.py -q
```

Expected: FAIL because `se2` and `committed_reference` do not exist.

- [ ] **Step 3: Implement Algorithm-2 reference ownership**

Store the pose, reference stamp, immutable trajectory, cumulative reference arc length, and last regeneration pose together. Transform every reference point through the stored-pose -> odom -> current-pose inverse SE(2) chain; rotate yaw and preserve speed. Compute normalized progress by monotone projection of the vehicle origin onto the transformed reference, never allowing progress to decrease inside a commit. Compute displacement as Euclidean translation from the regeneration pose. Trigger on `progress >= 0.325 or displacement >= 2.5`.

Reject non-finite/stale/discontinuous odometry, frame mismatch, an empty reference, backward projection jumps, or insufficient remaining samples. A rejected transform invalidates the committed reference and requests controlled braking; it never reconstructs or retains historical boundary points.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_committed_reference.py \
  src/slash_navigation/vda_rhp_core/test/test_no_ros_imports.py -q
git add src/slash_navigation/vda_rhp_core
git commit -m "feat: add published RHP reference lifecycle"
```

### Task 4: Implement the Paper-Shaped Persistent OSQP LTV Tracker

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/paper_ltv_tracker.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_paper_ltv_tracker.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/rhp_2025_tracker.yaml`

**Interfaces:**
- `select_section_weights(reference_point_count) -> TrackerWeights` returns the paper's diagonal Q/R and the shared engineering section label.
- `PaperLtvTracker.track(state, reference, now_s) -> TrackingResult` accepts current state directly and returns the first bounded `(speed_mps, steering_rad)` control.
- One tracker instance owns one persistent OSQP workspace and updates numeric values without reconstructing the solver each tick.

- [ ] **Step 1: Write RED paper-parameter and constraint tests**

```python
@pytest.mark.parametrize("count,q,r", [
    (9, (2.75, 2.75, 0.5), (2.0, 1.5)),
    (10, (1.0, 1.0, 0.5), (2.0, 3.5)),
    (29, (1.0, 1.0, 0.5), (2.0, 3.5)),
    (30, (1.0, 1.0, 0.5), (3.0, 4.5)),
])
def test_point_count_selects_paper_qr(count, q, r):
    weights = select_section_weights(count)
    assert weights.q_diagonal == q
    assert weights.r_diagonal == r


def test_n10_width_schedule_and_qr_share_near_turn_tie():
    problem = prepare_reference_problem(curved_local_map(10), reference_config())
    weights = select_section_weights(10)
    assert problem.section == "near_turn"
    assert weights.section == problem.section
    assert weights.q_diagonal == (1.0, 1.0, 0.5)
    assert weights.r_diagonal == (2.0, 3.5)


def test_tracker_freezes_paper_horizon_and_sample_time():
    tracker = PaperLtvTracker(vehicle_contract(), tracker_config())
    assert tracker.horizon_steps == 5
    assert tracker.sample_time_s == pytest.approx(0.125)


def test_first_control_respects_finite_speed_and_steering_bounds():
    result = PaperLtvTracker(vehicle_contract(), tracker_config()).track(
        vehicle_state(), curved_reference(), now_s=1.0)
    assert result.success
    assert vehicle_contract().v_min <= result.speed_mps <= vehicle_contract().v_max
    assert vehicle_contract().s_min <= result.steering_rad <= vehicle_contract().s_max


def test_tracker_has_no_delay_prediction_input():
    assert list(inspect.signature(PaperLtvTracker.track).parameters) == [
        "self", "state", "reference", "now_s"
    ]
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
python3 -c 'import osqp; assert osqp.__version__ == "0.6.7.post3"'
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_paper_ltv_tracker.py -q
```

Expected: OSQP is available; pytest fails because `paper_ltv_tracker` does not exist.

- [ ] **Step 3: Implement the documented solver substitution**

Use state `(x, y, psi)`, control `(v, delta)`, Euler discretization of `x_dot=v*cos(psi)`, `y_dot=v*sin(psi)`, and `psi_dot=v*tan(delta)/wheelbase`, horizon `N=5`, and sample time `0.125 s`. Linearize about five linearly interpolated reference samples and construct one sparse LTV QP with finite state bounds derived from the resolved local reference/corridor and finite control bounds from `VehicleContract`. Apply Q/R by reference point count: turning Q `(2.75,2.75,0.5)`, R `(2.0,1.5)`; near-turn Q `(1.0,1.0,0.5)`, R `(2.0,3.5)`; long-straight Q `(1.0,1.0,0.5)`, R `(3.0,4.5)`.

Reuse the exact Task-2 engineering ties: `count < 10` turning, `10 <= count < 30` near-turn, and `count >= 30` long-straight. The `N=10` preprocessing and Q/R tests must both select `near_turn`; a cross-component test fails if their classifications diverge. Configure OSQP with finite tolerances, iteration/time limits below `0.125 s`, warm start, and status acceptance restricted to `solved` or `solved inaccurate`. Recheck the returned first control against finite state/control and immutable safety bounds.

The module docstring, YAML metadata, and debug `tracker_backend_identity` field must state `TRACKER_OSQP_LTV_SUBSTITUTION_FOR_PAPER_CASADI_IPOPT_NMPC`. It is a functional, paper-shaped approximation, not solver-equivalent NMPC. Do not predict state to actuation time or consume measured/predicted delay.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_paper_ltv_tracker.py \
  src/slash_navigation/vda_rhp_core/test/test_upstream_sources.py -q
git add src/slash_navigation/vda_rhp_core \
  src/slash_navigation/vda_rhp_planner/config/rhp_2025_tracker.yaml
git commit -m "feat: add paper-shaped OSQP LTV tracker"
```

### Task 5: Integrate the Frozen Functional Baseline Core

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/rhp_2025_baseline.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_rhp_2025_baseline.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/rhp_2025_baseline.yaml`

**Interfaces:**
- `Rhp2025BaselineCore.plan(scan, current_pose, vehicle_state, now_s) -> PlannerResult` owns current-scan reference generation and committed-reference selection.
- The returned `PlannerResult` identifies `method_variant="rhp_2025_functional"` and the OSQP substitution backend on every success and failure.

- [ ] **Step 1: Write RED lifecycle and exclusion tests**

```python
def test_first_frame_builds_current_scan_reference_and_commits_it():
    result = make_baseline().plan(open_scan(), pose0(), vehicle_state(), 1.0)
    assert result.success
    assert result.regeneration_reason == "initial"
    assert result.method_variant == "rhp_2025_functional"
    assert result.tracker_backend == \
        "TRACKER_OSQP_LTV_SUBSTITUTION_FOR_PAPER_CASADI_IPOPT_NMPC"
    assert not result.predicted_e2e_delay_consumed
    assert result.profiling.reference_qp_status in {"solved", "solved inaccurate"}
    assert result.profiling.allocated_qp_polish_iterations == 0
    assert result.profiling.qp_polish_iterations_completed == 0
    assert result.profiling.allocated_speed_profile_passes == 1
    assert result.profiling.speed_profile_passes_completed == 1
    assert result.profiling.allocated_corridor_history_ms == 0.0


def test_safe_commit_is_reused_below_both_regeneration_thresholds():
    planner = make_baseline()
    first = planner.plan(open_scan(), pose0(), vehicle_state(), 1.0)
    second = planner.plan(open_scan(), pose_at(0.5), vehicle_state(), 1.1)
    assert second.commit_id == first.commit_id
    assert second.regeneration_reason == "none"


def test_progress_or_displacement_replaces_commit_with_current_scan_reference():
    planner = make_baseline()
    first = planner.plan(open_scan(), pose0(), vehicle_state(), 1.0)
    advance_progress(planner, 0.325)
    second = planner.plan(new_curve_scan(), pose_at(0.6), vehicle_state(), 1.2)
    assert second.commit_id != first.commit_id
    assert second.regeneration_reason == "progress"


def test_raw_current_scan_collision_invalidates_transformed_commit():
    planner = initialized_baseline()
    result = planner.plan(blocked_scan(), pose_at(0.1), vehicle_state(), 1.1)
    assert not result.success
    assert result.failure_reason == "CURRENT_SCAN_COLLISION"
    assert result.method_variant == "rhp_2025_functional"
    assert result.tracker_backend == \
        "TRACKER_OSQP_LTV_SUBSTITUTION_FOR_PAPER_CASADI_IPOPT_NMPC"


def test_baseline_config_excludes_all_proposed_method_features():
    text = baseline_config_path().read_text()
    for forbidden in ("confidence_decay", "trusted_horizon", "e2e_delay",
                      "deadline_allocator", "delay_prediction",
                      "actuation_state_prediction"):
        assert forbidden not in text
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_rhp_2025_baseline.py -q
```

Expected: FAIL because `rhp_2025_baseline` does not exist.

- [ ] **Step 3: Implement the strict baseline data flow**

For every accepted scan, build a fresh current-scan local map, apply origin/negative-x/width-schedule preprocessing, solve the clean-room QP, and generate its forward/backward speed profile as the fresh `VtR`. On initialization or either published threshold, atomically replace the stored pose/reference. Otherwise transform and revalidate the existing committed reference; do not fuse the fresh reference's boundaries or points into it.

Always recheck current raw-scan footprint collision, corridor containment, non-forward samples, finite curvature, finite speed, steering bounds, and remaining-reference sufficiency before handing a reference to the tracker. A failed fresh reference does not replace a still-safe commit; a current-scan conflict always invalidates the commit. There is one bounded normal-offset QP result per frame followed by the forward/backward speed-profile passes; there is no discrete lateral/heading sampling or nonlinear refinement loop.

Every return constructs the canonical Plan-01 `PlannerResult` with both exhaustive `PlannerDebugEvidence` and `PlannerProfiling` embedded in the core. Record every Debug payload field at its owning decision, including trusted-horizon/commit validity, TTC and every named speed gate, selected command, history/switch/violation counts, and the reference source: `BASELINE_CURRENT_SCAN_QP` for a newly committed fresh scan-QP reference, `BASELINE_COMMITTED_REUSE` for a revalidated stored reference, and `NONE` when neither reference is valid. Record the QP status, current-scan corridor time, QP solve time, speed-profile time, planning/total time, and the corresponding fixed stage timings. Because the frozen baseline performs no optional polish, corridor-history allocation, or dynamic allocation, set allocated/completed polish iterations and `allocated_corridor_history_ms` to `0`; set allocated speed-profile passes to `1` and completed passes to `1` only after the whole forward/backward pass commits. Initialize typed tracker-owned debug values and tracking time to safe zero/false values; Task 6 may only create the documented immutable result replacement after measuring the unchanged tracker and supervisor calls. Failure returns retain the attempted status/timing and completed count actually reached rather than synthesizing successful evidence.

Store every numerical value with `source_locator` and `evidence_status`. Values not completely specified by the paper must be marked `FUNCTIONAL_REPRODUCTION_SENSITIVITY_PARAMETER`, bounded by the shared vehicle/safety contract, and included in Task 7 sensitivity runs.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test/test_scan_geometry.py \
  src/slash_navigation/vda_rhp_core/test/test_reference_optimizer.py \
  src/slash_navigation/vda_rhp_core/test/test_committed_reference.py \
  src/slash_navigation/vda_rhp_core/test/test_paper_ltv_tracker.py \
  src/slash_navigation/vda_rhp_core/test/test_rhp_2025_baseline.py -q
git add src/slash_navigation/vda_rhp_core \
  src/slash_navigation/vda_rhp_planner/config/rhp_2025_baseline.yaml
git commit -m "feat: implement full-text-informed 2025 RHP core"
```

### Task 6: Add the Latest-Only Baseline ROS Adapter

**Files:**
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/rhp_2025_baseline_node.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/message_conversions.py`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/odom_time_buffer.py`
- Create: `src/slash_navigation/vda_rhp_planner/launch/rhp_2025_shadow.launch.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_rhp_2025_baseline_node.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_odom_time_buffer.py`
- Modify: `src/slash_navigation/vda_rhp_planner/setup.py`
- Modify: `src/slash_navigation/vda_rhp_planner/package.xml`

**Interfaces:**
- Inputs are `/scan` and relative `/odom`; output is `/drive_vda_shadow` unless explicitly remapped after gates.
- The planner worker calls `Rhp2025BaselineCore.plan`; the `0.125 s` tracker timer calls `PaperLtvTracker.track` with the current state and transformed committed reference.
- ROS callbacks do not expose boundary-history or delay-compensation inputs to the core.
- The adapter creates one canonical `PlannerEvidenceFrame` after immutably finalizing `PlannerResult`; `message_conversions.convert_evidence(frame)` accepts only that typed envelope and owns the shared baseline/full ROS mapping boundary.

- [ ] **Step 1: Write RED adapter, graph, and safety tests**

```python
def test_node_defaults_to_shadow_and_paper_identity():
    params = load_launch_defaults()
    assert params["output_topic"] == "/drive_vda_shadow"
    assert params["method_variant"] == "rhp_2025_functional"
    assert params["tracker_period_s"] == pytest.approx(0.125)
    assert params["evidence_topics"] == [
        "/vda_rhp/planner_debug",
        "/vda_rhp/planner_profiling",
        "/vda_rhp/committed_trajectory",
    ]


def test_node_rejects_production_drive_without_explicit_gate():
    with pytest.raises(ValueError, match="production drive"):
        validate_output_topic("/drive", allow_production_drive=False)


def test_odom_buffer_interpolates_reference_transform_at_scan_stamp():
    buffer = OdomTimeBuffer(max_history_s=1.0, max_bracket_gap_s=0.05)
    buffer.add(odom_state(1.00, 0.0, 0.0))
    buffer.add(odom_state(1.04, 0.4, 0.1))
    state = buffer.at(1.02)
    assert state.x_m == pytest.approx(0.2)


def test_any_failure_publishes_bounded_braking_then_finite_zero():
    commands = exercise_failure_path("OSQP_TIMEOUT")
    assert commands[-1].drive.speed == 0.0
    assert all(command_is_finite_and_bounded(command) for command in commands)


def test_baseline_adapter_maps_only_typed_evidence_envelope():
    result = baseline_result_with_profile(reference_qp_status="solved",
        qp_solve_ms=3.3, allocated_speed_profile_passes=1,
        speed_profile_passes_completed=1, allocated_corridor_history_ms=0.0)
    frame = baseline_evidence_after_tracking(
        result, measured_tracking_ms=15.3, measured_total_ms=19.1,
        scan_age_ms=12.5, dropped_scan_count=2)
    debug, profiling = convert_evidence(frame)
    assert isinstance(frame, PlannerEvidenceFrame)
    assert frame.final_result.profiling.tracking_ms == pytest.approx(15.3)
    assert not frame.final_result.predicted_e2e_delay_consumed
    assert frame.propagated_remaining_delay_ms == 0.0
    assert frame.final_result.debug.selected_reference_source == \
        "BASELINE_CURRENT_SCAN_QP"
    assert tuple(PLANNER_DEBUG_PAYLOAD_FIELDS) == tuple(
        field.name for field in fields(PlannerDebugEvidence))
    for name in PLANNER_DEBUG_PAYLOAD_FIELDS:
        assert getattr(debug, name) == getattr(frame.final_result.debug, name)
    for name in PLANNER_PROFILING_RESULT_FIELDS:
        assert getattr(profiling, name) == \
            getattr(frame.final_result.profiling, name)
    for name in PLANNER_PROFILING_FRAME_FIELDS:
        assert getattr(profiling, name) == getattr(frame, name)
    assert profiling.highest_completed_tier == \
        frame.final_result.highest_completed_tier
    assert profiling.scan_stamp == seconds_to_ros_time(frame.scan_stamp_s)
    assert profiling.odom_stamp == seconds_to_ros_time(frame.odom_stamp_s)
    with pytest.raises(TypeError):
        convert_evidence(frame.final_result)


def test_baseline_reference_source_distinguishes_new_reuse_and_failure():
    assert plan_fresh_open_scan().debug.selected_reference_source == \
        "BASELINE_CURRENT_SCAN_QP"
    assert plan_with_revalidated_commit().debug.selected_reference_source == \
        "BASELINE_COMMITTED_REUSE"
    assert plan_without_valid_reference().debug.selected_reference_source == "NONE"
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_planner/test/test_odom_time_buffer.py \
  src/slash_navigation/vda_rhp_planner/test/test_rhp_2025_baseline_node.py -q
```

Expected: FAIL because the adapter and odometry buffer do not exist.

- [ ] **Step 3: Implement latest-only scheduling and fail-closed publication**

Use best-effort depth-one scan input and a bounded odometry buffer large enough for interpolation. The scan callback validates and replaces only the newest immutable scan; the odometry callback appends finite stamped relative states. A condition wakes one planner worker outside callback locks. At each scan, interpolate pose at acquisition time and pass scan/current pose/current state to the baseline core. The tracker runs every `0.125 s` and transforms the committed reference to the current relative pose before calling the unchanged `PaperLtvTracker.track(state, reference, now_s)` with current state; it never imports the Plan-03 predictor or extrapolates state by measured delay.

Reject missing brackets, ROS-clock rollback, stale scan/odom, odom discontinuity, worker exception, invalid reference, QP/MPC failure, solver timeout, and non-finite output. Route failure through bounded controlled braking and then finite zero. Measure tracking/supervision and create the one allowed immutable replacement of `PlannerResult`, replacing only its embedded typed debug/profile values with the observed tracker command/errors/final mode and measured tracking/final total time. Then construct the canonical `PlannerEvidenceFrame` with the final result and every adapter-owned stamp, age, observed (not consumed) delay/calibration component, deadline, dropped/invalid-input count, and queue field; set `propagated_remaining_delay_ms=0.0`.

In `message_conversions.py`, define these exhaustive mapping tuples and use them for both variants:

```python
PLANNER_DEBUG_PAYLOAD_FIELDS = tuple(
    field.name for field in fields(PlannerDebugEvidence))

PLANNER_PROFILING_RESULT_FIELDS = (
    "corridor_ms", "qp_solve_ms", "qp_polish_ms", "speed_profile_ms",
    "tier0_ms", "tier1_ms", "tier2_ms", "tier3_ms", "tier4_ms",
    "planning_ms", "tracking_ms", "total_ms",
    "allocated_qp_polish_iterations", "qp_polish_iterations_completed",
    "allocated_speed_profile_passes", "speed_profile_passes_completed",
    "allocated_corridor_history_ms",
)

PLANNER_PROFILING_FRAME_FIELDS = (
    "frame_sequence", "scan_age_ms", "odom_age_ms",
    "predicted_e2e_delay_ms", "e2e_delay_ms", "acquisition_to_state_ms",
    "propagated_remaining_delay_ms", "sensor_pipeline_ms",
    "perception_breakdown_valid", "ground_segmentation_ms",
    "pointcloud_to_scan_ms", "ros_transport_ms", "command_transport_ms",
    "actuator_response_ms", "deadline_ms", "deadline_missed",
    "dropped_scan_count", "dropped_odom_count", "invalid_scan_count",
    "invalid_odom_count", "planner_queue_depth", "utility_per_compute_ms",
    "age_pressure", "delay_pressure", "braking_pressure",
)


def convert_evidence(frame: PlannerEvidenceFrame):
    if not isinstance(frame, PlannerEvidenceFrame):
        raise TypeError("convert_evidence requires PlannerEvidenceFrame")
    debug = PlannerDebug()
    for name in PLANNER_DEBUG_PAYLOAD_FIELDS:
        setattr(debug, name, getattr(frame.final_result.debug, name))
    profiling = PlannerProfilingMsg()
    for name in PLANNER_PROFILING_RESULT_FIELDS:
        setattr(profiling, name, getattr(frame.final_result.profiling, name))
    for name in PLANNER_PROFILING_FRAME_FIELDS:
        setattr(profiling, name, getattr(frame, name))
    profiling.highest_completed_tier = frame.final_result.highest_completed_tier
    profiling.scan_stamp = seconds_to_ros_time(frame.scan_stamp_s)
    profiling.odom_stamp = seconds_to_ros_time(frame.odom_stamp_s)
    return debug, profiling
```

The converter accepts exactly one typed input and direct-copies every non-header `PlannerDebug` field, every core-owned profiling field, and every adapter-owned profiling field; only the documented seconds-to-ROS-time representation conversion is allowed. It never infers a gate, command, validity flag, count, mode, or status. Tests compare the complete dataclass field set to `PLANNER_DEBUG_PAYLOAD_FIELDS` and assert equality field by field, so adding a message/model field without mapping it fails. A bare result, mutable metrics dictionary, callback accumulator, or other side channel is forbidden. Publish `method_variant=rhp_2025_functional`, enum `tracker_backend=TRACKER_OSQP_MPC`, string `tracker_backend_identity=TRACKER_OSQP_LTV_SUBSTITUTION_FOR_PAPER_CASADI_IPOPT_NMPC`, and the full typed payload every frame. Reference progress/displacement, schedule branch, Q/R branch, solver status, and functional-reproduction labels remain in the frozen research artifact/configuration unless added as typed message fields in a later schema revision; they may not bypass this conversion boundary. The evidence instrumentation does not instantiate a delay estimator, alter current-state tracking, or feed any measured delay into baseline control.

Register `rhp_2025_baseline = vda_rhp_planner.rhp_2025_baseline_node:main`; install launch and all three YAML contracts. Freeze the three-topic baseline evidence profile exactly as declared above, publish each as output-only evidence, and reject any configuration that adds temporal-corridor publication or subscribes the controller to an evidence topic. Declare no forbidden solver package and no benchmark-package dependency.

- [ ] **Step 4: Run GREEN, build, and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test \
  src/slash_navigation/vda_rhp_planner/test -q
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select vda_rhp_core vda_rhp_msgs vda_rhp_planner
git add src/slash_navigation/vda_rhp_planner
git commit -m "feat: add latest-only 2025 RHP adapter"
```

### Task 7: Freeze Engineering Baseline Evidence and Sensitivity

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/rhp_2025_shadow.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_rhp_2025_manifest.py`
- Create: `docs/research/rhp_2025_functional_baseline_gate.md`
- Create: `docs/research/vda_rhp/rhp_2025_sensitivity.yaml`
- Create: `results/vda_rhp/calibration/spielberg_sim_delay.yaml`

**Interfaces:**
- Benchmark method ID is `rhp_2025_functional`; relay remains disabled during this gate.
- `rhp_2025_sensitivity.yaml` distinguishes paper-confirmed values, deterministic ambiguity ties, vehicle-contract limits, and incomplete-parameter sensitivity ranges.
- MCO/AUT comparisons are direction/trend evidence when exact assets exist; unavailable exact assets or parameters limit fidelity but do not erase a passing engineering baseline.

- [ ] **Step 1: Write RED manifest and evidence-contract tests**

```python
def test_baseline_manifest_is_shadowed_and_localization_free():
    manifest = CaseManifest.load(rhp_manifest_path())
    assert manifest.method == "rhp_2025_functional"
    assert not manifest.relay_enabled
    assert manifest.planner_drive_topic == "/drive_vda_shadow"
    assert not ({"/map", "/tf", "/tf_static"} & set(manifest.controller_topics))
    assert manifest.required_evidence_topics == (
        "/vda_rhp/planner_debug",
        "/vda_rhp/planner_profiling",
        "/vda_rhp/committed_trajectory",
    )


def test_sensitivity_ledger_covers_every_non_source_exact_parameter():
    ledger = yaml.safe_load(sensitivity_path().read_text())
    configured = functional_reproduction_sensitivity_parameters()
    assert set(ledger["parameters"]) == configured
    assert all(record["low"] < record["nominal"] < record["high"]
               for record in ledger["parameters"].values())


def test_gate_forbids_exact_reproduction_claim():
    text = baseline_gate_path().read_text()
    assert "Not an exact reproduction." in text
    assert "OSQP LTV substitution" in text
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest -p no:cacheprovider \
  src/slash_sim/vda_rhp_benchmark/test/test_rhp_2025_manifest.py \
  src/slash_navigation/vda_rhp_core/test/test_upstream_sources.py -q
```

Expected: FAIL because the manifest, sensitivity ledger, and gate do not exist.

- [ ] **Step 3: Run shadow, short closed-loop, and sensitivity cases**

Run graph-only shadow first, then stopped-state 30 s, 60 s, 120 s, and complete-lap cases with `auto_reset_on_collision=false`. Require zero collision/reset, finite bounded commands, the resolved `VehicleContract`, current-scan-only local geometry, reference regeneration evidence at the published thresholds, the documented tracker identity, valid typed `CaseEvidence`, and no forbidden controller graph edge.

For every non-source-exact optimization, speed-profile, interpolation, tie-boundary, and finite state-bound parameter, run the declared low/nominal/high values one at a time while holding vehicle/safety gates constant. Report completion, collision, progress, lap time where available, curvature/speed trends, QP/tracker success, regeneration count, and compute P50/P95/P99. Sensitivity that changes a qualitative conclusion must be called out; it cannot be hidden by selecting the favorable value.

If exact MCO/AUT assets are registered with hashes, run six deterministic laps per method and compare direction/trend against Table 1 and Figs. 5-6. Expected paper trends are proposed RHP slightly faster than two-stage, both smoother/faster through corners than Disparity Extender, with the published MCO/AUT lap-time ordering. Missing exact MCO/AUT assets, vehicle parameters, noise models, or original code must be recorded as `NOT_COMPARABLE_EXACTLY`; this forbids exactness but does not automatically block the separately passing engineering baseline on registered assets.

Derive command-transport and actuator-response P95 only from at least 500 observed samples and store source bag hashes/count/timestamps in `spielberg_sim_delay.yaml`. Plan 02 records this calibration but does not consume it; delay compensation begins only in proposed-method C2.

- [ ] **Step 4: Write the gate, run full GREEN, and commit**

Record exact commits, hashes, configurations, graph, bag evidence, vehicle contract, reference lifecycle counts, solver identities, safety metrics, timing, all sensitivity results, available MCO/AUT trends, unavailable exactness inputs, and reproduction differences in `rhp_2025_functional_baseline_gate.md`. The gate passes engineering work only when local unit/build/shadow/closed-loop/sensitivity hard gates pass. It must never say exact reproduction.

```bash
cd /home/jetson/slash_ws
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/vda_rhp_core/test \
  src/slash_navigation/vda_rhp_planner/test \
  src/slash_sim/vda_rhp_benchmark/test -q
git diff --check
git add src/slash_sim/vda_rhp_benchmark/config/cases/rhp_2025_shadow.yaml \
  src/slash_sim/vda_rhp_benchmark/test/test_rhp_2025_manifest.py \
  docs/research/rhp_2025_functional_baseline_gate.md \
  docs/research/vda_rhp/rhp_2025_sensitivity.yaml \
  results/vda_rhp/calibration/spielberg_sim_delay.yaml
git commit -m "docs: freeze full-text-informed 2025 RHP baseline"
```

## Exit Criteria

- The machine-readable Plan-02 preflight passes and all protected Battle/global-mincurv hashes still match.
- The baseline local map is current-scan only; source and tests contain no historical-boundary fusion or confidence decay.
- The clean-room open-track normal-offset QP uses `osqp==0.6.7.post3`, preserves vehicle-width bounds, and passes forward/backward speed-profile tests without forbidden runtime imports.
- Origin insertion, negative-x removal, point-count/outer-boundary scheduling, and equality-tie sensitivity are explicit and tested.
- Only the committed reference is SE(2)-transformed; regeneration occurs at progress `0.325` or displacement `2.5 m`.
- The tracker uses state `(x,y,psi)`, control `(v,delta)`, `N=5`, `T=0.125 s`, the paper's three Q/R pairs, finite constraints, and the prominent OSQP-for-CasADi/IPOPT substitution label.
- No delay prediction/compensation, visibility-delay speed cap, confidence decay, dynamic deadline allocation, quintic trajectory sampling, or nonlinear refinement appears in the baseline.
- Graph, raw-scan safety, immutable vehicle geometry, typed evidence, solver failure, watchdog, collision, and zero-command gates fail closed.
- MCO/AUT direction/trend checks run when exact hashed assets are available; missing assets/parameters remain disclosed fidelity limits rather than an invented equivalence claim.
- Sensitivity evidence covers every non-source-exact value and the final document uses the exact full-text-informed functional-reproduction label.
