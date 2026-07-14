# VDA-RHP Evaluation and Deployment Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Evaluate the frozen VDA-RHP method against required baselines and ablations under identical sensing and safety gates, then progress through isolated Jetson, shadow, raised-wheel, and real-track evidence gates without allowing evaluation localization into control.

**Architecture:** `vda_rhp_benchmark` owns baseline adapters, track/method manifests, fault injection, bag analysis, bootstrap aggregation, and verdict generation. Every mapless controller receives the same `/scan` and relative `/odom`; simulator truth is namespaced under `/vda_benchmark/ground_truth` and consumed only by the benchmark monitor. A relay connects shadow commands to private `/drive_sim` only after readiness, graph, and safety checks. Hardware launch remains shadow-only unless an operator explicitly unlocks production output.

**Tech Stack:** ROS 2 Foxy, F1TENTH gym, rosbag2, NumPy, SciPy, pytest, OSQP, Docker, `stress-ng`, Jetson Orin/NX-class target, MID360/VESC stack for gated hardware stages.

## Global Constraints

- Complete Plans 01–03 and freeze `vehicle.yaml`, baseline configs, and `vda_rhp_full.yaml` before evaluation.
- Use one common LaserScan contract for all mapless methods: topic `/scan`, identical stamp/frame, FOV, beam count, range limits, rate, dropout, and noise.
- Give every mapless method the same relative `/odom`; never expose map pose, simulator truth, centerline, racerline, `/map`, or global TF to its process.
- Use ground truth only in the benchmark monitor for lap/progress/tracking evaluation.
- Keep collision reset disabled. A collision, reset, or operator intervention invalidates the trial.
- Preserve the same physical footprint and immutable safety gates for every method. If a legacy method cannot accept a gate internally, enforce it in the common final supervisor and report that fact.
- Global minimum-curvature with perfect localization is an upper bound, not a mapless baseline.
- Store raw bags outside Git; commit resolved manifests, parameters, graph evidence, metrics, verdicts, and aggregate tables.
- Do not start VESC or MID360 during simulation/HIL tasks. Do not publish `/drive` during shadow tasks.
- A human safety operator, physical e-stop, clear raised-wheel setup, and explicit production unlock are mandatory for any VESC actuation.

---

### Task 1: Freeze Common Baseline Integration

**Files:**
- Modify: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baseline_node.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/common_safety_wrapper.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/legacy_method_adapter.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/config/baseline_params.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_baseline_integration.py`

**Interfaces:**
- The Phase-1 FTG, DE, and 2024 adapters plus Battle/R2-Gap-Lite use one common sensor and final safety wrapper.
- Every wrapper publishes a private shadow topic and an immutable method ID.

- [ ] **Step 1: Write RED integration tests**

```python
@pytest.mark.parametrize("method_id", [
    "follow_the_gap_2012",
    "disparity_extender",
    "battle_r2_gap_lite",
    "two_stage_local_map_2024_functional",
])
def test_every_baseline_uses_identical_sensor_and_safety_contract(method_id):
    method = load_method(method_id)
    assert method.scan_topic == "/scan"
    assert method.odom_topic == "/odom"
    assert method.minimum_clearance_m == 0.43
    assert method.vehicle_length_m == 0.50
    assert method.vehicle_width_m == 0.29


def test_common_wrapper_rejects_nonfinite_or_overlimit_command():
    wrapper = CommonSafetyWrapper(frozen_vehicle_limits())
    decision = wrapper.apply(command(speed_mps=float("nan"), steering_rad=1.0))
    assert decision.speed_mps == 0.0
    assert abs(decision.steering_rad) <= frozen_vehicle_limits().max_steering_rad


def test_common_wrapper_enforces_scan_clearance_ttc_rate_and_watchdog():
    wrapper = CommonSafetyWrapper(frozen_vehicle_limits(), command_timeout_s=0.20)
    blocked = wrapper.apply(command(2.0, 0.2), blocked_scan(clearance_m=0.42),
                            previous_command=command(1.0, 0.0), dt_s=0.10)
    assert blocked.speed_mps == 0.0
    assert abs(blocked.steering_rad) <= 0.14
    assert wrapper.command_at(now_s=1.21, last_command_stamp_s=1.0).speed_mps == 0.0


def test_legacy_adapters_use_private_commands_and_truthful_identity():
    battle = legacy_adapter("battle_r2_gap_lite")
    upper = legacy_adapter("global_mincurv_perfect_localization")
    assert battle.output_topic == "/baseline/battle/drive_shadow"
    assert battle.mapless
    assert upper.output_topic == "/upper_bound/mincurv/drive_shadow"
    assert not upper.mapless
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_baseline_integration.py -q
```

Expected: FAIL because the common safety wrapper and frozen integration manifest do not exist.

- [ ] **Step 3: Implement the common wrapper and freeze identities**

Load the same physical footprint, raw-scan `0.43 m` clearance, TTC, steering angle/rate, acceleration/deceleration, hardware speed, command watchdog, and finite-command checks for every baseline. Preserve each algorithm's steering decision, but make the common wrapper the final command boundary. Freeze source-backed and tuned parameters in `baseline_params.yaml`, with immutable IDs `follow_the_gap_2012`, `disparity_extender`, `battle_r2_gap_lite`, and `two_stage_local_map_2024_functional`.

Implement explicit legacy adapters: Battle/R2-Gap-Lite consumes common `/scan` and relative `/odom`, remaps its command to `/baseline/battle/drive_shadow`, and passes through the common wrapper/relay; global mincurv is checked out in a read-only worktree at `a66fdff926b57f9031a84459cec6f0fbd84ff69f`, publishes `/upper_bound/mincurv/drive_shadow`, and is marked `mapless=false`, so global subscriptions are allowed only for that upper-bound process. Verify exact commit, clean worktree, launch arguments, remaps, and debug method identity before each run.

- [ ] **Step 4: Run GREEN and build**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test -q
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_benchmark
```

Expected: all baseline tests and benchmark tests pass.

- [ ] **Step 5: Commit**

```bash
git add src/slash_sim/vda_rhp_benchmark
git commit -m "test: freeze common baseline integration"
```

### Task 2: Freeze Track, Sensor, Method, and Safety Manifests

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/config/tracks.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/sensor_contract.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/methods.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/evaluation_gates.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/parameter_freeze.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/asset_registry.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_registry_contract.py`

**Interfaces:**
- Development-only track: `spielberg`.
- Final evaluation-only track IDs: `gbr`, `esp`, `silverstone`; MCO/AUT are reserved for the 2025 baseline reproduction and do not count as unseen VDA-RHP evaluation tracks.
- Mapless methods: FTG, DE, Battle/R2-Gap-Lite, 2024 functional, 2025 functional, VDA-RHP.
- Upper bound: global minimum-curvature at external reference `win0711@a66fdff926b57f9031a84459cec6f0fbd84ff69f`.

- [ ] **Step 1: Write the RED registry test**

```python
def test_registry_has_three_tracks_six_mapless_methods_and_one_upper_bound():
    registry = load_registry(CONFIG_ROOT)
    assert registry.development_tracks == {"spielberg"}
    assert registry.evaluation_tracks == {"gbr", "esp", "silverstone"}
    assert len(registry.mapless_methods) == 6
    assert registry.upper_bounds == ["global_mincurv_perfect_localization"]
    assert all(method.scan_topic == "/scan" for method in registry.mapless_methods.values())
    assert all(method.odom_topic == "/odom" for method in registry.mapless_methods.values())


def test_asset_registry_rejects_missing_or_unhashed_track_files(tmp_path):
    with pytest.raises(ValueError, match="asset"):
        register_track("silverstone", tmp_path / "missing_map", tmp_path / "missing_line.csv")
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test/test_registry_contract.py -q
```

Expected: FAIL because registry files do not exist.

- [ ] **Step 3: Register exact external assets and hashes**

Use these verified host paths:

```text
/home/jetson/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map
/home/jetson/simple_f1tenth_drl/maps/gbr
/home/jetson/simple_f1tenth_drl/maps/esp
/home/jetson/f1tenth_new/f1tenth_ws/src/particle_filter/particle_filter/maps/Silverstone_map
```

Use the paired centerlines `/home/jetson/SpaceRacing_win0711_hw/generated/spielberg/Spielberg_reftrack.csv`, `/home/jetson/simple_f1tenth_drl/maps/gbr_centerline.csv`, `/home/jetson/simple_f1tenth_drl/maps/esp_centerline.csv`, and `/home/jetson/Raceline-Optimization/inputs/tracks/Silverstone_map.csv`. The registry command must separately register MCO/AUT as `BASELINE_REPRODUCTION_ONLY`, locate each map YAML/image and centerline, compute SHA256 for every file, record the owning repository commit, and fail if a path is absent. Do not silently fall back to another track.

Freeze `/scan` FOV, beam count, range limits, rate, noise, and dropout settings in `sensor_contract.yaml`. Freeze the `0.50 x 0.29 m` footprint, `0.12 m` laser offset, `0.43 m` minimum clearance, and all steering/dynamics gates in `evaluation_gates.yaml`.

Before any VDA-RHP run on `gbr`, `esp`, or `silverstone`, write hashes of `vda_rhp_full.yaml`, vehicle/MPC/delay configs, code commit, and allowed evaluation scripts to `parameter_freeze.yaml`. Mark these tracks `EVALUATION_ONLY`; the runner must reject an evaluation-track case when the workspace/config hash differs from the freeze. Generate start poses deterministically from seed by selecting a centerline arc fraction in `[0.05,0.95]`, applying at most `0.10 m` lateral and `0.05 rad` heading perturbation, and rejecting collision/overlap. Save all 30 poses before the first run; no replacement or manual change is allowed.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test/test_registry_contract.py -q
git add src/slash_sim/vda_rhp_benchmark/config \
  src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/asset_registry.py \
  src/slash_sim/vda_rhp_benchmark/test/test_registry_contract.py
git commit -m "test: freeze VDA-RHP evaluation contracts"
```

### Task 3: Implement Fault Injection and Required Ablations

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/input_fault_injector.py`
- Create: `src/slash_sim/vda_rhp_benchmark/config/ablations.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/stress_scenarios.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_fault_injector.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_ablation_contract.py`

**Interfaces:**
- Raw simulator topics `/scan_raw`, `/odom_raw`; injected common topics `/scan`, `/odom`.
- Deterministic seeded dropout, delay, noise, odom bias, and CPU-load scenarios.
- Eight method variants: seven required removals plus full VDA-RHP.

- [ ] **Step 1: Write RED deterministic-injection tests**

```python
def test_same_seed_produces_same_drop_and_delay_sequence():
    first = FaultSchedule(seed=7, drop_probability=0.2, delay_ms=(0, 50)).sample(100)
    second = FaultSchedule(seed=7, drop_probability=0.2, delay_ms=(0, 50)).sample(100)
    assert first == second


def test_fault_injector_preserves_original_source_stamp():
    output = inject_scan(scan(stamp_s=3.0), release_time_s=3.08)
    assert stamp_seconds(output.header.stamp) == pytest.approx(3.0)


def test_ablation_registry_contains_exact_required_variants():
    assert set(load_ablations()) == {
        "no_history", "history_no_confidence_decay", "fixed_horizon",
        "no_e2e_delay", "fixed_compute", "no_latency_compensation",
        "no_committed_reuse", "vda_rhp_full",
    }
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_fault_injector.py \
  src/slash_sim/vda_rhp_benchmark/test/test_ablation_contract.py -q
```

Expected: FAIL because fault and ablation modules do not exist.

- [ ] **Step 3: Implement reproducible faults without timestamp laundering**

For fault cases, set bridge `scan_topic:=/scan_raw` and `odom_topic:=/odom_raw`; the injector is the only publisher of common `/scan` and `/odom`. Graph validation must reject a controller subscription to either raw topic and reject any simulator publisher directly on the common topics.

Use a seeded NumPy generator to precompute an immutable, timestamp-indexed fault schedule file before the first method runs. Every method on a track/seed/scenario consumes the identical file. Queue delayed messages by release monotonic time but retain their original ROS source stamp so transport age remains observable. Record scheduled injections, deliberate fault drops, and planner-side superseded frames as three separate counters; planner load must not change the injected pattern. Configure scan rates `5 Hz`, `10 Hz`, and the measured hardware-native rate; CPU loads `0%`, `50%`, and `85%`; scan dropout `0%`, `5%`, and `15%`; added delay `0`, `50`, and `100 ms`; and bounded odom yaw/translation bias.

Each ablation may disable only its named contribution. Load the same `vehicle.yaml` and safety gates for all variants. Assert configuration hashes match outside the named allowlist.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test -q
git add src/slash_sim/vda_rhp_benchmark
git commit -m "feat: add VDA-RHP faults and ablations"
```

### Task 4: Implement Aggregate Statistics and Bootstrap Decisions

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/aggregate.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/bootstrap.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_aggregate.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_bootstrap.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/setup.py`

**Interfaces:**
- `aggregate_trials(case_metrics, minimum_tracks=3, minimum_trials=30)` refuses incomplete campaigns.
- `paired_bootstrap_improvement(baseline, proposed, metric_name, higher_is_better, seed=20260713, resamples=10000)` returns a directionally normalized mean and 95% interval.

- [ ] **Step 1: Write RED sample-size and confidence tests**

```python
def test_aggregate_rejects_fewer_than_30_trials_or_three_tracks():
    with pytest.raises(ValueError, match="30 trials"):
        aggregate_trials(make_cases(tracks=["gbr", "esp"], count=29))


def test_bootstrap_detects_paired_ten_percent_lap_time_improvement():
    baseline = np.array([10.0, 11.0, 9.0] * 10)
    proposed = baseline * 0.90
    result = paired_bootstrap_improvement(
        baseline, proposed, metric_name="lap_time_s", higher_is_better=False,
        seed=20260713, resamples=10000,
    )
    assert result.mean_fraction >= 0.05
    assert result.ci95_low > 0.0
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_aggregate.py \
  src/slash_sim/vda_rhp_benchmark/test/test_bootstrap.py -q
```

Expected: FAIL because aggregate modules do not exist.

- [ ] **Step 3: Implement paired, seeded aggregation**

Pair method results by pre-registered track and seed. Pre-register fixed-duration progress rate as the primary endpoint with `higher_is_better=true`; every trial receives a value, and collision/start failure/DNF retains achieved progress over full scheduled duration rather than being removed. Treat lap time as a secondary endpoint over completed cases and always report its reduced sample size. Report per-track and overall completion, collision/reset, speed P50/P90/P99, clearance, maximum absolute curvature and curvature rate, lateral/heading RMS, reference-QP attempt rate, reference-QP feasible rate among attempted QPs, valid-reference coverage, committed coverage, fallback/emergency rates, and planner P50/P95/P99. Use 10,000 seeded paired bootstrap resamples. Require VDA-RHP primary mean progress improvement versus the 2025 functional baseline to be at least `5%` with the 95% interval excluding zero; do not switch to lap time after seeing results.

Register `vda_rhp_aggregate = vda_rhp_benchmark.aggregate:main` in `setup.py`.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test -q
git add src/slash_sim/vda_rhp_benchmark
git commit -m "feat: add paired VDA-RHP campaign statistics"
```

### Task 5: Automate Staged Closed-Loop Simulation Gates

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/staged_gate.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_staged_gate.py`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/vda_rhp_closed_loop.yaml`
- Modify: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/manifest.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/case_runner.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/setup.py`

**Interfaces:**
- Stages: shadow readiness, 30 seconds, 60 seconds, 120 seconds, complete lap.
- Relay is `/drive_vda_shadow -> /drive_sim`, never `/drive`.
- `StageSpec(name, duration_s, relay_enabled, stop_after_laps, gates)` is part of the validated manifest schema.

- [ ] **Step 1: Write RED state-machine tests**

```python
def test_relay_requires_five_ready_samples_and_graph_pass():
    gate = StagedGate()
    for _ in range(4):
        gate.observe(ready=True, graph_pass=True, collision=False)
    assert not gate.relay_allowed
    gate.observe(ready=True, graph_pass=True, collision=False)
    assert gate.relay_allowed


def test_collision_stops_relay_and_fails_current_stage_immediately():
    gate = ready_gate()
    gate.observe(ready=True, graph_pass=True, collision=True)
    assert not gate.relay_allowed
    assert gate.verdict == "FAIL_COLLISION"
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test/test_staged_gate.py -q
```

Expected: FAIL because `StagedGate` does not exist.

- [ ] **Step 3: Implement stage promotion and rollback**

Extend the manifest parser with explicit stages `shadow_ready`, `closed_loop_30s`, `closed_loop_60s`, `closed_loop_120s`, and `complete_lap`. Register `vda_rhp_run_staged_case = vda_rhp_benchmark.staged_gate:main`; it delegates each stage process lifecycle to `CaseRunner` and writes artifacts under `{case_root}/stages/{stage_name}/`.

Start bridge with zero private command, then controller, recorder/monitor, readiness sampling, graph guard, and relay. Readiness means five consecutive debug frames with correct `method_variant`, expected tracker backend, finite command, `reference_qp_feasible=true`, `reference_valid=true`, `committed_valid=true`, `fallback=false`, and no emergency state. Promote only when the previous stage passes every hard gate. On failure, stop the owned process groups, retain evidence, and do not run longer stages. Require at least one complete lap; extend only the lap stage up to `300 s`.

- [ ] **Step 4: Run a clean Spielberg sequence**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
scripts/run_vda_rhp_benchmark.sh \
  --manifest src/slash_sim/vda_rhp_benchmark/config/cases/vda_rhp_closed_loop.yaml \
  --results-root results/vda_rhp \
  --entrypoint vda_rhp_run_staged_case
```

Expected: each stage produces a separate resolved manifest, finalized bag, graph, metrics, and verdict. Any failed stage prevents later stages.

- [ ] **Step 5: Commit automation, not generated raw bags**

```bash
git add src/slash_sim/vda_rhp_benchmark results/vda_rhp
git commit -m "test: add staged VDA-RHP closed-loop gates"
```

### Task 6: Run the Multi-Track Baseline and Ablation Campaign

**Files:**
- Modify: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/campaign_runner.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/test/test_campaign_runner.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/setup.py`
- Modify: `scripts/run_vda_rhp_benchmark.sh`
- Create: `src/slash_sim/vda_rhp_benchmark/config/campaigns/main_30_trials.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/campaigns/ablations_30_trials.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/campaigns/stress_matrix.yaml`
- Create: `results/vda_rhp/main_campaign/aggregate_metrics.csv`
- Create: `results/vda_rhp/main_campaign/bootstrap.json`
- Create: `results/vda_rhp/main_campaign/verdict.md`

- [ ] **Step 1: Freeze the paired trial matrix**

Use seeds `101..110` on each of the evaluation-only tracks `gbr`, `esp`, and `silverstone` for every mapless method and ablation. Register exactly 30 trials per method before execution; collision, reset, launch failure, timeout, and DNF remain failed rows in this fixed denominator and may not be replaced. Completion `>=95%` therefore requires at least `29/30`. Use identical start poses and injected sensor schedule for a given track/seed pair. Spielberg is development-only and MCO/AUT are baseline-reproduction-only; none count toward the primary result.

Add `test_campaign_runner.py` proving the runner rejects duplicate/replacement trials, config/hash drift, fewer or more than 30 primary rows, and any attempt to remove a failed row. Register `vda_rhp_run_campaign = vda_rhp_benchmark.campaign_runner:main`.

- [ ] **Step 2: Verify the upper-bound worktree and run all six mapless methods**

Verify the existing upper-bound worktree:

```bash
test "$(git -C /home/jetson/SpaceRacing_win0711_hw rev-parse HEAD)" = \
  "a66fdff926b57f9031a84459cec6f0fbd84ff69f"
test -z "$(git -C /home/jetson/SpaceRacing_win0711_hw status --short)"
```

If either check fails, create a new detached clean worktree from the repository that owns `/home/jetson/SpaceRacing_win0711_hw`; never reset or clean the existing worktree. Run FTG, DE, Battle/R2-Gap-Lite, 2024 functional, 2025 functional, and VDA-RHP with:

```bash
scripts/run_vda_rhp_benchmark.sh \
  --campaign src/slash_sim/vda_rhp_benchmark/config/campaigns/main_30_trials.yaml \
  --results-root results/vda_rhp/main_campaign \
  --entrypoint vda_rhp_run_campaign
```

Run the global mincurv upper bound through its explicit private-output adapter and label every row `mapless=false`; it does not enter the primary VDA-versus-2025 hypothesis test.

Hard reject any accepted VDA-RHP trial with collision/reset, clearance below `0.43 m`, NaN/Inf, command above any selected visibility/curvature/remaining/TTC/steering-rate/hardware speed gate, steering/curvature/rate violation, fallback above `5%`, emergency braking above `2%`, reference-QP feasible rate among attempted QPs below `80%`, valid-reference coverage below `95%`, committed coverage below `95%`, tracking RMS above `0.08 m`, planner P99 at or above the frame deadline, deadline miss at or above `1%`, sustained queue depth above one, or age-slope magnitude at or above `0.01 s/s`.

- [ ] **Step 3: Run the pre-registered stress matrix**

Run VDA-RHP and the 2025 functional baseline on each evaluation track with seeds `201..205` for these one-factor-at-a-time scenarios: nominal; scan `5 Hz`; scan `10 Hz`; hardware-native scan rate; dropout `5%`; dropout `15%`; delay `50 ms`; delay `100 ms`; CPU `50%`; CPU `85%`; and bounded odom bias. Do not collapse these into a method-dependent live random schedule. Verify C2 monotonicity directly by replaying identical frames while decreasing trusted horizon and increasing calibrated delay; any increase in the visibility speed limit is a hard failure.

```bash
scripts/run_vda_rhp_benchmark.sh \
  --campaign src/slash_sim/vda_rhp_benchmark/config/campaigns/stress_matrix.yaml \
  --results-root results/vda_rhp/stress_campaign \
  --entrypoint vda_rhp_run_campaign
```

- [ ] **Step 4: Run all eight ablations with pre-registered endpoints**

Verify the parameter diff for each variant contains only its named allowlist before launch. Pre-register these directional endpoints before results are visible:

```text
no_history: lower fixed-duration progress under dropout
history_no_confidence_decay: more history conflicts/rejections or lower clearance under odom bias
fixed_horizon: lower progress or more emergency braking under variable visibility
no_e2e_delay: more trusted-horizon violations under 50/100 ms delay
fixed_compute: higher deadline-miss rate and lower utility/ms under CPU load
no_latency_compensation: higher lateral/heading RMS under delay
no_committed_reuse: lower committed coverage and higher switch/fallback rate
vda_rhp_full: reference
```

For each removal, require either at least `3%` directionally worse mean with paired bootstrap 95% interval excluding zero, or a predeclared operational degradation such as a new safety-gate failure absent from full VDA-RHP. Report a null result honestly; do not redefine the endpoint after seeing data.

For C3 specifically, add a pre-registered `no_e2e_delay + fixed_compute` joint removal under delay and CPU load. On identical-frame pressure sweeps, verify through the typed `PlannerEvidenceFrame.final_result` path that, as age, predicted delay, and braking pressure rise, full VDA-RHP keeps `profiling.allocated_corridor_history_ms` finite, non-negative, no greater than the frame deadline, and monotonically non-decreasing; keeps allocated/completed QP-polish counts monotonically non-increasing with `0 <= completed <= allocated`; and keeps allocated/completed complete forward/backward speed-profile pass counts monotonically non-increasing with the universal bound `0 <= completed <= allocated`. Require `speed_profile_passes_completed >= 1` only when `debug.selected_reference_source == TIER4_QP_NEW`; that row must also have `highest_completed_tier == 4`, `reference_qp_feasible=true`, and `reference_valid=true`. Rows whose typed source is `COMMITTED_REUSE`, `TIER1_SAFE_SEED`, or `DEADLINE_FALLBACK_COMMIT` may have zero completed passes and must remain distinguishable by `selected_reference_source` plus typed mode/status. The `fixed_compute` ablation must hold each allocated corridor-history, QP-polish, and speed-profile value fixed across the same sweep, while every completed count remains bounded by its fixed allocation; it may likewise be zero on reuse/seed/fallback rows. Compare deadline miss and utility/ms for full, each single removal, and the joint removal. This prevents C2 delay logging from being mistaken for C3 delay-aware allocation.

```bash
scripts/run_vda_rhp_benchmark.sh \
  --campaign src/slash_sim/vda_rhp_benchmark/config/campaigns/ablations_30_trials.yaml \
  --results-root results/vda_rhp/ablation_campaign \
  --entrypoint vda_rhp_run_campaign
```

- [ ] **Step 5: Aggregate and decide**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 run vda_rhp_benchmark vda_rhp_aggregate \
  --results-root results/vda_rhp/main_campaign \
  --baseline rhp_2025_functional \
  --proposed vda_rhp_full \
  --bootstrap-resamples 10000 \
  --seed 20260713
```

Expected: exactly 30 registered proposed rows across three tracks, at least 29 completed, and the fixed-duration primary progress improvement is at least `5%` with a 95% interval excluding zero.

- [ ] **Step 6: Commit aggregate evidence**

```bash
git add results/vda_rhp/main_campaign/aggregate_metrics.csv \
  results/vda_rhp/main_campaign/bootstrap.json \
  results/vda_rhp/main_campaign/verdict.md
git commit -m "results: record VDA-RHP simulation campaign"
```

### Task 7: Run Jetson Hardware-in-the-Loop Deadline Stress

**Files:**
- Create: `scripts/run_vda_rhp_jetson_hil.sh`
- Create: `results/vda_rhp/jetson_hil/summary.csv`
- Create: `results/vda_rhp/jetson_hil/verdict.md`

- [ ] **Step 1: Preflight isolation and compute identity**

The script must verify domain `150` differs from the recorded vehicle domain, export `ROS_LOCALHOST_ONLY=1`, verify no VESC or Livox node exists in that isolated graph, record `tegrastats`, CPU governor, OSQP version, host/kernel/package lock, asset hashes, and planner commit, and keep output `/drive_vda_shadow`.

- [ ] **Step 2: Run headless load matrix**

Run scan rates `5 Hz`, `10 Hz`, and hardware-native; CPU loads `0%`, `50%`, `85%`; recording off/on; RViz off/on. Start `stress-ng` as an owned process group with explicit CPU/time limits and stop only that group. Collect corridor/planner/tracker/total P50/P95/P99, deadline miss, superseded frames, age slopes, and real-time factor.

- [ ] **Step 3: Enforce real-time gates**

Require planner P99 below the configured frame deadline, deadline miss below `1%`, no sustained callback backlog, and no scan/odom age growth. A degraded speed is acceptable under load; safety-gate relaxation is not.

- [ ] **Step 4: Commit script and summary**

```bash
git add scripts/run_vda_rhp_jetson_hil.sh \
  results/vda_rhp/jetson_hil/summary.csv \
  results/vda_rhp/jetson_hil/verdict.md
git commit -m "results: add Jetson VDA-RHP deadline evidence"
```

### Task 8: Add Hardware Shadow and Raised-Wheel Safety Procedures

**Files:**
- Create: `scripts/run_vda_rhp_hardware_shadow.sh`
- Create: `scripts/run_vda_rhp_raised_wheel.sh`
- Create: `docs/research/vda_rhp_hardware_gate.md`
- Create: `src/slash_navigation/vda_rhp_planner/launch/vda_rhp_hardware.launch.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/ekf_short_term_odom.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/hardware_shutdown_guard.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_hardware_launch_lock.py`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_hardware_shutdown_guard.py`

**Interfaces:**
- Shadow command: `/drive_vda_shadow` only.
- Raised-wheel production command: `/drive`, allowed only with `--allow-production-drive --operator-armed`, physical e-stop acknowledgement, and an explicit stage speed limit.

- [ ] **Step 1: Write the RED production-lock test**

```python
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[4]
RAISED_SCRIPT = ROOT / "scripts/run_vda_rhp_raised_wheel.sh"
SHADOW_SCRIPT = ROOT / "scripts/run_vda_rhp_hardware_shadow.sh"


def test_shadow_dry_run_has_no_real_drive_publisher():
    result = subprocess.run([str(SHADOW_SCRIPT), "--dry-run"], text=True, capture_output=True)
    assert result.returncode == 0
    assert "/drive_vda_shadow" in result.stdout
    assert "allow_production_drive:=false" in result.stdout


def test_raised_wheel_dry_run_requires_unlocks_and_defaults_to_0p3():
    denied = subprocess.run([str(RAISED_SCRIPT), "--dry-run"], text=True)
    assert denied.returncode != 0
    allowed = subprocess.run([
        str(RAISED_SCRIPT), "--dry-run", "--allow-production-drive",
        "--operator-armed", "--estop-confirmed", "--vehicle-raised",
        "--vesc-direction-checked",
        "--speed-limit", "0.3",
    ], text=True, capture_output=True)
    assert allowed.returncode == 0
    assert "hardware_speed_limit_mps:=0.3" in allowed.stdout
    assert "command_timeout_s:=0.20" in allowed.stdout
    assert "shutdown_zero_command:=true" in allowed.stdout


def test_1p2_stage_requires_passed_0p3_evidence(tmp_path):
    gate = tmp_path / "raised_0p3_verdict.json"
    gate.write_text('{"passed": false, "speed_limit_mps": 0.3}')
    result = subprocess.run([
        str(RAISED_SCRIPT), "--dry-run", "--allow-production-drive",
        "--operator-armed", "--estop-confirmed", "--vehicle-raised",
        "--vesc-direction-checked",
        "--speed-limit", "1.2", "--previous-gate", str(gate),
    ])
    assert result.returncode != 0


def test_1p2_stage_rejects_passed_gate_with_wrong_identity(tmp_path):
    gate = tmp_path / "raised_0p3_verdict.json"
    gate.write_text('{"passed": true, "speed_limit_mps": 0.3, '
                    '"commit": "wrong", "config_sha256": "wrong", '
                    '"vehicle_id": "wrong"}')
    result = subprocess.run([
        str(RAISED_SCRIPT), "--dry-run", "--allow-production-drive",
        "--operator-armed", "--estop-confirmed", "--vehicle-raised",
        "--vesc-direction-checked", "--speed-limit", "1.2",
        "--previous-gate", str(gate),
    ])
    assert result.returncode != 0
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
python3 -m pytest \
  src/slash_navigation/vda_rhp_planner/test/test_hardware_launch_lock.py \
  src/slash_navigation/vda_rhp_planner/test/test_hardware_shutdown_guard.py -q
```

Expected: FAIL because the scripts do not exist.

- [ ] **Step 3: Implement non-bypassable command gates**

Build `vda_rhp_hardware.launch.py` so VESC wheel odometry is remapped to `/vesc/odom_raw` with its TF disabled; `robot_localization` fuses that velocity with MID360 IMU yaw rate/orientation from `/livox/imu` and is the sole publisher of relative `/odom` and `odom -> base_link`. The EKF config sets `world_frame=odom`, uses no map input, enables `two_d_mode`, runs at `50 Hz`, sets `sensor_timeout=0.10 s`, and rejects non-finite covariance.

Before shadow evidence, measure and hash the real `base_link -> livox_frame` extrinsic and verify it with `tf2_echo`. The current stack declares `x=0.27 m`, while the simulation contract uses `0.12 m`; hardware must use the measured real transform in a separate hardware overlay and rerun footprint/collision tests. Do not copy the simulation offset onto the car or silently change the simulation comparison.

The shadow script may launch MID360, ground segmentation, pointcloud-to-laserscan, short-term odom, and VDA-RHP but must graph-check that the planner does not publish `/drive`. The raised-wheel script must abort unless the vehicle is declared raised, physical e-stop confirmed, operator armed, VESC direction checked, command watchdog active at `0.20 s`, and zero-command shutdown installed. It accepts only stage limits `0.3` and `1.2 m/s`; `0.3` is the default first stage, while `1.2` additionally requires a cryptographically hashed passed `0.3 m/s` verdict with matching commit, config hash, and vehicle ID. Apply the selected stage value to both planner command limit and final hardware clamp.

Route production commands through `hardware_shutdown_guard.py`, the sole allowed `/drive` publisher. Its injected-clock/fake-publisher tests must prove: `0.20 s` without a fresh command publishes zero; `SIGINT`, `SIGTERM`, normal shutdown, and exception paths publish zero before exit; non-finite input publishes zero; and the runtime graph contains exactly one `/drive` publisher. Never use a global `pkill` cleanup.

- [ ] **Step 4: Run shadow for 60 seconds and raised-wheel 10/30 seconds**

Shadow must pass reference-QP feasible-rate, valid-reference coverage, committed coverage, clearance, finite, deadline, and graph gates using the same thresholds as simulation. Only then run raised-wheel at `0.3 m/s` for 10 seconds, actively send zero and verify stop, then 30 seconds. Collect at least 500 command-to-wheel-response samples, compute command-transport and actuator-response P95, and write a hashed hardware delay-calibration artifact. Restart the hardware planner with that artifact before allowing the `1.2 m/s` stage. Increase to `1.2 m/s` only after the `0.3 m/s` gate and calibration checks pass, again 10 then 30 seconds.

- [ ] **Step 5: Record actual hardware evidence and commit**

Record topics, frames, graph, bag paths, command publisher, speed/steering maxima, wheel/steering direction, watchdog behavior, and VESC state after shutdown in `vda_rhp_hardware_gate.md`.

```bash
git add scripts/run_vda_rhp_hardware_shadow.sh \
  scripts/run_vda_rhp_raised_wheel.sh \
  docs/research/vda_rhp_hardware_gate.md \
  src/slash_navigation/vda_rhp_planner/launch/vda_rhp_hardware.launch.py \
  src/slash_navigation/vda_rhp_planner/config/ekf_short_term_odom.yaml \
  src/slash_navigation/vda_rhp_planner/vda_rhp_planner/hardware_shutdown_guard.py \
  src/slash_navigation/vda_rhp_planner/test/test_hardware_launch_lock.py \
  src/slash_navigation/vda_rhp_planner/test/test_hardware_shutdown_guard.py
git commit -m "test: add VDA-RHP hardware safety gates"
```

### Task 9: Run Progressive Real-Track Validation

**Files:**
- Create: `scripts/run_vda_rhp_brake_characterization.sh`
- Create: `results/vda_rhp/real_vehicle/brake_calibration.yaml`
- Create: `results/vda_rhp/real_vehicle/trial_manifest.csv`
- Create: `results/vda_rhp/real_vehicle/aggregate_metrics.csv`
- Create: `results/vda_rhp/real_vehicle/verdict.md`

- [ ] **Step 1: Characterize conservative loaded braking before racing**

On a level closed test area with safety operator and e-stop, run at least ten controlled braking trials at each of `0.5`, `0.8`, and `1.2 m/s` across the intended battery range. Record command, relative odom, VESC state, external evaluation truth when available, temperature, and battery voltage. Set `conservative_brake_deceleration_mps2` to `0.90 *` the empirical 5th percentile of valid deceleration magnitude, capped at the simulation provisional value `5.0 m/s²`. Save source bag hashes, inclusion criteria, samples, percentile method, and result in `brake_calibration.yaml`; abort real-track progression if calibration is missing or non-finite.

- [ ] **Step 2: Verify the track and odom assumptions**

Require two geometrically distinct tracks not used for final parameter tuning. Generate relative `/odom` with `robot_localization` EKF from VESC wheel odometry and IMU yaw rate/orientation, publishing `odom -> base_link` with no `map` input. Verify covariance is finite, scan-stamp interpolation succeeds, odom age/skew gates pass, and jump detection forces current-scan-only mode. Confirm control subscribes only to MID360-derived `/scan` and this relative `/odom`. External localization may record ground truth under `/vda_benchmark/ground_truth` but graph guard must prove no controller subscription.

- [ ] **Step 3: Progress through speed gates**

For real-vehicle clearance, independently transform MID360 raw scan endpoints into the measured physical footprint frame and subtract the registered extrinsic/segmentation uncertainty margin. When an external evaluation map/pose exists, also compute executed map clearance offboard; use the minimum independent lower bound. Planner-reported clearance is diagnostic only and cannot pass the gate.

For each track, start with current-scan-only degraded mode at low speed, then temporal mode. Increase speed only after the previous run has zero collision/intervention; independently evaluated minimum clearance at least `0.43 m`; finite commands below every selected speed/steering gate; reference-QP feasible rate among attempted QPs at least `80%`; valid-reference coverage at least `95%`; committed coverage at least `95%`; fallback at most `5%`; emergency braking at most `2%`; planner P99 below deadline; deadline miss below `1%`; queue depth not sustained above one; scan/odom age-slope magnitude below `0.01 s/s`; and controlled zero-command stop.

- [ ] **Step 4: Collect final laps**

Pre-register the lap attempts and collect at least ten collision-free completed laps total across both tracks. Collision or operator intervention remains a failed attempt in the denominator rather than being deleted, paused, or replaced. Report completion and intervention rates alongside the ten accepted laps.

- [ ] **Step 5: Aggregate and commit evaluation metadata**

Store per-lap speed, progress/lap time, independent scan/map clearance, planner-reported clearance discrepancy, tracking, planner timing, fallback, emergency, history conflict, and intervention fields. Do not commit raw bags.

```bash
git add scripts/run_vda_rhp_brake_characterization.sh \
  results/vda_rhp/real_vehicle/brake_calibration.yaml \
  results/vda_rhp/real_vehicle/trial_manifest.csv \
  results/vda_rhp/real_vehicle/aggregate_metrics.csv \
  results/vda_rhp/real_vehicle/verdict.md
git commit -m "results: record VDA-RHP real-track validation"
```

### Task 10: Freeze the Reproducible Final Evidence Package

**Files:**
- Create: `scripts/run_vda_rhp_reproduction.sh`
- Create: `docs/research/vda_rhp_final_verdict.md`
- Update: `docs/research/vda_rhp/claim_source_matrix.csv`
- Update: `docs/research/vda_rhp/innovation_boundary.md`

- [ ] **Step 1: Make the reproduction script fail closed**

The script must check workspace commit/dirty state, host/kernel/Python package lock, dependencies, track hashes, config hashes, ROS domain isolation, graph whitelist, and evidence directory before running. It must reproduce one shadow, one closed-loop simulator, one stress, and one aggregate-analysis case without manual command copying.

- [ ] **Step 2: Run all tests and builds from a clean shell**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_planner \
  vda_rhp_benchmark f1tenth_gym_ros_bridge
colcon test --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_planner \
  vda_rhp_benchmark f1tenth_gym_ros_bridge
colcon test-result --verbose
python3 -m pytest \
  src/slash_navigation/roboracer_china_2025/test/test_bag_inventory.py \
  src/slash_navigation/roboracer_china_2025/test/test_validation_metrics.py -q
git diff --check
```

Expected: zero failed tests and no whitespace errors.

- [ ] **Step 3: Write the final verdict without overclaiming**

Report exact baseline status, C1/C2/C3 evidence, failed trials, exclusions, simulation/HIL/real metrics, bootstrap interval, all safety gates, localization-free graph proof, and limitations. State `VDA_RHP_RESEARCH_PASS` only if every primary success criterion in the approved design passes; otherwise state `VDA_RHP_RESEARCH_NOT_READY` and name each unmet gate.

- [ ] **Step 4: Commit the reproducibility package**

```bash
git add scripts/run_vda_rhp_reproduction.sh \
  docs/research/vda_rhp_final_verdict.md \
  docs/research/vda_rhp/claim_source_matrix.csv \
  docs/research/vda_rhp/innovation_boundary.md
git commit -m "docs: freeze VDA-RHP reproducible evidence"
```

## Exit Criteria

- Six mapless methods and one explicitly non-mapless upper bound are registered with truthful identities.
- All mapless comparisons use identical scan, relative odom, footprint, safety, and start/fault schedules.
- Graph evidence proves controller isolation from map, global TF, ground truth, centerline, and racerline.
- The main campaign has exactly 30 pre-registered trials per method over three evaluation-only tracks, uses failures in the denominator, and has collision reset disabled.
- All seven required ablations and the full method are compared under identical gates.
- VDA-RHP achieves at least `95%` simulation completion and at least `5%` paired mean performance improvement over the 2025 functional baseline with a bootstrap 95% interval excluding zero.
- Accepted trials meet clearance, reference-QP feasible-rate, valid-reference coverage, committed coverage, fallback, emergency, tracking, deadline, and age-slope thresholds.
- Jetson stress evidence shows bounded P99 and no sustained callback backlog.
- Hardware evidence proves finite clamps, correct direction, watchdog zeroing, and stopped VESC after shutdown.
- Final real evidence contains at least ten collision-free laps across two tracks, or the final verdict truthfully remains `VDA_RHP_RESEARCH_NOT_READY`.
