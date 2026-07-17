# VDA-RHP Fast Simulation and Master's Route

**Date:** 2026-07-15
**Primary objective:** reach a defensible 2025 RHP functional reproduction as
quickly as possible, then add one small, testable contribution that directly
addresses the source paper's stated weakness.
**Execution rule:** every algorithm increment must move the simulated vehicle
before another infrastructure layer is added.

## Decision

The route is narrowed to one vertical pipeline:

```text
isolated simulator
→ current-scan local corridor
→ minimum-curvature reference + speed profile
→ odometry-transformed committed reference
→ N=5, T=0.125 s MPC tracking
→ scan-consistency adaptive handoff
```

The proposed master's contribution is **scan-consistency adaptive trajectory
handoff**. The original broad C1/C2/C3 program is retained as optional future
work, not as a prerequisite for graduation.

## Evidence and claim boundary

The supplied paper is:

- `Receding Horizon Smooth Trajectory Generation and Tracking for Autonomous
  Mapless Racing`;
- SHA-256
  `73c942e1d5b1ea2e89389113010988903164781dfda1dad2eebeb0c88bc3e51d`;
- 13 PDF pages;
- no embedded source or supplementary archive.

The implementation label must remain:

> Full-text-informed functional reproduction of Kusuma & Kim (2025),
> independently implemented; original source code and complete
> parameterization were unavailable. Not an exact reproduction.

The paper's indispensable chain is:

1. build a local centerline and left/right widths from the current LiDAR scan;
2. apply the point-count-dependent width modification;
3. solve an open-track minimum-curvature problem and a forward/backward speed
   profile;
4. generate a fresh candidate continuously while tracking an older committed
   reference;
5. transform the committed reference between vehicle frames using odometry;
6. replace it at `progress >= 0.325` or displacement `> 2.5 m`;
7. track it with an Ackermann MPC using `N=5`, `T=0.125 s`, and the paper's
   three point-count-dependent Q/R sets.

Local geometry, committed reference, and MPC are baseline reproduction work,
not new contributions.

## What is already available

### Reuse directly

- typed evidence messages and ROS-independent data contracts;
- the F1TENTH Gym bridge, collision latch, no-reset mode, progress/lap metrics,
  watchdog, relative odometry, and evaluation-only truth split;
- isolated ROS domains, private command topics, staged relay, bag recording,
  process cleanup, and typed benchmark inputs;
- OSQP, SciPy, NumPy, CVXPY, Numba, and ROS 2 Foxy on the target machine;
- local MCO and AUT development assets;
- the validated Spielberg global-raceline run as a simulator/performance
  oracle only.

### Use as reference or baseline

- `BDEvan5/f1tenth_benchmarks` pinned at
  `c9730789dd0fa85fc18dd4b600c5246e134ebe22`, Apache-2.0. Its local-map
  pipeline can be studied or adapted with attribution.
- Its current-scan local-map + minimum-curvature + Pure Pursuit path is the
  nearest 2024 functional baseline.

### Do not silently reuse

- a global raceline, centerline, map pose, particle filter, GMCL, or global TF
  as planner input;
- `battle_fast2` internals as the claimed 2025 implementation;
- code from repositories without a compatible license;
- local MCO/AUT assets as proof that the paper's exact tracks were reproduced
  until their provenance and hashes are reconciled.

## First simulation result

The environment smoke is complete and recorded in
`docs/research/vda_rhp/2026-07-15-mco-environment-smoke.md`.

The vehicle moved `5.069 m` in an eight-second sample at up to `1.5 m/s` and
reached `72.097 m` total progress with zero collision/reset before the legacy
reactive controller stopped. `/drive` was absent; the private
`/vda_rhp/sim_drive` graph had exactly one publisher and one subscriber.

This proves that Gym, ROS messages, LiDAR, odometry, control transport, RViz,
and the typed experiment status run together. It does not pass a lap gate and
does not prove localization-free semantics because the legacy smoke uses map
frame odometry.

## Current execution status and first complete-lap A/B — 2026-07-16

The fastest vertical route is complete in code and in MCO simulation:
current-scan geometry, minimum-curvature QP, speed profile,
odometry-transformed commitment, paper-shaped OSQP-LTV MPC, and the proposed
scan-consistency handoff all run closed-loop. The fixed and adaptive modes each
have both a terminal `60 s` PASS and a terminal complete-lap PASS on `mco`,
seed `1`, with the same vehicle, `1.0 m/s` configured speed cap, safety gates,
and evaluation contract. Simulation command authority remained isolated on
`/drive_vda_shadow -> /drive_sim`; the planner never published to `/drive`.

| Metric | Fixed `60 s` | Adaptive `60 s` | Fixed lap | Adaptive lap | Gate |
| --- | ---: | ---: | ---: | ---: | ---: |
| verdict | PASS | PASS | PASS | PASS | all gates PASS |
| progress / lap count | `46.120 m / 0` | `46.092 m / 0` | `194.398 m / 1` | `205.184 m / 1` | lap cases require at least one |
| first lap crossing | unavailable | unavailable | `311.020 s` | `297.720 s` | reported |
| collision / reset | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0` | zero |
| minimum clearance | `0.6132 m` | `0.5881 m` | `0.4962 m` | `0.5022 m` | at least `0.43 m` |
| candidate feasible | `99.55%` | `97.96%` | `96.24%` | `96.08%` | at least `90%` |
| committed coverage | `100.00%` | `100.00%` | `99.79%` | `99.58%` | at least `95%` |
| handoff discontinuity P95 | `0.0491 m` | `0.0401 m` | `0.0718 m` | `0.0639 m` | at most `0.10 m` |
| deadline miss | `0.455%` | `0.454%` | `0.970%` | `0.338%` | below `1%` |
| emergency / fallback | `0.455%` | `0.680%` | `1.561%` | `0.886%` | at most `2% / 5%` |
| lateral RMS | `0.0138 m` | `0.0148 m` | `0.0232 m` | `0.0194 m` | at most `0.08 m` |
| MPC success | `100.00%` | `100.00%` | `99.96%` | `100.00%` | at least `95%` |
| MPC solve P95 | `3.235 ms` | `3.272 ms` | `3.214 ms` | `3.134 ms` | below `125 ms` |
| planner latency P95 | `97.250 ms` | `93.419 ms` | `97.526 ms` | `91.520 ms` | deadline-gated |
| adaptive evaluation / valid consistency | unavailable | `90.70% / 97.00%` | unavailable | `89.58% / 87.14%` | each at least `80%` when enabled |
| adaptive trigger / switch | unavailable | `1.000% / 0.907%` | unavailable | `0.801% / 0.717%` | each at least `0.1%` when enabled |
| trigger-to-switch success | unavailable | `100.00%` | unavailable | `100.00%` | `100%` when enabled |

The fixed records are the evidence-bearing **2025 functional baseline**; their
adaptive fields are deliberately unavailable. The adaptive records prove that
the proposed mechanism was evaluated and exercised. In the complete-lap bag,
all 17 adaptive triggers occur at exact committed progress
`0.300551–0.323966`, inside the frozen `[0.30, 0.325)` early-switch window.
Their maximum adaptive-trigger discontinuity is `0.0663 m`, and the minimum
fresh current-scan clearance is `0.5329 m`, above the `0.53 m` optional-switch
reserve.

Formal evidence directories are:

- fixed `60 s`: `results/vda_rhp_mco_fixed_60s_v48_hybrid_wall_certificate/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/`;
- fixed lap: `results/vda_rhp_mco_fixed_lap_v46_terminal_sliver_recovery/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/`;
- adaptive `60 s`: `results/vda_rhp_mco_adaptive_60s_v53_fast_finite_validation/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/`;
- adaptive lap: `results/vda_rhp_mco_adaptive_lap_v50_fast_finite_validation/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/`.

For this one seed pair, adaptive first-lap time is `4.28%` lower;
handoff-discontinuity P95 is `18.3%` lower in the short pair and `10.9%` lower
in the lap pair. This is a successful first A/B observation, not evidence of
statistical significance or a completed master's hypothesis. The records were
not produced simultaneously, and later implementation changes must be frozen
before a publication-grade repeated comparison.

The final source state passed `1,432` tests (`519` core, `86` planner, `820`
benchmark, and `7` message-contract tests) plus a five-package `colcon` build.
A detailed evidence and limitation report is recorded in
`docs/research/vda_rhp/2026-07-16-mco-functional-lap-and-adaptive-ab.md`.

### Stage status

| Stage | Current state | Remaining acceptance work |
| --- | --- | --- |
| 0 — foundation evidence | complete | retain artifact-integrity checks |
| 1–2 — current scan, QP, speed | complete in the moving pipeline | preserve unit and safety contracts |
| 3–4 — committed reference + MPC | complete for first MCO lap | AUT generalization and higher-speed tuning remain |
| 5 — 2025 functional baseline | first MCO fixed lap PASS | freeze one source revision, then run repeated MCO/AUT samples |
| 6 — adaptive handoff | first MCO adaptive lap PASS | repeated frozen A/B and hypothesis testing |
| 7 — thesis evaluation | ready to start | six laps per mode/track, statistics, figures, then hardware validation |

## Revised stages

**Execution note — 2026-07-16:** the intermediate PP/AUT lap milestones in
Stages 1–3 below describe the original staged validation order. The integrated
MCO vertical slice reached fixed and adaptive complete-lap PASS first, so those
intermediate lap milestones are no longer blockers. Their unit, mapless-input,
and safety contracts remain regressions; AUT lap work is deferred until its
asset provenance is frozen.

### Stage 0 — Close only the existing evidence blockers

**Budget:** no more than one focused working day.
**Purpose:** preserve the foundation investment without allowing it to expand
again before the planner exists.

Fix the already reproduced false-PASS blockers:

- do not create `verdict.md` before the terminal commit;
- bind generated graph/vehicle/metrics artifacts into the deferred commit;
- make post-rename fsync failure semantics fail closed or explicitly committed;
- disallow a direct immediate PASS without the required terminal event;
- align source-stamp and receipt-time coverage and enforce declared duration;
- resolve the vehicle contract path and consistent regular-file/symlink rules.

Then rerun the existing focused tests and five-package build and commit the
foundation. Do not add more evidence features in this stage.

### Stage 1 — Current-scan corridor with Pure Pursuit

**Budget:** 1–2 working days.
**Goal:** the first genuinely mapless VDA planner vehicle motion.

Implement a ROS-independent scan pipeline:

```text
LaserScan
→ finite forward-sector points
→ left/right ordered boundaries
→ paired midpoint centerline and widths
→ resampled LocalCorridor
→ low-speed Pure Pursuit
```

Use the bridge's benchmark mode and relative `odom→base_link`. The planner
graph may consume only scan, relative odometry, vehicle state, and config.
Global map, centerline, raceline, and ground truth must be evaluator-only.

Acceptance:

- synthetic straight, left/right bend, missing-side, NaN/Inf, and short-scan
  tests pass;
- the corridor and selected path are visible in RViz;
- `60 s` or `100 m` at `0.8–1.0 m/s` with no collision/reset;
- stale or invalid scans produce bounded braking and then zero;
- graph inspection shows no planner subscription to `/map`, ground truth,
  global TF, centerline, or raceline.

### Stage 2 — Current-scan minimum curvature and speed profile

**Budget:** 2–3 working days.
**Goal:** reproduce the 2024 Two-Stage-like functional baseline before adding
cross-frame commitment.

Implement clean-room open-track normal-offset optimization using persistent
OSQP, followed by a forward/backward speed pass constrained by maximum speed,
lateral acceleration, and longitudinal acceleration/deceleration. Track the
result with the Stage 1 Pure Pursuit controller.

Acceptance:

- straight and constant-radius fixtures match expected symmetry and curvature;
- every optimized point respects corridor/vehicle-width bounds;
- candidate feasibility is at least `90%` after warm-up;
- minimum footprint clearance is at least `0.43 m`;
- continuous `60 s` at `1.0 m/s` without collision/reset;
- then one low-speed AUT lap before moving to Stage 3.

### Stage 3 — 2025 committed-reference baseline with Pure Pursuit

**Budget:** 1–2 working days.
**Goal:** isolate and validate the paper's central receding-horizon behavior
before MPC complexity is introduced.

Add:

- correct SE(2) transform `T(current)^-1 T(commit)` with translation, rotation,
  inverse, and round-trip tests;
- monotonic projection/progress on the committed polyline;
- continuous fresh candidate generation;
- fixed baseline handoff at `progress >= 0.325` or displacement `> 2.5 m`;
- controlled fallback for short, stale, or infeasible candidates.

Acceptance:

- both reused and newly committed references occur in recorded evidence;
- committed coverage is at least `95%` after warm-up;
- handoff position discontinuity P95 is at most `0.10 m` at low speed;
- one AUT and one MCO lap at `1.0–1.5 m/s` with zero collision/reset using PP.

### Stage 4 — Paper-shaped MPC tracking

**Budget:** 2–4 working days.
**Goal:** complete the 2025 functional reproduction.

Use a persistent OSQP linear time-varying kinematic Ackermann MPC with:

- `N=5`;
- `T=0.125 s`;
- tangent-derived reference heading;
- `atan(L*kappa)` steering reference;
- the paper's turning, near-turning, and long-straight Q/R matrices;
- warm start and the most recent complete feasible solution;
- explicit infeasible, timeout, stale-input, and non-finite braking paths.

This must be named and documented as an OSQP-LTV substitution for the paper's
CasADi/IPOPT nonlinear MPC, not as an exact solver reproduction.

Acceptance:

- MPC solve success at least `95%`;
- solve-time P95 below `125 ms`, with P99 and deadline misses also reported;
- lateral RMS at most `0.08 m` on successful low-speed laps;
- one zero-collision MCO lap at `1.5–2.0 m/s`;
- no regression to global-map planner inputs.

### Stage 5 — Freeze the 2025 functional baseline

Compare, under identical safety limits:

1. current-scan corridor + PP;
2. current-scan minimum curvature + PP;
3. fixed-handoff committed reference + MPC.

The first target is structural and directional agreement, not the paper's
absolute lap times. The desired trend is higher corner speed and lower or equal
mean lap time for the committed-MPC method than the current-scan method without
additional collisions.

Run six laps per method on AUT and MCO after asset provenance is frozen. Report
mean/std lap time, curvature, arc length, corner speed, collisions, clearance,
candidate feasibility, committed coverage, solve timing, and message age.

### Stage 6 — Master's contribution: scan-consistency adaptive handoff

**Budget:** 2–3 working days for the first A/B result.
**Goal:** reduce delayed or badly timed trajectory replacement without changing
the optimizer, tracker, vehicle limits, or safety gates.

Let `r_f(s)` be the latest feasible fresh reference, `r_c(s)` the committed
reference transformed to the current vehicle frame, `n_f(s)` the fresh path
normal, and `w_free(s)` the usable half-width after vehicle and safety margins.
Define the normalized disagreement:

```text
e_cons = P90_s(
  abs(n_f(s)^T (r_c(s) - r_f(s))) / max(w_free(s), epsilon)
)
```

The proposed policy commits early when:

```text
e_cons >= 0.35 for K=3 consecutive valid scans
and the fresh candidate is feasible
and both fresh-clearance certificates are >= 0.53 m
and a base_link candidate contains at least 10 points
and the minimum 0.50 s hold time has elapsed
and committed progress is in [0.30, 0.325)
```

The `0.53 m` optional-switch reserve is the immutable physical clearance
contract (`0.43 m`) plus the benchmark's maximum allowed handoff jump
(`0.10 m`). Consistency evidence may accumulate before progress `0.30`, capped
at `K-1`, but release requires a complete current valid frame inside the
authorization window. The paper's `0.325 / 2.5 m` rule remains the mandatory
fixed handoff and is never delayed or weakened. These values produced the
first MCO A/B PASS; freeze them before the repeated MCO/AUT evaluation.

This is deliberately one small module. A trusted-horizon/latency/braking
extension may be added only if the consistency trigger is insufficient; it is
not required for the first thesis result.

Primary hypotheses:

- handoff lateral-disagreement P95 improves by at least `30%`;
- lap-time standard deviation or coefficient of variation improves by at least
  `20%`;
- mean lap time is no worse than `+2%`, with a target improvement of `1–3%`;
- collision/reset count, minimum clearance, and solver success do not regress;
- switch rate remains bounded and does not chatter.

The novelty claim remains a candidate until a focused literature search checks
adaptive replanning/handoff criteria in local autonomous racing.

### Stage 7 — Thesis evaluation

Use Spielberg for tuning and AUT/MCO for frozen evaluation. Begin with six laps
per method/track to match the paper's sample count, then expand seeds only after
the pipeline is stable. The minimum thesis table is:

```text
current-scan mincurv + PP
fixed-handoff 2025 functional + MPC
adaptive-handoff proposed + MPC
```

Disparity Extender, full MPCC, C1 history fusion, C2 latency-speed coupling,
C3 compute allocation, HIL, and real-car deployment are optional extensions.
They must not block the first defensible simulation result.

## Fast schedule

With concentrated development and immediate simulation after each slice:

- Day 0–1: Stage 0 foundation close;
- Day 1–2: mapless corridor + PP moving run;
- Day 3–5: minimum-curvature QP + speed profile;
- Day 5–6: committed reference and fixed handoff;
- Day 7–10: MPC and first 2025-functional lap;
- Day 10–12: adaptive handoff and first A/B;
- following 1–2 weeks: tuning, six-lap runs, statistics, figures, and thesis
  wording.

The first paper-shaped simulation lap is therefore a roughly 7–10 focused-day
target, not a promise of an exact reproduction. Thesis-grade multi-run evidence
requires additional stabilization time.

## Immediate implementation order — updated 2026-07-16

1. Freeze a source revision together with the four formal MCO PASS directories;
   never replace failed or intermediate bags with only the favorable result.
2. Re-run fixed and adaptive MCO complete-lap cases from that exact revision
   for six accepted samples per mode, varying declared seeds while holding the
   vehicle, speed, safety, map hashes, and evaluator gates fixed.
3. Reconcile and freeze AUT asset provenance, then repeat the same six-lap pair
   on AUT. A failed run remains a sample, not a tuning opportunity.
4. Report paired and unpaired descriptive statistics, confidence intervals,
   effect sizes, collision/reset counts, clearance, solver timing, handoff
   discontinuity, and lap-time variance. Keep the single-seed result above
   separate from the confirmatory table.
5. Claim an adaptive benefit only if those frozen repeated results support the
   preregistered hypotheses. Otherwise report the null or mixed result and tune
   only in a newly declared development phase.
6. After simulation evidence is frozen, port conservatively to the real car at
   low speed with the physical `0.43 m` clearance contract unchanged and with
   the simulator-only vehicle contract explicitly revalidated.
