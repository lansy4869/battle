# VDA-RHP Foundation and Reproducible Harness Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Freeze the research evidence boundary, create typed ROS and pure-Python contracts, and establish an isolated, repeatable simulation harness before implementing either the 2025 functional baseline or VDA-RHP.

**Architecture:** A new `vda_rhp_msgs` interface package owns evidence-bearing ROS messages, `vda_rhp_core` owns all ROS-independent algorithms, and `vda_rhp_planner` owns only planner ROS adapters. A separate `vda_rhp_benchmark` package owns manifests, graph guards, bag analysis, metrics, verdicts, and process orchestration. The gym bridge exposes relative control odom separately from evaluation-only global truth. The benchmark runner launches each case in its own ROS domain and never routes a new planner to the simulator command input until readiness and graph gates pass.

**Tech Stack:** ROS 2 Foxy, Python 3.8, `ament_cmake`, `ament_python`, `rosidl`, `rclpy`, NumPy, PyYAML, pytest, `ros2 bag`, F1TENTH gym.

## Global Constraints

- Treat `docs/superpowers/specs/2026-07-13-vda-rhp-mapless-racing-design.md` as the normative design.
- Do not modify `battle_fast2_node.py`, its launch defaults, or the validated global-raceline minimum-curvature implementation.
- Do not claim exact reproduction of the 2025 paper until the full paper and any supplement have been inspected.
- Default command output remains `/drive_vda_shadow`; the harness alone controls the relay to the simulator's private drive input.
- The simulator must run with `auto_reset_on_collision:=false`; a collision ends and fails the case.
- Use `ROS_DOMAIN_ID` in the inclusive range `120..179` for VDA-RHP simulation cases; never use the vehicle's ROS domain.
- Run benchmark nodes with `use_sim_time=false`: ROS message stamps and transport ages use the same host wall clock, planner deadlines use monotonic time, and simulator progress uses the explicit `sim_time_s` field. Controller nodes must not subscribe to `/clock`.
- Keep all planner-domain dataclasses free of ROS imports.
- Support Python 3.8: use `typing.Optional` and `typing.List`, not PEP 604 `X | Y` syntax.
- Apply TDD to every behavior: add a failing test, observe RED, implement the smallest change, observe GREEN, then commit.

---

## Plan Sequence

Execute this suite strictly in order:

1. `2026-07-13-vda-rhp-01-foundation-harness.md`
2. `2026-07-13-vda-rhp-02-2025-functional-baseline.md`
3. `2026-07-13-vda-rhp-03-proposed-method.md`
4. `2026-07-13-vda-rhp-04-evaluation-deployment.md`

Plan 01 may complete with `NOVELTY_GATE: CLOSED`; that state blocks Plans 02–04 until the full 2025 paper review opens the gate. Every later plan also stops at its own exit criteria rather than carrying a failed result forward.

## Milestone Interface Freeze

This plan creates these packages without adding planner behavior:

```text
src/slash_navigation/vda_rhp_msgs/
src/slash_navigation/vda_rhp_core/
src/slash_navigation/vda_rhp_planner/
src/slash_sim/vda_rhp_benchmark/
```

The pure-Python package must expose these stable model names from `vda_rhp_core.models`:

```python
Point2D
PoseDelta2D
BoundarySample
TemporalCorridor
TrajectorySample
Trajectory
VehicleState
PlannerResult
```

The ROS package must expose:

```text
vda_rhp_msgs/msg/TemporalCorridor
vda_rhp_msgs/msg/CorridorSample
vda_rhp_msgs/msg/PlannerDebug
vda_rhp_msgs/msg/PlannerProfiling
vda_rhp_msgs/msg/ExperimentStatus
```

### Task 0: Restore the Existing Validation Tooling Baseline

**Files:**
- Create from exact historical blobs: `scripts/inventory_rosbags.py`
- Create from exact historical blobs: `scripts/analyze_racing_validation_bags.py`
- Verify: `src/slash_navigation/roboracer_china_2025/test/test_bag_inventory.py`
- Verify: `src/slash_navigation/roboracer_china_2025/test/test_validation_metrics.py`

**Interfaces:**
- Historical source: `origin/test0711@38f4e9f`.
- Scope: restore legacy Battle/global-raceline evidence tools only; do not use their global-map assumptions in VDA-RHP metrics.

- [ ] **Step 1: Reproduce the existing RED state**

```bash
cd /home/jetson/slash_ws
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -p no:cacheprovider \
  src/slash_navigation/roboracer_china_2025/test/test_bag_inventory.py \
  src/slash_navigation/roboracer_china_2025/test/test_validation_metrics.py -q
```

Expected: `16 failed`, with missing `scripts.inventory_rosbags` and `scripts.analyze_racing_validation_bags` as the common cause.

- [ ] **Step 2: Inspect and restore only the two exact blobs**

```bash
git fetch origin test0711
git show 38f4e9f:scripts/inventory_rosbags.py > /tmp/inventory_rosbags.py.reference
git show 38f4e9f:scripts/analyze_racing_validation_bags.py > /tmp/analyze_racing_validation_bags.py.reference
sha256sum /tmp/inventory_rosbags.py.reference /tmp/analyze_racing_validation_bags.py.reference
```

Use `apply_patch` to create the two repository files with byte-identical content from the inspected references. Do not restore any other path from that commit. Record the two SHA256 values in the commit body.

- [ ] **Step 3: Run GREEN**

Run the Step 1 command again.

Expected: `16 passed`.

- [ ] **Step 4: Commit the legacy restoration**

```bash
git add scripts/inventory_rosbags.py scripts/analyze_racing_validation_bags.py
git commit -m "fix: restore legacy validation tools"
```

### Task 1: Register Evidence and Gate Novelty Claims

**Files:**
- Create: `docs/research/vda_rhp/sources.yaml`
- Create: `docs/research/vda_rhp/claim_source_matrix.csv`
- Create: `docs/research/vda_rhp/innovation_boundary.md`
- Create: `src/slash_navigation/vda_rhp_core/test/test_claim_source_matrix.py`

**Interfaces:**
- Input: the five sources listed in the approved design.
- Output: one auditable row for every baseline capability and proposed contribution.

- [ ] **Step 1: Write the RED documentation-contract test**

Create `test_claim_source_matrix.py`:

```python
from pathlib import Path


import csv
import yaml


ROOT = Path(__file__).resolve().parents[4]
SOURCES = ROOT / "docs/research/vda_rhp/sources.yaml"
MATRIX = ROOT / "docs/research/vda_rhp/claim_source_matrix.csv"


def test_claim_matrix_has_sources_locators_and_required_rows():
    source_ids = {item["source_id"] for item in yaml.safe_load(SOURCES.read_text())["sources"]}
    with MATRIX.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert {"B12", "B24", "B25", "C1", "C2", "C3"} <= {
        row["claim_id"] for row in rows
    }
    assert all(row["source_id"] in source_ids for row in rows)
    assert all(row["locator"] for row in rows)
    assert {row["status"] for row in rows} <= {
        "CONFIRMED_FULL_TEXT", "CONFIRMED_PUBLIC", "PROVISIONAL"
    }


def test_missing_2025_full_text_keeps_novelty_gate_closed():
    sources = yaml.safe_load(SOURCES.read_text())["sources"]
    paper = next(item for item in sources if item["source_id"] == "KUSUMA_KIM_2025")
    boundary = (ROOT / "docs/research/vda_rhp/innovation_boundary.md").read_text()
    if paper["access_level"] != "FULL_TEXT":
        assert "NOVELTY_GATE: CLOSED" in boundary
        assert "Functional reproduction" in boundary
    else:
        assert len(paper["local_sha256"]) == 64
        assert int(paper["page_count"]) > 0
        assert paper["retrieved_at"]
        assert "NOVELTY_GATE: OPEN" in boundary
        assert "REVIEWER:" in boundary
        assert "APPROVED_AT:" in boundary
        for claim_id in ("C1", "C2", "C3"):
            assert "{} OVERLAP_DECISION:".format(claim_id) in boundary
```

- [ ] **Step 2: Run the RED test**

Run:

```bash
cd /home/jetson/slash_ws
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_claim_source_matrix.py -q
```

Expected: FAIL because the evidence files do not exist.

- [ ] **Step 3: Create the matrix with explicit evidence states**

Create `sources.yaml` with `source_id`, citation, DOI or URL, access level, retrieval date, local SHA256 when legally obtained, and page count. Do not commit a copyrighted full-paper PDF.

Create `claim_source_matrix.csv` with this exact header:

```csv
claim_id,component,claim_text,source_id,locator,evidence_type,status,baseline_or_novelty,implementation_consequence
```

Include B12, B24, B25, C1, C2, and C3 with non-empty locators. Create `innovation_boundary.md` containing either `NOVELTY_GATE: CLOSED` when the full 2025 paper is unavailable or `NOVELTY_GATE: OPEN` with the dated C1/C2/C3 overlap decision after full-text review. Use these required statements:

```markdown
The 2025 method remains a Functional reproduction until its full paper, supplementary material, and discoverable author code have been reviewed.

Exact reproduction is forbidden unless parameters and algorithms are source-verifiable.
```

Add a dated review log containing the reviewer, retrieved artifact hash, section/page locators, and whether C1/C2/C3 overlap changed. A closed novelty gate blocks Plans 02 and 03 but does not block completion of the benchmark harness in this plan.

- [ ] **Step 4: Run the GREEN test**

Run the Step 2 command again.

Expected: `2 passed`.

- [ ] **Step 5: Commit the evidence gate**

```bash
git add docs/research/vda_rhp src/slash_navigation/vda_rhp_core/test/test_claim_source_matrix.py
git commit -m "docs: freeze VDA-RHP evidence boundary"
```

### Task 2: Create Typed ROS Evidence Messages

**Files:**
- Create: `src/slash_navigation/vda_rhp_msgs/CMakeLists.txt`
- Create: `src/slash_navigation/vda_rhp_msgs/package.xml`
- Create: `src/slash_navigation/vda_rhp_msgs/msg/CorridorSample.msg`
- Create: `src/slash_navigation/vda_rhp_msgs/msg/TemporalCorridor.msg`
- Create: `src/slash_navigation/vda_rhp_msgs/msg/PlannerDebug.msg`
- Create: `src/slash_navigation/vda_rhp_msgs/msg/PlannerProfiling.msg`
- Create: `src/slash_navigation/vda_rhp_msgs/msg/ExperimentStatus.msg`
- Create: `src/slash_navigation/vda_rhp_msgs/test/test_message_contract.py`

**Interfaces:**
- `TemporalCorridor` carries point source, age, odom distance, support, confidence, and trusted horizon.
- `PlannerDebug` makes method variant, mode, feasibility, speed gates, and failure reason observable.
- `PlannerProfiling` carries source age, per-stage time, deadline, executed tier, and miss state.
- `ExperimentStatus` is simulator/evaluation telemetry and is never a planner input.

- [ ] **Step 1: Write the RED message-contract test**

Create `test_message_contract.py`:

```python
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
```

- [ ] **Step 2: Run the RED test**

```bash
cd /home/jetson/slash_ws
python3 -m pytest src/slash_navigation/vda_rhp_msgs/test/test_message_contract.py -q
```

Expected: FAIL because the message files do not exist.

- [ ] **Step 3: Define the messages**

Use these exact fields in `CorridorSample.msg`:

```text
uint8 SOURCE_CURRENT_SCAN=0
uint8 SOURCE_TRANSFORMED_HISTORY=1
uint8 SOURCE_INFERRED_BOUNDARY=2
float32 s_m
geometry_msgs/Point32 center
geometry_msgs/Point32 left_point
geometry_msgs/Point32 right_point
float32 left_width_m
float32 right_width_m
float32 left_confidence
float32 right_confidence
uint8 left_source
uint8 right_source
float32 left_age_s
float32 right_age_s
float32 left_odom_distance_m
float32 right_odom_distance_m
uint32 left_support_count
uint32 right_support_count
```

Use these exact fields in `TemporalCorridor.msg`:

```text
std_msgs/Header header
uint8 OBSERVATION_NONE=0
uint8 OBSERVATION_LEFT=1
uint8 OBSERVATION_RIGHT=2
uint8 OBSERVATION_BOTH=3
CorridorSample[] samples
float32 trusted_horizon_m
float32 minimum_confidence
uint8 current_observation
bool continuous
bool odom_degraded
uint32 history_segment_count
bool left_directly_observed
bool right_directly_observed
```

Use these exact fields in `PlannerDebug.msg`:

```text
std_msgs/Header header
uint8 MODE_NORMAL=0
uint8 MODE_VISIBILITY_LIMITED=1
uint8 MODE_ODOM_DEGRADED=2
uint8 MODE_DEADLINE_FALLBACK=3
uint8 MODE_NO_FEASIBLE_TRAJECTORY=4
uint8 MODE_EMERGENCY_BRAKE=5
string method_variant
uint8 TRACKER_GEOMETRIC=0
uint8 TRACKER_OSQP_MPC=1
uint8 tracker_backend
uint8 mode
string failure_reason
uint32 candidate_total
uint32 candidate_feasible
bool committed_valid
bool fallback
bool emergency_brake
bool no_feasible_trajectory
bool trajectory_switched
bool trusted_horizon_violated
float32 trusted_horizon_m
float32 committed_remaining_m
float32 minimum_clearance_m
float32 minimum_ttc_s
float32 max_abs_curvature_inv_m
float32 max_abs_curvature_rate_inv_m2
float32 visibility_speed_limit_mps
float32 curvature_speed_limit_mps
float32 remaining_length_speed_limit_mps
float32 ttc_speed_limit_mps
float32 steering_rate_speed_limit_mps
float32 hardware_speed_limit_mps
float32 selected_speed_limit_mps
float32 command_speed_mps
float32 command_steering_rad
float32 tracking_lateral_error_m
float32 tracking_heading_error_rad
uint32 history_conflict_count
uint32 history_rejection_count
uint32 trajectory_switch_count
uint32 steering_limit_violation_count
uint32 curvature_limit_violation_count
uint32 curvature_rate_limit_violation_count
uint32 speed_limit_violation_count
uint32 limit_violation_count
```

Use these exact fields in `PlannerProfiling.msg`:

```text
std_msgs/Header header
uint64 frame_sequence
builtin_interfaces/Time scan_stamp
builtin_interfaces/Time odom_stamp
float32 scan_age_ms
float32 odom_age_ms
float32 predicted_e2e_delay_ms
float32 e2e_delay_ms
float32 sensor_pipeline_ms
bool perception_breakdown_valid
float32 ground_segmentation_ms
float32 pointcloud_to_scan_ms
float32 ros_transport_ms
float32 corridor_ms
float32 tier0_ms
float32 tier1_ms
float32 tier2_ms
float32 tier3_ms
float32 tier4_ms
float32 planning_ms
float32 tracking_ms
float32 command_transport_ms
float32 actuator_response_ms
float32 total_ms
float32 deadline_ms
uint8 highest_completed_tier
bool deadline_missed
uint32 dropped_scan_count
uint32 dropped_odom_count
uint32 invalid_scan_count
uint32 invalid_odom_count
uint8 planner_queue_depth
float32 utility_per_compute_ms
float32 age_pressure
float32 delay_pressure
float32 braking_pressure
uint32 allocated_candidate_count
float32 allocated_corridor_history_ms
```

Use these exact fields in `ExperimentStatus.msg`:

```text
std_msgs/Header header
bool collision
uint32 collision_count
uint32 reset_count
float32 progress_m
uint32 lap_count
uint32 rejected_progress_jump_count
float32 current_lap_time_s
float32 last_lap_time_s
uint64 sim_step
float64 sim_time_s
float64 wall_elapsed_s
float32 real_time_factor
builtin_interfaces/Time last_command_source_stamp
bool command_transport_age_valid
float32 command_transport_age_ms
```

Configure `rosidl_generate_interfaces` for all five messages with dependencies `builtin_interfaces`, `geometry_msgs`, and `std_msgs`. Add `<member_of_group>rosidl_interface_packages</member_of_group>` and runtime dependencies in `package.xml`.

- [ ] **Step 4: Build and inspect the generated contract**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select vda_rhp_msgs
source install/setup.bash
ros2 interface show vda_rhp_msgs/msg/PlannerDebug
python3 -m pytest src/slash_navigation/vda_rhp_msgs/test/test_message_contract.py -q
```

Expected: build succeeds, the interface output includes `candidate_feasible`, and pytest reports `2 passed`.

- [ ] **Step 5: Commit the interface package**

```bash
git add src/slash_navigation/vda_rhp_msgs
git commit -m "feat: add VDA-RHP evidence messages"
```

### Task 3: Scaffold the ROS-Independent Core Package

**Files:**
- Create: `src/slash_navigation/vda_rhp_core/package.xml`
- Create: `src/slash_navigation/vda_rhp_core/setup.py`
- Create: `src/slash_navigation/vda_rhp_core/setup.cfg`
- Create: `src/slash_navigation/vda_rhp_core/resource/vda_rhp_core`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/__init__.py`
- Create: `src/slash_navigation/vda_rhp_core/vda_rhp_core/models.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_models.py`
- Create: `src/slash_navigation/vda_rhp_core/test/test_no_ros_imports.py`
- Create: `src/slash_navigation/vda_rhp_planner/package.xml`
- Create: `src/slash_navigation/vda_rhp_planner/setup.py`
- Create: `src/slash_navigation/vda_rhp_planner/setup.cfg`
- Create: `src/slash_navigation/vda_rhp_planner/resource/vda_rhp_planner`
- Create: `src/slash_navigation/vda_rhp_planner/vda_rhp_planner/__init__.py`
- Create: `src/slash_navigation/vda_rhp_planner/config/vehicle.yaml`
- Create: `src/slash_navigation/vda_rhp_planner/test/test_package_boundary.py`

**Interfaces:**
- Domain models are immutable dataclasses with finite-number validation.
- ROS conversion belongs in a later adapter module, not in `models.py`.

- [ ] **Step 1: Write RED tests for domain invariants**

Create `test_models.py`:

```python
import math

import pytest

from vda_rhp_core.models import (
    BoundarySample,
    PlannerResult,
    Point2D,
    TemporalCorridor,
    Trajectory,
    TrajectorySample,
    VehicleState,
)


def test_boundary_sample_rejects_confidence_outside_unit_interval():
    with pytest.raises(ValueError, match="confidence"):
        BoundarySample(0.0, Point2D(1.0, 0.5), "current_scan", 0.0, 0.0, 3, 1.1)


def test_trajectory_sample_rejects_non_finite_values():
    with pytest.raises(ValueError, match="finite"):
        TrajectorySample(0.0, 0.0, 0.0, math.nan, 0.0, 1.0)


def test_corridor_requires_paired_strictly_increasing_stations():
    left = BoundarySample(0.0, Point2D(0.0, 1.0), "current_scan", 0.0, 0.0, 3, 1.0)
    with pytest.raises(ValueError, match="paired stations"):
        TemporalCorridor((left,), (), 0.0, 1.0, "both", False, False, 0, True, True)


def test_aggregate_models_reject_nonfinite_or_impossible_counts():
    with pytest.raises(ValueError, match="finite"):
        Trajectory((), math.nan, 0.0, 1.0, "base_link")
    with pytest.raises(ValueError, match="finite"):
        VehicleState(math.nan, 0.0, 0.0)
    with pytest.raises(ValueError, match="candidate"):
        PlannerResult(None, "failure", "none", 1, 2, 0)
```

- [ ] **Step 2: Run the RED tests**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test/test_models.py -q
```

Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement the package and immutable models**

Define in `models.py`:

```python
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class Point2D:
    x: float
    y: float


@dataclass(frozen=True)
class PoseDelta2D:
    dx_m: float
    dy_m: float
    dyaw_rad: float
    dt_s: float
    accumulated_distance_m: float


@dataclass(frozen=True)
class BoundarySample:
    s_m: float
    point: Point2D
    source: str
    age_s: float
    odom_distance_m: float
    support_count: int
    confidence: float

    def __post_init__(self):
        values = (self.s_m, self.point.x, self.point.y, self.age_s,
                  self.odom_distance_m, self.confidence)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("boundary values must be finite")
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be in [0, 1]")


@dataclass(frozen=True)
class TemporalCorridor:
    left: Tuple[BoundarySample, ...]
    right: Tuple[BoundarySample, ...]
    trusted_horizon_m: float
    minimum_confidence: float
    current_observation: str
    continuous: bool
    odom_degraded: bool
    history_segment_count: int
    left_directly_observed: bool
    right_directly_observed: bool


@dataclass(frozen=True)
class TrajectorySample:
    s_m: float
    x_m: float
    y_m: float
    yaw_rad: float
    curvature_inv_m: float
    speed_mps: float

    def __post_init__(self):
        if not all(math.isfinite(value) for value in (
            self.s_m, self.x_m, self.y_m, self.yaw_rad,
            self.curvature_inv_m, self.speed_mps,
        )):
            raise ValueError("trajectory values must be finite")


@dataclass(frozen=True)
class Trajectory:
    samples: Tuple[TrajectorySample, ...]
    minimum_clearance_m: float
    cost: float
    reference_stamp_s: float
    frame_id: str


@dataclass(frozen=True)
class VehicleState:
    speed_mps: float
    steering_rad: float
    yaw_rate_radps: float


@dataclass(frozen=True)
class PlannerResult:
    trajectory: Optional[Trajectory]
    mode: str
    failure_reason: str
    candidate_total: int
    candidate_feasible: int
    highest_completed_tier: int
```

Import `math`, export all model names in the core `__init__.py`, and declare only `python3-numpy` and `python3-scipy` as core runtime dependencies. Register no core executable.

Create the empty ROS adapter package with dependencies on `rclpy`, `vda_rhp_core`, `vda_rhp_msgs`, `ackermann_msgs`, `nav_msgs`, and `sensor_msgs`. Install `config/vehicle.yaml` through `setup.py`. Register no planner executable until Plan 02.

Add `__post_init__` validation to every aggregate model: finite/non-negative horizon, clearance, cost, reference stamp, and speed; finite signed steering and yaw rate; non-empty trajectory frame; paired left/right lengths; strictly increasing matching station values; non-negative history/tier/candidate counts; and `candidate_feasible <= candidate_total`. Add `test_package_boundary.py` to assert the Phase-1 adapter package has no console script and that the dependency direction is `vda_rhp_planner -> vda_rhp_core`, never the reverse.

Freeze this initial simulation vehicle contract in `vehicle.yaml` and require a `source` and `validation_status` alongside each group:

```yaml
geometry:
  wheelbase_m: 0.25
  vehicle_length_m: 0.50
  vehicle_width_m: 0.29
  laser_x_offset_m: 0.12
safety:
  minimum_footprint_clearance_m: 0.43
  collision_check_ds_m: 0.10
steering:
  maximum_angle_rad: 0.42
  maximum_rate_radps: 1.40
  maximum_curvature_rate_inv_m2: 3.0
dynamics:
  maximum_acceleration_mps2: 3.0
  conservative_brake_deceleration_mps2: 5.0
  maximum_lateral_acceleration_mps2: 6.0
  hardware_speed_limit_mps: 5.0
metadata:
  source: existing_f1tenth_and_validated_mincurv_configuration
  validation_status: SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE
```

Derive maximum curvature as `tan(maximum_angle_rad) / wheelbase_m`; do not duplicate it as an independently tunable value. Test exact required keys, finite positive values, `0.43 m` clearance, and the provisional hardware status. Plan 04 must replace only calibration-dependent dynamics with measured hardware evidence before real driving.

Add `test_no_ros_imports.py` that walks every Python file under `vda_rhp_core`, parses it with `ast`, and fails if any `Import` or `ImportFrom` root name is one of `rclpy`, `sensor_msgs`, `nav_msgs`, `ackermann_msgs`, `geometry_msgs`, `vda_rhp_msgs`, or `tf2_ros`. The same test must run `python3 -m py_compile` on every core module to enforce Python 3.8 syntax compatibility.

- [ ] **Step 4: Run package tests and import smoke**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core \
python3 -m pytest src/slash_navigation/vda_rhp_core/test -q
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select vda_rhp_msgs vda_rhp_core vda_rhp_planner
```

Expected: all model and no-ROS boundary tests pass and both packages build successfully.

- [ ] **Step 5: Commit the package skeleton**

```bash
git add src/slash_navigation/vda_rhp_core src/slash_navigation/vda_rhp_planner
git commit -m "feat: scaffold ROS-independent VDA-RHP core"
```

### Task 4: Add Evaluation-Only Gym Telemetry

**Files:**
- Modify: `src/slash_sim/f1tenth_gym_ros_bridge/package.xml`
- Modify: `src/slash_sim/f1tenth_gym_ros_bridge/f1tenth_gym_ros_bridge/gym_bridge_node.py`
- Create: `src/slash_sim/f1tenth_gym_ros_bridge/f1tenth_gym_ros_bridge/simulation_state.py`
- Create: `src/slash_sim/f1tenth_gym_ros_bridge/test/test_experiment_status.py`

**Interfaces:**
- Publishes `/f1tenth_gym/experiment_status` as `vda_rhp_msgs/ExperimentStatus`.
- In benchmark mode, publishes zero-origin relative `/odom` in frame `odom` and evaluation-only absolute `/vda_benchmark/ground_truth/odom` in frame `map`.
- This topic is permitted for evaluation and forbidden as a planner subscription.

- [ ] **Step 1: Write RED tests for progress and collision latching**

Extract a ROS-free `ExperimentAccumulator` into the bridge module and test it:

```python
import numpy as np

from f1tenth_gym_ros_bridge.simulation_state import (
    CommandWatchdog,
    ExperimentAccumulator,
    RelativeOdomOrigin,
)


def test_collision_is_latched_and_reset_count_stays_zero_without_auto_reset():
    acc = ExperimentAccumulator(np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]))
    acc.update(0.5, 0.0, collision=True, reset_happened=False, now_s=2.0)
    acc.update(0.6, 0.0, collision=False, reset_happened=False, now_s=2.1)
    assert acc.collision_count == 1
    assert acc.collision
    assert acc.reset_count == 0


def test_crossing_start_after_forward_progress_increments_lap_once():
    centerline = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    acc = ExperimentAccumulator(centerline)
    for index, point in enumerate((centerline[1], centerline[2], centerline[3], centerline[0])):
        acc.update(float(point[0]), float(point[1]), False, False, float(index + 1))
    assert acc.lap_count == 1
    assert acc.last_lap_time_s > 0.0


def test_start_line_jitter_and_teleport_do_not_increment_lap():
    centerline = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    acc = ExperimentAccumulator(centerline, minimum_lap_fraction=0.90,
                                maximum_step_fraction=0.30)
    for point in (centerline[0], centerline[3], centerline[0], centerline[2]):
        acc.update(float(point[0]), float(point[1]), False, False, 1.0)
    assert acc.lap_count == 0
    assert acc.rejected_progress_jump_count >= 1


def test_relative_odom_starts_at_zero_and_never_uses_map_frame():
    origin = RelativeOdomOrigin(x_m=10.0, y_m=-3.0, yaw_rad=0.5)
    relative = origin.to_relative(x_m=10.0, y_m=-3.0, yaw_rad=0.5)
    assert np.allclose((relative.x_m, relative.y_m, relative.yaw_rad), (0.0, 0.0, 0.0))


def test_relative_odom_rotates_translation_into_zero_origin_frame():
    origin = RelativeOdomOrigin(x_m=10.0, y_m=-3.0, yaw_rad=np.pi / 2.0)
    relative = origin.to_relative(x_m=10.0, y_m=-2.0, yaw_rad=np.pi / 2.0)
    assert np.allclose((relative.x_m, relative.y_m, relative.yaw_rad), (1.0, 0.0, 0.0))


def test_command_watchdog_returns_zero_after_timeout():
    watchdog = CommandWatchdog(timeout_s=0.20)
    watchdog.update(steering_rad=0.1, speed_mps=2.0, stamp_s=1.0)
    assert watchdog.command_at(1.19).speed_mps == 2.0
    assert watchdog.command_at(1.21).speed_mps == 0.0
```

- [ ] **Step 2: Run the RED tests**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/f1tenth_gym_ros_bridge \
python3 -m pytest src/slash_sim/f1tenth_gym_ros_bridge/test/test_experiment_status.py -q
```

Expected: FAIL because `ExperimentAccumulator` does not exist.

- [ ] **Step 3: Implement telemetry without changing dynamics**

Implement directed centerline arc-length projection and unwrapping in `simulation_state.py`, which must not import ROS, Gym, or `f110_gym`. Require at least `0.90` lap of accumulated forward arc length before accepting a start-line crossing; reject reverse wraps and any single-step jump above `0.30` lap. Latch each collision edge exactly once, increment reset count only when an actual reset is executed, and publish `ExperimentStatus` on every simulation step. Include simulator step/time, wall elapsed time, real-time factor, rejected progress jumps, and command-header-to-bridge-receipt transport age. Use the full inverse SE(2) origin transform for relative odom, not direct coordinate subtraction.

Add bridge parameters `benchmark_mode`, `ground_truth_odom_topic`, `command_timeout_s`, `publish_path`, `publish_markers`, and `publish_map`. Preserve all legacy defaults when `benchmark_mode=false`. In benchmark mode:

- capture the reset pose as the zero origin;
- publish relative SE(2) pose and twist on `/odom` with `header.frame_id="odom"` and `child_frame_id="base_link"`;
- publish absolute simulator pose only on `/vda_benchmark/ground_truth/odom` with `header.frame_id="map"`;
- broadcast `odom -> base_link`, not `map -> base_link`, on the control graph;
- disable path, markers, and repeated map publication by default;
- subscribe only to private `/drive_sim` and command zero when its age exceeds `0.20 s`;
- latch collision and immediately force the simulator command to zero.

Add `vda_rhp_msgs` as an `exec_depend`.

The bridge must continue to stop advancing a collided episode when `auto_reset_on_collision` is false; do not clear the latched status.

- [ ] **Step 4: Verify tests and existing bridge build**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/f1tenth_gym_ros_bridge \
python3 -m pytest src/slash_sim/f1tenth_gym_ros_bridge/test/test_experiment_status.py -q
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select vda_rhp_msgs f1tenth_gym_ros_bridge
```

Expected: all six simulation-state tests pass; the bridge builds without changing legacy launch defaults.

- [ ] **Step 5: Commit evaluation telemetry**

```bash
git add src/slash_sim/f1tenth_gym_ros_bridge
git commit -m "feat: publish deterministic gym experiment status"
```

### Task 5: Implement the Isolated Case Manifest and Process Runner

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/package.xml`
- Create: `src/slash_sim/vda_rhp_benchmark/setup.py`
- Create: `src/slash_sim/vda_rhp_benchmark/setup.cfg`
- Create: `src/slash_sim/vda_rhp_benchmark/resource/vda_rhp_benchmark`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/__init__.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/manifest.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/case_runner.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/campaign_runner.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/zero_command_node.py`
- Create: `src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_shadow.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_manifest.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_case_runner.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_campaign_runner.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_zero_command_node.py`
- Create: `scripts/run_vda_rhp_benchmark.sh`

**Interfaces:**
- Host CLI example: `scripts/run_vda_rhp_benchmark.sh --manifest src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_shadow.yaml --results-root results/vda_rhp --entrypoint vda_rhp_run_case`.
- Case artifacts: `manifest.yaml`, `commands.sh`, `params.yaml`, `graph.json`, `processes.json`, `events.jsonl`, `bag/`, `stdout.log`, `stderr.log`, `metrics.json`, `metrics.csv`, `verdict.md`.
- Runner output topics are private until relay: planner `/drive_vda_shadow`, bridge `/drive_sim`.

- [ ] **Step 1: Write RED validation tests**

```python
import pytest

from vda_rhp_benchmark.manifest import CaseManifest


def valid_manifest():
    return {
        "case_id": "spielberg_shadow",
        "run_id": "foundation_smoke",
        "method": "zero_command",
        "track": "spielberg",
        "seed": 1,
        "ros_domain_id": 140,
        "vehicle_ros_domain_id": 10,
        "ros_localhost_only": True,
        "duration_s": 30.0,
        "bridge_drive_topic": "/drive_sim",
        "planner_drive_topic": "/drive_vda_shadow",
        "auto_reset_on_collision": False,
        "relay_enabled": False,
        "topics": [
            "/scan", "/odom", "/drive_vda_shadow",
            "/f1tenth_gym/experiment_status",
            "/vda_benchmark/ground_truth/odom",
        ],
        "processes": [
            {
                "name": "bridge",
                "role": "simulator",
                "argv": ["ros2", "run", "f1tenth_gym_ros_bridge", "f1tenth_gym_bridge"],
                "startup_timeout_s": 15.0,
                "shutdown_timeout_s": 5.0,
                "required": True,
            },
            {
                "name": "controller",
                "role": "controller",
                "argv": ["ros2", "run", "vda_rhp_benchmark", "vda_rhp_zero_command"],
                "startup_timeout_s": 10.0,
                "shutdown_timeout_s": 5.0,
                "required": True,
            },
        ],
    }


def test_manifest_rejects_vehicle_domain_and_real_drive_topic():
    data = valid_manifest()
    data["ros_domain_id"] = data["vehicle_ros_domain_id"]
    data["planner_drive_topic"] = "/drive"
    with pytest.raises(ValueError):
        CaseManifest.from_dict(data)


def test_manifest_rejects_collision_auto_reset():
    data = valid_manifest()
    data["auto_reset_on_collision"] = True
    with pytest.raises(ValueError, match="auto_reset"):
        CaseManifest.from_dict(data)


def test_manifest_requires_localhost_isolation_and_bounded_processes():
    data = valid_manifest()
    data["ros_localhost_only"] = False
    data["processes"][0]["startup_timeout_s"] = 0.0
    with pytest.raises(ValueError):
        CaseManifest.from_dict(data)
```

- [ ] **Step 2: Run the RED tests**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_manifest.py \
  src/slash_sim/vda_rhp_benchmark/test/test_case_runner.py \
  src/slash_sim/vda_rhp_benchmark/test/test_campaign_runner.py \
  src/slash_sim/vda_rhp_benchmark/test/test_zero_command_node.py -q
```

Expected: FAIL because the modules do not exist.

- [ ] **Step 3: Implement strict manifest validation and process ownership**

`CaseManifest.from_dict` must reject domains outside `120..179`, `/drive` as either private endpoint, automatic collision reset, non-positive duration, and a topic list missing scan, odom, command, or experiment status.

Define immutable `ProcessSpec(name, role, argv, environment, startup_timeout_s, shutdown_timeout_s, required)`, where role is one of `simulator`, `controller`, `relay`, `evaluator`, or `infrastructure`. Reject an empty argv, duplicate name, unknown role, non-positive timeout, unapproved executable, `ros_localhost_only=false`, or `ros_domain_id == vehicle_ros_domain_id`. Export `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=1` to every child, append the ROS parameter `use_sim_time:=false` to ROS node commands, and verify both before launch.

`CaseRunner` must:

1. create `results/vda_rhp/{run_id}/{method}/{track}/seed_{seed:03d}/` and refuse to overwrite it;
2. write the fully resolved manifest, repository commit/dirty diff hash, host/kernel/Python package lock, F1TENTH gym module path/commit, track asset SHA256, CPU governor, and all ROS parameters before spawning processes;
3. start every child in a new process group with the case `ROS_DOMAIN_ID`;
4. register bridge, controller, recorder, relay, and monitor PIDs in `processes.json`, fail immediately on required-child early exit, and bound every startup/readiness wait by its manifest timeout;
5. stop only owned process groups with `SIGINT`, then `SIGTERM` at the process-specific timeout, then `SIGKILL` after two additional seconds;
6. refuse relay start until a supplied ready predicate and graph guard have both passed for five consecutive samples;
7. start recording before relay, stop immediately on collision, and finalize the recorder with `SIGINT`;
8. write every lifecycle transition to `events.jsonl`.

Register `vda_rhp_run_case = vda_rhp_benchmark.case_runner:main` in `setup.py`, install the `config` directory, and declare dependencies on `rclpy`, `vda_rhp_msgs`, `rosbag2_py`, `ackermann_msgs`, `nav_msgs`, and `sensor_msgs`.

Register `vda_rhp_run_campaign = vda_rhp_benchmark.campaign_runner:main`. It expands a pre-registered track/method/seed matrix into immutable CaseManifests, delegates each to `CaseRunner`, retains launch/collision/DNF failures in the result table, and refuses replacement or deletion of a registered row.

Register `vda_rhp_zero_command = vda_rhp_benchmark.zero_command_node:main`. It publishes a finite zero-speed `AckermannDriveStamped` at `20 Hz` on `/drive_vda_shadow`, uses no scan/odom/global input, and exists only to prove the foundation recorder/relay contract. Test its pure message factory and topic default.

The host wrapper must require `run_id`, `method`, `track`, `seed`, and domain; export `ROS_LOCALHOST_ONLY=1`; reject the recorded vehicle domain; record the host OS/kernel, Python package lock, F1TENTH gym module path/commit, track hashes, and workspace commit/diff hash; and stop only owned process groups. It must never use `pkill`, `killall`, or a shared process-name cleanup.

- [ ] **Step 4: Add the deterministic shadow manifest**

`spielberg_shadow.yaml` must set:

```yaml
case_id: spielberg_shadow
run_id: foundation_smoke
method: zero_command
track: spielberg
seed: 1
ros_domain_id: 140
vehicle_ros_domain_id: 10
ros_localhost_only: true
duration_s: 5.0
bridge_drive_topic: /drive_sim
planner_drive_topic: /drive_vda_shadow
auto_reset_on_collision: false
relay_enabled: false
map_base: /home/jetson/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map
centerline_csv: /home/jetson/SpaceRacing_win0711_hw/generated/spielberg/Spielberg_reftrack.csv
benchmark_mode: true
ground_truth_odom_topic: /vda_benchmark/ground_truth/odom
command_timeout_s: 0.20
publish_path: false
publish_markers: false
publish_map: false
topics:
  - /scan
  - /odom
  - /drive_vda_shadow
  - /f1tenth_gym/experiment_status
  - /vda_benchmark/ground_truth/odom
processes:
  - name: bridge
    role: simulator
    argv:
      - ros2
      - run
      - f1tenth_gym_ros_bridge
      - f1tenth_gym_bridge
      - --ros-args
      - -p
      - benchmark_mode:=true
      - -p
      - map_base:=/home/jetson/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map
      - -p
      - centerline_csv:=/home/jetson/SpaceRacing_win0711_hw/generated/spielberg/Spielberg_reftrack.csv
      - -p
      - drive_topic:=/drive_sim
      - -p
      - scan_topic:=/scan
      - -p
      - odom_topic:=/odom
      - -p
      - ground_truth_odom_topic:=/vda_benchmark/ground_truth/odom
      - -p
      - auto_reset_on_collision:=false
      - -p
      - command_timeout_s:=0.20
      - -p
      - publish_path:=false
      - -p
      - publish_markers:=false
      - -p
      - publish_map:=false
      - -p
      - use_sim_time:=false
    startup_timeout_s: 15.0
    shutdown_timeout_s: 5.0
    required: true
  - name: controller
    role: controller
    argv: [ros2, run, vda_rhp_benchmark, vda_rhp_zero_command,
           --ros-args, -p, output_topic:=/drive_vda_shadow,
           -p, use_sim_time:=false]
    startup_timeout_s: 10.0
    shutdown_timeout_s: 5.0
    required: true
```

- [ ] **Step 5: Run tests and build**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_manifest.py \
  src/slash_sim/vda_rhp_benchmark/test/test_case_runner.py \
  src/slash_sim/vda_rhp_benchmark/test/test_campaign_runner.py \
  src/slash_sim/vda_rhp_benchmark/test/test_zero_command_node.py -q
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select vda_rhp_msgs vda_rhp_benchmark
```

Expected: all runner tests pass and both packages build.

- [ ] **Step 6: Commit the isolated runner**

```bash
git add src/slash_sim/vda_rhp_benchmark scripts/run_vda_rhp_benchmark.sh
git commit -m "feat: add isolated VDA-RHP experiment runner"
```

### Task 6: Add Graph, Bag, Metrics, and Verdict Gates

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/graph_guard.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/bag_reader.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/metrics.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/map_clearance.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/verdict.py`
- Create: `src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/config/gates.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_graph_guard.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_metrics.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_map_clearance.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_verdict.py`
- Modify: `.gitignore`

**Interfaces:**
- `validate_controller_graph(process_roles, node_infos) -> GraphVerdict` checks every controller and relay node, not only the planner node.
- `read_bag(path, required_topics) -> BagEvidence` rejects missing metadata, counts, or duration.
- `compute_case_metrics(samples) -> CaseMetrics` uses simulator time for progress and steady wall time for deadlines.
- `evaluate_case(metrics, gates) -> Verdict` hard-fails collision, reset, missing topics, non-finite data, or graph violations.

- [ ] **Step 1: Write RED graph and evidence tests**

```python
import pytest

from vda_rhp_benchmark.graph_guard import validate_controller_graph
from vda_rhp_benchmark.map_clearance import MapClearanceEvaluator
from vda_rhp_benchmark.metrics import compute_case_metrics
from vda_rhp_benchmark.verdict import evaluate_case


def test_graph_guard_rejects_global_or_evaluation_subscriptions():
    with pytest.raises(ValueError, match="forbidden subscription"):
        validate_controller_graph(
            {"planner": "controller"},
            {"planner": {"subscriptions": [
                "/scan", "/odom", "/vda_benchmark/ground_truth/odom"
            ]}},
        )


def test_graph_guard_accepts_only_scan_odom_and_ros_internal_topics():
    verdict = validate_controller_graph(
        {"planner": "controller", "relay": "relay", "monitor": "evaluator"},
        {
            "planner": {"subscriptions": ["/scan", "/odom", "/parameter_events"]},
            "relay": {"subscriptions": ["/drive_vda_shadow"]},
            "monitor": {"subscriptions": ["/vda_benchmark/ground_truth/odom"]},
        },
    )
    assert verdict.accepted


def test_collision_or_reset_is_a_hard_failure():
    metrics = compute_case_metrics({
        "collision_count": [0, 1],
        "reset_count": [0, 0],
        "sim_time_s": [0.0, 1.0],
        "wall_elapsed_s": [0.0, 1.0],
    })
    verdict = evaluate_case(metrics, {"collision_count_max": 0, "reset_count_max": 0})
    assert not verdict.passed
    assert "collision_count" in verdict.failed_gates


def test_clearance_gate_uses_independent_truth_not_planner_self_report():
    evaluator = MapClearanceEvaluator(synthetic_map_with_wall_x(1.0),
                                      vehicle_length_m=0.50,
                                      vehicle_width_m=0.29)
    independent = evaluator.footprint_clearance(pose(x=0.50, y=0.0, yaw=0.0))
    metrics = compute_case_metrics({
        "planner_reported_clearance_m": [1.0],
        "independent_map_clearance_m": [independent],
        "independent_scan_clearance_m": [0.24],
    })
    assert metrics.minimum_clearance_m == min(independent, 0.24)
    assert metrics.minimum_clearance_m < 0.43
```

- [ ] **Step 2: Run RED and verify bag Python availability**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
python3 -c 'import rosbag2_py'
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_graph_guard.py \
  src/slash_sim/vda_rhp_benchmark/test/test_metrics.py \
  src/slash_sim/vda_rhp_benchmark/test/test_map_clearance.py \
  src/slash_sim/vda_rhp_benchmark/test/test_verdict.py -q
```

Expected: if `rosbag2_py` is absent, install the matching `ros-foxy-rosbag2-py` system package before continuing; pytest then fails because the benchmark modules do not exist.

- [ ] **Step 3: Implement the graph whitelist and bag integrity checks**

Inspect every node launched under a `controller` or `relay` ProcessSpec. Allow controller subscriptions only to `/scan`, `/odom`, method-private committed/debug topics, `/parameter_events`, and private parameter services; allow relay subscription only to the selected private command topic. Reject `/map`, `/tf`, `/tf_static`, `/clock`, any topic containing `ground_truth`, `centerline`, `raceline`, or simulator status, and any unknown data subscription. Evaluation nodes may subscribe to ground truth but must run under the separate `evaluator` role. Save roles and every inspected node edge to `graph.json` before relay.

Use `rosbag2_py.SequentialReader` to validate `metadata.yaml`, storage file existence, non-zero byte size, required topic type, per-topic message count, first/last timestamp, and duration. A directory alone is never valid evidence.

- [ ] **Step 4: Implement metric time bases and hard verdicts**

Build an occupancy distance field from the registered simulator map. For every ground-truth pose, transform the physical rectangular footprint into map coordinates, sample its perimeter/interior no coarser than the map resolution, and compute executed footprint-to-obstacle clearance. Independently compute current raw-scan endpoint clearance to the measured footprint/extrinsic. Define the simulation acceptance clearance as the minimum of map-truth and raw-scan values; keep planner-reported clearance only as a discrepancy diagnostic. A forged/high planner value must not affect verdict.

Use simulator time for lap/progress/speed statistics, ROS stamps for scan/odom transport age, and monotonic wall time for planner deadlines and real-time factor. Compute collision/reset counts, command finite violations, command maxima, candidate feasible rate, committed coverage, fallback/emergency rates, independently evaluated minimum clearance, maximum absolute curvature, maximum absolute curvature rate, tracking lateral/heading RMS, deadline miss rate, scan/odom age linear slope, and real-time factor.

`bag_topics.yaml` must define method-specific required topics. `rosbag_qos.yaml` must override `/scan` as best-effort, volatile, keep-last. The runner must execute logic equivalent to:

```bash
ros2 bag record \
  --qos-profile-overrides-path /home/jetson/slash_ws/install/vda_rhp_benchmark/share/vda_rhp_benchmark/config/rosbag_qos.yaml \
  -o results/vda_rhp/foundation_smoke/zero_command/spielberg/seed_001/bag \
  /scan /odom /drive_vda_shadow /f1tenth_gym/experiment_status \
  /vda_benchmark/ground_truth/odom
```

Finalize with `SIGINT`, wait for recorder exit, then run bag integrity checks before metrics. Render both machine-readable `metrics.json`/`metrics.csv` and human-readable `verdict.md`.

- [ ] **Step 5: Protect raw evidence from accidental commits**

Add only these patterns to `.gitignore`:

```gitignore
results/vda_rhp/**/bag/
results/vda_rhp/**/*.db3
results/vda_rhp/**/stdout.log
results/vda_rhp/**/stderr.log
```

Do not ignore manifests, parameters, graph JSON, metrics, or verdicts.

- [ ] **Step 6: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test -q
git add .gitignore src/slash_sim/vda_rhp_benchmark
git commit -m "feat: add auditable VDA-RHP benchmark gates"
```

### Task 7: Implement Phase-1 Mapless Comparison Baselines

**Files:**
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baselines/__init__.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baselines/follow_the_gap.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baselines/disparity_extender.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baselines/two_stage_local_map.py`
- Create: `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/baseline_node.py`
- Create: `src/slash_sim/vda_rhp_benchmark/config/baseline_params.yaml`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_follow_the_gap.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_disparity_extender.py`
- Create: `src/slash_sim/vda_rhp_benchmark/test/test_two_stage_local_map.py`
- Modify: `src/slash_sim/vda_rhp_benchmark/setup.py`

**Interfaces:**
- Each pure baseline exposes `plan(scan, speed_mps) -> BaselineCommand`.
- Method IDs are `follow_the_gap_2012`, `disparity_extender`, and `two_stage_local_map_2024_functional`.
- Every ROS adapter subscribes only to common `/scan` and relative `/odom`, and publishes to its private shadow command topic.

- [ ] **Step 1: Write RED behavior and graph tests**

```python
def test_follow_the_gap_selects_center_of_largest_safe_gap():
    command = FollowTheGap(config()).plan(scan_with_open_sector(-0.6, -0.2), 1.0)
    assert -0.6 < command.target_angle_rad < -0.2


def test_disparity_extender_rejects_gap_narrower_than_vehicle():
    scan = scan_with_narrow_gap(center_rad=0.0, width_m=0.20, distance_m=2.0)
    command = DisparityExtender(config(vehicle_width_m=0.29)).plan(scan, 1.0)
    assert abs(command.target_angle_rad) > 0.1 or command.speed_mps == 0.0


def test_two_stage_local_map_returns_safe_optimized_path():
    result = TwoStageLocalMap(config()).plan(two_wall_scan(), 1.0)
    assert len(result.centerline) >= 5
    assert len(result.optimized_path.samples) >= 5
    assert result.optimized_path.minimum_clearance_m >= 0.43
```

- [ ] **Step 2: Run RED**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest \
  src/slash_sim/vda_rhp_benchmark/test/test_follow_the_gap.py \
  src/slash_sim/vda_rhp_benchmark/test/test_disparity_extender.py \
  src/slash_sim/vda_rhp_benchmark/test/test_two_stage_local_map.py -q
```

Expected: FAIL because the baseline modules do not exist.

- [ ] **Step 3: Implement source-bounded functional baselines**

Implement these frozen functional contracts and link each to a locator row in `claim_source_matrix.csv`:

```text
FTG:
  sanitize common scan; mask a 0.30 m physical bubble around nearest obstacle;
  select largest contiguous positive-range gap; choose its maximum-range beam nearest gap center;
  convert target angle with the shared steering and speed gates.
Disparity Extender:
  detect adjacent range jumps >0.50 m; extend the nearer range over
  ceil(asin((vehicle_width+2*clearance)/(2*near_range))/angle_increment) beams;
  choose the maximum extended range nearest forward direction.
2024 Two-Stage functional:
  extract current-scan left/right boundaries only; infer one side from frozen width;
  form the local centerline; run the same bounded SLSQP quintic curvature refinement
  used by the functional reproduction, with no history/commit/C1/C2/C3.
```

Reuse immutable footprint and vehicle gates. Put every source-backed and tuned parameter in `baseline_params.yaml` with `source_locator` and `evidence_status`; never hide a value in code. Before closed-loop comparison, unit-test open straight, single-side visibility, hairpin, narrow gap, and non-finite scan fixtures.

Register `vda_rhp_baseline = vda_rhp_benchmark.baseline_node:main` and reject unknown method IDs. Add graph-contract tests proving no baseline subscribes to map, global TF, ground truth, centerline, or racerline.

- [ ] **Step 4: Run GREEN and commit**

```bash
cd /home/jetson/slash_ws
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_sim/vda_rhp_benchmark \
python3 -m pytest src/slash_sim/vda_rhp_benchmark/test -q
git add src/slash_sim/vda_rhp_benchmark
git commit -m "feat: add Phase-1 mapless comparison baselines"
```

### Task 8: Prove the Foundation Gate

**Files:**
- Create: `docs/research/vda_rhp_foundation_gate.md`

- [ ] **Step 1: Run all foundation tests and build from a clean shell**

```bash
cd /home/jetson/slash_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  vda_rhp_msgs vda_rhp_core vda_rhp_planner vda_rhp_benchmark \
  f1tenth_gym_ros_bridge
source install/setup.bash
PYTHONPATH=src/slash_navigation/vda_rhp_core:src/slash_navigation/vda_rhp_planner:src/slash_sim/vda_rhp_benchmark:src/slash_sim/f1tenth_gym_ros_bridge \
python3 -m pytest \
  src/slash_navigation/vda_rhp_msgs/test \
  src/slash_navigation/vda_rhp_core/test \
  src/slash_navigation/vda_rhp_planner/test \
  src/slash_sim/vda_rhp_benchmark/test \
  src/slash_sim/f1tenth_gym_ros_bridge/test -q
python3 -m pytest \
  src/slash_navigation/roboracer_china_2025/test/test_bag_inventory.py \
  src/slash_navigation/roboracer_china_2025/test/test_validation_metrics.py -q
ros2 interface show vda_rhp_msgs/msg/TemporalCorridor
ros2 interface show vda_rhp_msgs/msg/ExperimentStatus
```

Expected: build and tests pass; both interfaces are discoverable.

- [ ] **Step 2: Verify no baseline source changed**

```bash
git diff d44fd2594ce4f719d46ec0aca347c9a22866032e -- \
  src/slash_navigation/roboracer_china_2025/roboracer_china_2025/battle_fast2_node.py \
  src/slash_navigation/roboracer_china_2025/launch/battle_fast2.launch.py
```

Expected: no output.

- [ ] **Step 3: Record the gate evidence and commit**

Run the committed five-second foundation manifest:

```bash
scripts/run_vda_rhp_benchmark.sh \
  --manifest src/slash_sim/vda_rhp_benchmark/config/cases/spielberg_shadow.yaml \
  --results-root results/vda_rhp \
  --entrypoint vda_rhp_run_case
```

Require relative `/odom` in frame `odom`, evaluation-only ground truth in `map`, no reset, a finalized bag with required topic counts, `graph.json`, `metrics.json`, `metrics.csv`, and `verdict.md`. Write exact commands, commit, package versions, asset hashes, test counts, real-time factor, and whether the 2025 novelty gate is open or closed into `vda_rhp_foundation_gate.md`.

```bash
git add docs/research/vda_rhp_foundation_gate.md
git commit -m "docs: record VDA-RHP foundation gate"
```

## Exit Criteria

- The evidence matrix explicitly distinguishes public confirmation, full-text confirmation, and provisional claims.
- All four new packages build under ROS 2 Foxy and Python 3.8, and the core AST guard proves it imports no ROS package.
- Message fields cover every metric required by the approved design.
- The case runner cannot publish directly to `/drive`, cannot use a non-isolated domain, and cannot enable collision reset.
- The gym bridge separates zero-origin control odom from global evaluation truth, publishes collision/reset/progress/lap and both time bases, and zeros stale commands.
- The planner graph guard rejects map, TF, ground-truth, centerline, racerline, and simulator-status subscriptions.
- The five-second bag passes metadata, topic-count, duration, metrics, and verdict integrity gates.
- The existing 16 legacy bag/validation tests pass after exact-tool restoration.
- FTG, Disparity Extender, and the 2024 Two-Stage Local Map functional baseline exist as separately identified, graph-isolated adapters before the 2025 baseline is implemented.
- Existing Battle Fast2 and global-mincurv files are byte-for-byte unchanged from `d44fd259`.
