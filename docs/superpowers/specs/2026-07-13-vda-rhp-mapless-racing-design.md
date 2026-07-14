# VDA-RHP Localization-Free High-Speed Racing Design

## Status

- Design date: 2026-07-13
- Research direction: approved
- Implementation status: not started
- Baseline: 2025 Receding Horizon Smooth Trajectory Generation and Tracking for Autonomous Mapless Racing
- Proposed method: Visibility- and Deadline-Aware Receding-Horizon Planner (`VDA-RHP`)

## Goal

在不使用全局地图、`map -> odom`、全局赛车线或全局位姿的条件下，利用 MID360 LaserScan 和短期 odom 构建时序局部赛道走廊，在 Jetson 的硬实时计算预算内生成尽可能高性能的滚动局部轨迹，并依据可信可见距离、端到端延迟、轨迹曲率和实车制动能力联合决定最高可行速度。

研究目标不是重新发明 Follow-the-Gap，也不是简单复现“局部地图 + 最小曲率 + MPC”，而是回答以下问题：

> 在未知赛道、有限可见域、短期里程计误差和嵌入式计算延迟共同存在时，如何最大化赛车前向进度，同时保证轨迹在可信感知范围内可执行，并满足规划截止时间？

## Evidence Boundary

本设计依据以下公开资料：

1. Sezer and Gokasan, “A novel obstacle avoidance algorithm: Follow the Gap Method,” 2012.
   - https://www.sciencedirect.com/science/article/pii/S0921889012000838
2. Evans et al., “High-performance Racing on Unmapped Tracks using Local Maps,” IV 2024.
   - https://arxiv.org/abs/2401.17732
   - https://f1tenth.github.io/publications/Local_Maps.pdf
3. Kusuma and Kim, “Receding Horizon Smooth Trajectory Generation and Tracking for Autonomous Mapless Racing,” 2025.
   - https://link.springer.com/article/10.1007/s12555-025-0581-9
   - https://sites.google.com/view/recedinghorizonplanner
4. Numerow et al., “Inherently robust suboptimal MPC for autonomous racing with anytime feasible SQP,” 2024.
   - https://arxiv.org/abs/2401.02194
5. Piccinini et al., “Computationally Efficient Minimum-Time Motion Primitives for Vehicle Trajectory Planning,” 2024.
   - https://doi.org/10.1109/OJITS.2024.3476540

2025 论文的 13 页全文已于 2026-07-14 完成审阅，本地 PDF SHA256 为
`73c942e1d5b1ea2e89389113010988903164781dfda1dad2eebeb0c88bc3e51d`。证据门已打开，但只允许实施，不构成普遍新颖性结论。复现标签固定为：

> Full-text-informed functional reproduction of Kusuma & Kim (2025), independently implemented; original source code and complete parameterization were unavailable. Not an exact reproduction.

全文确认了当前帧 local-map 几何、cubic-spline normal-offset 最小曲率 QP 与前后向速度剖面、原点插入/负 x 段删除/按点数调宽、committed reference 的 odom 变换与再生阈值、以及 `N=5`/`T=0.125 s` 的 NMPC。源码、supplement 和完整参数化状态只能记录为 `NOT_FOUND_AFTER_DOCUMENTED_SEARCH`，不得改写成绝对不存在。C1/C2/C3 与 2025 全文均为 `NO_MATERIAL_OVERLAP_WITH_2025_FULL_TEXT`，但它们在更广文献中的新颖性仍是明确的暂定项。

## Related-Work Boundary

### Follow-the-Gap

Follow-the-Gap 使用当前传感器视野选择可通行 gap 和运动方向，优点是低计算量和无地图运行。它不提供完整局部轨迹、赛车速度剖面、历史轨迹维护或端到端实时可行性建模。

因此，以下内容不足以构成本文创新：

- 最大 gap 选择；
- disparity extension；
- 根据正前方距离简单分段限速；
- 对目标角做低通滤波；
- 增加固定 TTC 急停阈值。

### 2024 Local Maps

2024 方法从当前 2D LiDAR 提取左右边界、中心线和赛道宽度；只有一侧边界可见时，基于恒定宽度和平行边界假设推算另一侧。局部地图长度均值约 11 m，实际范围约 2.57–25.96 m。

该方法已经验证：

- 局部地图可以作为最小曲率两阶段规划或 MPCC 的输入；
- 局部优化比 Follow-the-Gap 圈时更快；
- 局部规划比全局规划平均慢约 3.28%；
- 性能差异主要来自弯道可见前视不足；
- MPCC 在论文的 25 Hz / 40 ms 预算下未达到实时要求。

因此，以下内容不足以构成本文创新：

- 单帧边界提取；
- 当前帧中心线和宽度计算；
- 单帧局部最小曲率；
- 局部地图上的 Pure Pursuit 或 MPCC；
- 证明局部优化快于 Follow-the-Gap。

### 2025 Receding-Horizon Baseline

2025 全文确认以下基线边界：

- 只从当前 LaserScan 生成 local centerline 和左右宽度，不用 odom 融合历史边界；
- 对 cubic-spline centerline 沿法向做开轨最小曲率 QP，随后执行前/后向速度剖面；
- 在优化前插入车辆原点、移除负 x 段，并依 local-map 点数和外侧边界调整宽度；
- 只对 committed reference trajectory 连续做 odom SE(2) 变换；当归一化轨迹进度达到 `0.325` 或自上次再生后位移达到 `2.5 m` 时重新生成，而不是固定 lookahead 生命周期；
- 论文 NMPC 使用按点数切换的对角 Q/R、`N=5`、`T=0.125 s` 和 CasADi/IPOPT；工程功能复现使用已安装的 persistent OSQP LTV 替代，求解器差异明确阻止 exact reproduction 声称；
- 在 Gazebo Ackermann 仿真中使用 LiDAR、IMU、轮速编码器和 Kalman Filter odom；
- 与 Disparity Extender 和 Two-Stage Local Map 比较；
- 在 Mco、Aut 两条仿真赛道各运行六圈；
- 在 Jetson Orin NX、Hokuyo LiDAR、VESC encoder 和 IMU 实车平台验证；
- 实车 gmcl 全局定位用于记录评估轨迹，而不是公开资料所述的控制输入。

因此，以下内容只作为基线复现，不作为 VDA-RHP 主贡献：

- 用短期 odom 将 committed reference 剩余段变换到当前车体坐标系；
- 维护滚动最小曲率参考轨迹；
- 使用 MPC 跟踪局部参考；
- 证明跨帧局部轨迹改善弯道速度。

### Anytime and Efficient Planning

Anytime feasible SQP、提前终止 MPC 和高效最短时间运动基元已有独立研究。VDA-RHP 不把“求解器可提前停止”或“使用运动基元”单独声明为创新。

VDA-RHP 的区别必须是：

> 使用可信可见域、制动需求、消息年龄和实际计算延迟，在线决定计算预算应投入到当前帧走廊验证、bounded normal-offset QP solve、可选 OSQP polish/重采样，还是完整的前后向速度剖面 pass。

## Definitions

### Localization-Free

本文中的“无定位”严格定义为：

- 不使用全局地图；
- 不使用 `map -> odom`；
- 不使用全局赛车线；
- 不依赖车辆在赛道中的绝对位置；
- 不执行回环检测或全局重定位。

允许使用短期 odom，但仅用于：

- 相邻 LaserScan 间的相对位姿变换；
- 历史局部走廊变换；
- committed trajectory 剩余段变换；
- 控制执行延迟期间的状态预测。

短期 odom 状态不得作为赛道全局进度或全局参考索引。

### Trusted Corridor

可信局部走廊由左右边界及其置信度组成：

```text
CorridorPoint:
  position_base_link
  side: left | right
  source: current_scan | transformed_history | inferred_boundary
  observation_age_s
  odom_accumulated_distance_m
  scan_support_count
  confidence
```

`trusted_horizon_m` 是满足最低置信度、最小宽度、连续边界支持和车辆 footprint 条件的最长前向走廊长度，不等于 LaserScan 最大距离，也不等于未经验证的历史轨迹长度。

### End-to-End Delay

端到端延迟定义为：

```text
tau_e2e =
  scan acquisition age
  + ground segmentation delay
  + PointCloud-to-LaserScan delay
  + ROS transport/queue delay
  + corridor extraction time
  + trajectory planning time
  + controller time
  + command transport delay
  + actuator response delay
```

规划器必须记录而不是猜测 `tau_e2e` 的 P50、P95 和 P99。

## Research Hypotheses

### H1: Performance

在相同安全边界和车辆限制下，以 C2 为主要性能贡献的 VDA-RHP，相比使用 `0.325` 进度/`2.5 m` 位移再生生命周期的 2025 RHP 全文知情功能基线，获得更高的稳定平均速度、更高的弯道入口速度和更低的圈时。

### H2: Real-Time Behavior

VDA-RHP 在 Jetson 上将规划 P99 控制在配置的硬截止时间内，并在 CPU 负载、扫描频率和局部走廊复杂度变化时保持低 deadline miss rate。

### H3: Graceful Degradation

在 scan 丢帧、处理延迟增加、短期 odom 漂移或单侧边界不可见时，VDA-RHP 根据可信前视主动降速或退化，不依赖碰撞后 reset 保持完成率。

## Proposed Contributions

实施顺序以最快验证高价值假设为准：先实现只足以产生可审计 provenance 和 `trusted_horizon_m` 的最小 C1 支撑；紧接着实现主要性能贡献 C2 并与冻结基线对比；只有基线和 C2 门均通过后才启动 C3。这一顺序不将 C1 或 C3 声称为已证明新颖。

### C1: Confidence-Aware Temporal Corridor

C1 的第一个里程碑是 C2 的最小可用依赖：对当前/历史/推断边界保留来源，并在第一个低可信、不连续、冲突或 footprint 不可行站点处截断 trusted horizon。更复杂的历史衰减消融属于后续 C1 完整实验，不得阻塞 C2 的早期因果评估。

将当前观测边界、odom 变换的历史边界和单边推断边界统一到当前 `base_link` 坐标系，并根据来源、年龄、变换距离和扫描支持计算置信度。

置信度必须满足以下原则：

- 当前帧直接观测权重大于历史边界；
- 历史边界随时间和累计 odom 距离衰减；
- 推断边界权重低于真实观测边界；
- 新观测与历史冲突时以新观测为主，并缩短可信前视；
- 无法建立连续走廊时不得使用历史轨迹维持高速。

第一版采用确定性置信度模型：

\[
c_i = c_{source}
      \exp(-\lambda_t \Delta t_i)
      \exp(-\lambda_d \Delta s_i)
      c_{support}
\]

后续实验可比较确定性衰减与协方差传播，但概率建模不是第一版的必要条件。

### C2: Visibility-Latency-Speed Coupling (Primary Performance Contribution)

车辆在可信走廊终点前必须具备停车或进入低风险状态的能力：

\[
d_{required}(v) =
v\tau_{e2e}
+ \frac{v^2}{2a_{brake}}
+ d_{tracking}
+ d_{footprint}
+ d_{uncertainty}
\]

硬约束为：

\[
d_{required}(v) \le L_{trusted}
\]

曲率速度约束为：

\[
v^2 |\kappa| \le a_{y,max}
\]

最终速度上限取以下约束的最小值：

```text
visibility/braking speed limit
curvature/lateral-acceleration limit
trajectory remaining-length limit
front TTC limit
steering-rate limit
hardware speed limit
```

端到端延迟增加时，可见域速度上限必须自动降低；不得仅提高 timeout 掩盖队列积压。

C2 还拥有唯一的 ROS-free actuation-time state prediction primitive。Full method 不接受“最新但较旧”的无 stamp `VehicleState`。它把 scan acquisition、odom state 和 tracker invocation 表示为携带同一 boot-scoped monotonic-basis ID 的 `MonotonicTimePoint`，先由包围 invocation 的两个 `TimedVehicleState` 做最短角插值；若没有右侧样本，只允许从左侧最新样本按实测速度/yaw rate 做最多 `0.020 s` 的有界短时前推。两条路径都必须产出 stamp 精确等于 tracker invocation 的 `AlignedVehicleState`；更旧 latest state、缺少左样本、mixed-clock/basis 或非单调样本均 fail closed。`ActuationStateInput` 绑定该 stamped state、scan acquisition time 和 tracker invocation time，并把 `acquisition_to_state_s` 定义为只读差值 `tracker_invocation - acquisition`，不得由调用方另传。Typed input 保留由校准/滚动实测得到的完整 `tau_e2e` 供审计，严格要求 `0 <= acquisition_to_state_s <= tau_e2e`，predictor 只传播 `remaining_delay_s = tau_e2e - acquisition_to_state_s`，从而不会重复计算 acquisition-to-state 时间。零 remaining delay 必须原样返回完整 aligned `VehicleState`；非零 remaining delay 才在车辆加速度、转向角和转向速率约束内传播 `(x,y,psi,v,delta,yaw_rate)`。Typed predicted state 只交给 full-method tracker。2025 baseline 的 `PaperLtvTracker.track(state, reference, now_s)` 签名和当前状态输入保持不变；baseline 不导入、不调用该 primitive。

### C3: Deadline-Aware Compute Allocation

C3 是次序贡献；它必须在冻结 2025 功能基线与单独 C2 门均通过后实施，以避免将速度耦合收益和计算分配收益混在同一次实验中。

规划器采用分层、始终可返回可行解的计算流程：

```text
Tier 0: validate transformed committed trajectory
Tier 1: generate one conservative safe seed
Tier 2: solve the bounded normal-offset minimum-curvature QP
Tier 3: optionally polish/resample the complete QP reference
Tier 4: run additional complete forward/backward speed-profile passes while budget remains
```

分层流程不以“Anytime”本身作为创新。研究点在于预算分配策略：

```text
if trusted horizon is short:
    spend budget on boundary validation and braking feasibility
elif corridor curvature/width variance is high:
    spend budget on the bounded QP solve and optional OSQP polish/resampling
elif corridor is long and simple:
    skip optional QP polish and spend budget on complete speed-profile passes
```

每帧预算为：

\[
T_{budget} = \beta T_{scan}, \quad 0 < \beta < 1
\]

其中 `beta` 预留控制、发布和调度余量。每个 tier 必须在进入前检查剩余预算，禁止处理已过期 scan。

## System Architecture

```text
MID360 PointCloud + IMU
        |
linefit_ground_segmentation
        |
pointcloud_to_laserscan
        |
        +-----------------------------+
        |                             |
   latest LaserScan              short-term odom
        |                             |
        +------ Time/Health Gate -----+
                       |
             TemporalCorridorBuilder
                       |
       trusted corridor + confidence + horizon
                       |
             VDA-RHP Trajectory Planner
                       |
         committed trajectory + speed profile
                       |
              Delay-Aware MPC Tracker
                       |
             Reactive Safety Supervisor
                       |
                    /drive
```

## Component Boundaries

### `TemporalCorridorBuilder`

Responsibilities:

- consume only the newest scan and synchronized short-term odom;
- extract left/right boundary hypotheses;
- transform recent history into current `base_link`;
- fuse current, historical and inferred boundary segments;
- output corridor points, widths, confidence and `trusted_horizon_m`;
- report whether both, one or neither boundary is directly observed.

Non-responsibilities:

- no global map;
- no lap progress;
- no trajectory selection;
- no speed command.

### `VdaRhpPlannerCore`

Responsibilities:

- validate the transformed committed trajectory against the newest corridor and scan;
- build a conservative seed trajectory;
- solve the bounded normal-offset reference QP and optionally polish/resample only a complete feasible result;
- enforce boundary, footprint, curvature, curvature-rate and non-forward-progress constraints;
- compute a speed profile subject to visibility and vehicle constraints;
- enforce a per-frame compute deadline;
- return explicit planner mode and failure reason.

The core must be independent from ROS messages for unit and offline replay testing.

### `ActuationTimeStatePredictor` and Full-Method Tracker Wiring

Responsibilities:

- accept only a stamped `AlignedVehicleState` whose boot-scoped monotonic time point exactly equals tracker invocation, produced by two-point interpolation or at most `0.020 s` of bounded short forward propagation;
- bind scan acquisition and tracker invocation as same-basis `MonotonicTimePoint` values, derive rather than separately accept `acquisition_to_state_s`, reject older latest or mixed-clock input, and retain finite full E2E delay for audit;
- validate `0 <= acquisition_to_state_s <= measured_e2e_delay_s`, propagate only their remaining-delay difference under the canonical vehicle limits, and return the complete aligned state when that difference is zero;
- pass that predicted state only from the full-method adapter into the otherwise unchanged paper-shaped tracker;
- reject non-finite or out-of-bound speed/steering commands, while bounding measured acceleration and propagated steering rate under the vehicle contract;
- embed tracking error and solver timing in the canonical typed planner/profiling result before constructing the evidence envelope.

The 2025 baseline continues to call the frozen paper-shaped tracker with current state and no delay argument. A simpler geometric tracker may exist only as a baseline or degraded fallback.

### `PlannerEvidenceFrame` and ROS Conversion Boundary

The ROS-free immutable `PlannerResult` owns planner/tracker outputs, an exhaustive `PlannerDebugEvidence`, and the core `PlannerProfiling`, including allocated corridor-history time, allocated/completed QP-polish iterations, and allocated/completed complete forward/backward speed-profile passes. `PlannerDebugEvidence` carries every payload field of `PlannerDebug`, including trusted-horizon validity, TTC and every named speed gate, selected command, tracking errors, history/switch counters, every limit-violation counter, and `selected_reference_source`. The latter distinguishes at least `TIER4_QP_NEW`, `COMMITTED_REUSE`, `TIER1_SAFE_SEED`, `DEADLINE_FALLBACK_COMMIT`, baseline current/reused reference, and `NONE`. After tracking, each ROS adapter constructs exactly one immutable `PlannerEvidenceFrame` containing that final `PlannerResult` plus every adapter-owned acquisition/odom stamp, age, full/predicted/remaining delay, calibrated command-transport/actuator component, deadline, dropped/invalid-input count, and queue-depth field. `message_conversions.py` accepts only this typed envelope and copies the complete Debug and Profiling field sets; it may not reconstruct a field. Loose dictionaries, callback accumulators, bare `PlannerResult` conversion, and any other side channel are forbidden. The baseline may publish observed evidence through the same envelope but keeps remaining propagated delay zero and never consumes delay in control.

### `ReactiveSafetySupervisor`

States:

```text
NORMAL
VISIBILITY_LIMITED
ODOM_DEGRADED
DEADLINE_FALLBACK
NO_FEASIBLE_TRAJECTORY
EMERGENCY_BRAKE
```

Rules:

- `NORMAL`: execute VDA-RHP committed trajectory.
- `VISIBILITY_LIMITED`: keep valid trajectory but enforce visibility/braking speed cap.
- `ODOM_DEGRADED`: stop temporal fusion and use current-scan-only seed at reduced speed.
- `DEADLINE_FALLBACK`: use the last revalidated feasible command or safe seed; never publish a partial invalid result.
- `NO_FEASIBLE_TRAJECTORY`: command controlled braking.
- `EMERGENCY_BRAKE`: publish zero speed and finite bounded steering.

## Temporal Corridor Lifecycle

Each stored boundary segment has a short time-to-live. On every scan:

1. Calculate relative motion from the last accepted odom sample.
2. Reject non-finite, stale or discontinuous odom deltas.
3. Transform historical segments into current `base_link`.
4. Remove points behind the vehicle or outside range/FOV limits.
5. Extract current boundary observations.
6. Associate current and historical segments with bounded distance and heading gates.
7. Prefer current observations in overlapping regions.
8. Retain unmatched history only while its confidence remains above threshold.
9. Infer a missing boundary only from trusted local width/normal information.
10. Compute the longest continuous corridor satisfying width and confidence constraints.

No history may survive indefinitely. Restarting the node must not require a saved map or pose.

## Trajectory Representation

The local corridor centre line is parameterized by arc length `s`, normal `n(s)` and left/right widths. The optimized reference is represented by a lateral offset function:

\[
p(s) = c(s) + \alpha(s)n(s)
\]

基线表示与全文保持同形：对 cubic-spline centerline 沿法向使用结点偏移向量，通过独立实现的开轨最小曲率 QP 求解。VDA-RHP 沿用这一安全可比的单一 QP 轨迹簇，只让 C2 改变可信视域/延迟/制动速度包络，并在后续 C3 中调度完整的安全 QP、可选 OSQP polish/重采样和前后向速度剖面。不使用五次轨迹采样或横向/航向离散搜索，也不在运行时引入 `quadprog`、CasADi、CVXPY 或 LGPL `trajectory_planning_helpers`。

The trajectory objective is:

\[
J =
w_{\kappa}\int \kappa(s)^2 ds
+ w_{\dot{\kappa}}\int \left(\frac{d\kappa}{ds}\right)^2 ds
+ w_l L
+ w_{switch}J_{switch}
- w_p J_{progress}
- w_v J_{speed}
\]

Subject to:

- corridor and footprint clearance;
- current LaserScan collision checks;
- steering and curvature limits;
- curvature-rate and lateral-acceleration limits;
- non-reversing local progress;
- trusted-horizon braking constraint;
- planning deadline.

The objective weights are experiment parameters, while safety and hardware limits are immutable gates.

## Compute Allocation Policy

The first implementation uses a deterministic policy rather than a learned allocator.

Inputs:

```text
trusted_horizon_m
corridor_curvature_p95
corridor_width_variance
boundary_confidence_min
vehicle_speed_mps
previous_planner_p95_ms
current_frame_elapsed_ms
committed_remaining_length_m
```

Outputs:

```text
planning_horizon_m
reference_ds_m
qp_solve_budget_ms
qp_polish_iterations
speed_profile_passes
corridor_validation_budget_ms
control_publish_reserve_ms
```

The allocator must preserve a minimum safe configuration and must never reduce safety thresholds, vehicle footprint size or collision-check resolution below validated minima.

## ROS Contract

默认 ROS contract 固定为：

| Input topic | Type | Purpose |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | current free-space observation |
| `/odom` | `nav_msgs/Odometry` | short-term relative transformation and delay prediction |

| Output topic | Type | Purpose |
| --- | --- | --- |
| `/drive_vda_shadow` | `ackermann_msgs/AckermannDriveStamped` | default bounded shadow command; production explicitly remaps to `/drive` |
| `/vda_rhp/committed_trajectory` | `nav_msgs/Path` | selected rolling local path |
| `/vda_rhp/planner_debug` | `vda_rhp_msgs/PlannerDebug` | mode, QP/reference feasibility, confidence, speed limits and failure reasons |
| `/vda_rhp/planner_profiling` | `vda_rhp_msgs/PlannerProfiling` | QP solve/polish, speed-profile passes, per-tier timing, deadline and message-age evidence |
| `/vda_rhp/temporal_corridor` | `vda_rhp_msgs/TemporalCorridor` | full-VDA-only left/right boundary, confidence, source and trusted horizon |

`vda_rhp_msgs` 是独立 interface package，避免使用无字段语义的 `Float32MultiArray` 作为论文证据接口。基线 evidence-output profile 精确固定为 `/vda_rhp/planner_debug`、`/vda_rhp/planner_profiling`、`/vda_rhp/committed_trajectory`；full VDA profile 精确固定为这三项再加 `/vda_rhp/temporal_corridor`。这四个 topic 全是只读证据输出，不得作为控制器的 privileged input。所有 input/output topic 仍支持 launch 参数和 ROS remap，但以上名称是测试和文档使用的默认值。

Production `/drive` publication must be disabled by default until shadow tests pass. The new planner must support output remapping without source changes.

## Node and Repository Structure

The proposed method should not be implemented directly inside the already large `battle_fast2_node.py`.

Recommended structure:

```text
reactive_anytime_planner_node.py      ROS adapter and parameter validation
vehicle_contract.py                   sole canonical core geometry/dynamics type
temporal_corridor.py                  scan/odom fusion and trusted horizon
vda_rhp_core.py                       pure planning core
visibility_speed_envelope.py          delay/braking/curvature speed limits
state_time_alignment.py               same-monotonic-basis tracker-invocation state alignment
actuation_state_prediction.py         C2-only ROS-free measured-delay state propagation
full_method_tracking.py               C2-only typed predictor-to-tracker adapter
deadline_allocator.py                 compute-budget policy
delay_estimator.py                    proposed-method C2 delay measurement/prediction
paper_ltv_tracker.py                  baseline-shaped persistent OSQP tracking
reactive_safety_supervisor.py         degradation state machine
```

The canonical `VehicleContract` type lives only at `src/slash_navigation/vda_rhp_core/vda_rhp_core/vehicle_contract.py`. The ROS bridge, planner adapter, and benchmark import that exact core type; none defines a local copy or a second contract dataclass.

`battle_fast2` and R2-Gap-Lite remain unchanged as baselines. The previously validated global-raceline mincurv mode remains an upper-bound/reference method and is not silently reused by VDA-RHP.

## Baselines

The evaluation must include:

1. Follow-the-Gap.
2. Disparity Extender.
3. Current `battle_fast2` / R2-Gap-Lite.
4. 2024 Two-Stage Local Map functional reproduction.
5. 2025 RHP functional reproduction.
6. VDA-RHP proposed method.
7. Global minimum-curvature planner with perfect localization as a non-mapless performance upper bound.

The 2025 comparator must use the exact full-text-informed reproduction label recorded in `innovation_boundary.md`. Missing original source code, complete parameterization, exact MCO/AUT assets, and the OSQP-for-CasADi/IPOPT solver substitution permanently forbid an exact-reproduction label unless a later evidence review resolves every difference.

## Ablation Study

Required ablations:

- no temporal history;
- history without confidence decay;
- fixed planning horizon;
- no end-to-end delay term in the speed envelope;
- fixed QP solve/polish budget and fixed speed-profile pass count;
- no latency-compensated tracking initial state;
- no committed trajectory reuse;
- VDA-RHP full method.

Each ablation uses identical vehicle geometry, safety thresholds, scan data and hardware limits.

## Evaluation Scenarios

### Simulation

- at least three geometrically distinct unseen tracks;
- hairpins, S-curves, long straights and variable-width corridors;
- sensor noise and range dropout;
- delayed scan and odom messages;
- CPU background load levels;
- scan rates of 5, 10 and available hardware-native rates;
- repeated randomized starting poses;
- no collision reset counted as continuous success.

### Hardware-in-the-Loop

- isolated simulation ROS domain;
- same Jetson compute platform as the vehicle;
- real planner and controller rates;
- profiling with and without RViz/recording load;
- command output initially shadowed.

### Real Vehicle

- vehicle raised: steering direction, speed clamp, watchdog and zero-command shutdown;
- low-speed unknown corridor: current-scan-only and temporal modes;
- progressive speed increase only after every previous gate passes;
- at least two track geometries not used for tuning;
- collision or operator intervention invalidates that trial.

## Metrics

### Performance

- lap time where external ground truth is available for evaluation only;
- stable odom speed P50/P90/P99;
- progress rate;
- corner entry/apex/exit speed;
- average and minimum speed;
- completion rate.

### Safety

- collisions and resets;
- minimum footprint clearance;
- minimum TTC;
- emergency braking rate;
- no-feasible-trajectory rate;
- trusted-horizon constraint violations;
- steering and curvature limit violations.

### Planning Quality

- reference-QP attempted/feasible rate and valid-reference coverage;
- QP solve/polish iterations and forward/backward speed-profile pass counts;
- committed trajectory coverage;
- trajectory switch rate;
- lateral and heading tracking error;
- curvature and curvature-rate statistics;
- historical corridor conflict/rejection rate.

### Real-Time Behavior

- perception, corridor, planning, tracking and total P50/P95/P99;
- deadline miss rate;
- scan and odom transport age and age slope;
- callback backlog;
- utility per compute millisecond;
- speed degradation versus injected CPU load.

## Primary Success Criteria

最终验收阈值固定为：

- final accepted trials have zero collision and zero automatic reset;
- no NaN/Inf command and no command above visibility/braking, curvature or hardware limits;
- minimum footprint clearance is at least `0.43 m` for the current vehicle geometry;
- reference-QP feasible rate is at least `80%`, valid-reference coverage is at least `95%`, and committed trajectory coverage is at least `95%`;
- planner fallback rate is at most `5%` and emergency-brake rate is at most `2%`;
- tracking lateral RMS is at most `0.08 m` in trials with evaluation ground truth;
- planner P99 is below the configured frame deadline and deadline miss rate is below `1%`;
- scan/odom transport-age slope magnitude is below `0.01 s/s` with no sustained callback backlog;
- simulation completion rate is at least `95%` over at least 30 randomized trials on at least three unseen tracks;
- real-vehicle final evidence contains at least ten collision-free laps across at least two geometrically distinct tracks;
- compared with the 2025 functional baseline under identical safety gates, VDA-RHP improves mean progress rate or mean lap time by at least `5%`, with a bootstrap 95% confidence interval that excludes zero;
- reducing trusted horizon or increasing measured delay produces monotonic non-increasing visibility speed limits;
- removing each proposed contribution causes a statistically or operationally measurable degradation in its corresponding ablation.

## Thesis Structure

1. Introduction and research problem.
2. Follow-the-Gap, local-map racing, receding-horizon racing and real-time planning literature.
3. 2025 RHP functional baseline reproduction.
4. Confidence-aware temporal local corridor.
5. Visibility-latency-speed coupled trajectory planning.
6. Deadline-aware compute allocation and delay-aware tracking.
7. Simulation, Jetson profiling and hardware experiments.
8. Conclusions, limitations and future work.

## Implementation Phases

### Phase 0: Evidence Completion

- completed on 2026-07-14 with the 13-page artifact hash recorded in `sources.yaml`;
- source/supplement search recorded as `NOT_FOUND_AFTER_DOCUMENTED_SEARCH`;
- claim-to-source matrix and upstream reuse/license boundary frozen;
- implementation gate open while broader-literature novelty remains provisional.

### Phase 1: Baseline Harness

- preserve current Battle Fast2 and global mincurv baselines;
- create isolated simulation runner, bag and metrics gates for mapless methods;
- reproduce Disparity Extender and 2024 Two-Stage behavior.

### Phase 2: 2025 Functional Baseline

- implement local corridor extraction;
- implement clean-room normal-offset minimum-curvature QP and forward/backward speed profile;
- transform only the committed reference with odom and regenerate at progress `0.325` or displacement `2.5 m`;
- implement the paper-shaped `N=5`, `T=0.125 s` tracker with a documented persistent-OSQP LTV substitution;
- report MCO/AUT direction/trend and sensitivity evidence without claiming exactness from unavailable assets or parameters.

### Phase 3: VDA-RHP Core

- add the minimum C1 provenance/trusted-horizon support required by C2;
- implement and gate the primary C2 visibility-latency speed envelope;
- complete optional C1 history-confidence ablations after the C2 path is measurable;
- add C3 compute allocation tiers and profiling only after baseline/C2 gates pass;
- add degradation state machine.

### Phase 4: Evaluation

- parameter freeze;
- multi-track simulation;
- stress and ablation tests;
- shadow, raised-wheel and low-speed real tests;
- final evidence package.

## Non-Goals

- no global SLAM/localization pipeline;
- no global map fusion or loop closure;
- no multi-agent overtaking in the primary thesis scope;
- no end-to-end reinforcement learning in the primary method;
- no claim of formal probabilistic safety without a complete proof and validated assumptions;
- no safety-threshold relaxation to obtain faster laps;
- no reuse of global racerline while claiming mapless operation.

## Risks and Mitigations

### 2025 Baseline Overlap

Risk: the reviewed 2025 full text does not materially overlap C1/C2/C3, but broader literature may contain equivalent confidence, visibility-delay-braking, or compute-allocation mechanisms.

Mitigation: keep all novelty language provisional, retain exact source/locator exclusions in the claim matrix, and update the boundary before publication if a broader search finds material overlap.

### Local Boundary Ambiguity

Risk: MID360-derived LaserScan can include ground-removal artifacts, openings and non-track objects.

Mitigation: report confidence and support, retain current observations over history, shorten trusted horizon on conflict, and keep scan-level footprint checking independent from the corridor model.

### Odom Drift

Risk: short-term odom error can make historical corridors and trajectories unsafe.

Mitigation: short TTL, distance-based confidence decay, new-scan revalidation, odom jump detection and current-scan-only degraded mode.

### Embedded Compute Overload

Risk: larger horizons, repeated QP polish/resampling, or extra speed-profile passes cause queue accumulation and stale control.

Mitigation: latest-only inputs, hard per-frame deadline, minimum safe seed, per-tier budget checks and explicit deadline fallback.

### MPC Integration Cost

Risk: solver integration consumes the thesis schedule.

Mitigation: isolate the tracker behind an interface, reproduce the geometric planner first, and use a verified geometric fallback while MPC is validated. MPC remains necessary for the final 2025-comparable method.

### Evaluation Without Global Localization

Risk: lap time and raceline quality require ground truth even though control must remain localization-free.

Mitigation: use simulator truth or an external/offboard localization system for logging only, never as a planner input; document this separation explicitly.

## Acceptance Criteria for Design Completion

- the 13-page 2025 full text, hash, locators, documented source-code search, and functional-reproduction label remain recorded and internally consistent;
- every claimed contribution has a related-work exclusion statement;
- baseline and proposed-method boundaries are testable from ROS topics and recorded bags;
- localization-free semantics are enforced by launch and graph inspection;
- safety constraints and hardware limits are shared across all comparisons;
- evaluation includes baselines, ablations, deadline stress and real hardware evidence;
- implementation remains separate from `battle_fast2_node.py` and does not silently change existing baselines.
