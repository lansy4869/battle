# 无标定无图反应式赛车方案（Slash-MARC）

> **历史设计记录：** 本文保留最初重构思路，部分状态、参数和文件结构已过时。
> 当前部署及理论口径以 [Slash-MARC.md](Slash-MARC.md)、生产 YAML 和源码为准。

**状态：** 历史设计稿；Slash-MARC 已部署并完成速度—转向联合搜索改造
**日期：** 2026-07-22  
**平台：** Jetson Orin NX、ROS 2 Foxy、Livox MID360、VESC 6.5

## 1. 结论

废弃 Battle-AR 的“参考圈 + 在线辨识 + 自适应残差”主思路，导航改为一个完全无图、每帧重算的反应式规划器：

```text
MID360 /scan ───────────────┐
VESC /odom ─────────────────┼─> Slash-MARC ─> /drive (priority 20)
/livox/imu（可选）───────────┘        │
                                     v
/teleop (priority 100) ───────> ackermann_mux
                                     │
                                     v
                       independent command watchdog
                                     │
                                     v
                              /ackermann_cmd -> VESC
```

Slash-MARC 是 **Mapless Ackermann Reactive Corridor** 的缩写。它不读地图、不定位、不保存赛道、不训练网络、不采参考圈，也不在线辨识车辆。核心是：

1. 用车辆宽度扩展雷达不连续点，避免把车身当成一个点；
2. 能提取左右墙时，构造仅对当前视野有效的局部走廊；
3. 每帧生成一组满足 Ackermann 约束的常曲率轨迹，直接用当前扫描做车身扫掠碰撞检查；
4. 对所有可行轨迹按前进距离、净空、走廊方向和转向连续性评分；
5. 两侧边界不完整时，以增强型 Follow-the-Gap 提供方向偏好，但仍由轨迹碰撞检查决定能否走；
6. 根据所选弧线的可见距离、曲率和置信度直接限速；没有安全轨迹就停车。

这不是把 `battle_fast2` 改名。新节点不运行 `battle_fast2_node.py`，也不把它作为正常回退源。旧 Battle 只保留为人工回滚版本，避免两套导航同时发布命令。

## 2. “无需标定”的准确含义

### 2.1 上赛道前不需要的东西

- 不需要建图、SLAM、AMCL、FAST-LIO 定位或全局 `map` 坐标系；
- 不需要参考圈、中心线、航点、赛道宽度或最佳线；
- 不需要轮胎摩擦系数、横摆模型、制动模型或在线 RLS；
- 不需要神经网络训练、仿真域随机化或实车微调；
- 不需要 IMU；发现 `/livox/imu` 可用时只把它作为额外的失稳降速信号；
- 不产生随赛道变化的 calibration/reference 文件。

### 2.2 仍必须存在的静态安全配置

任何能避障的算法至少要知道“车有多大、最多能打多少方向”。这些不是赛道标定，而是已经安装在车上的机械/驱动规格。首版直接使用当前工程已有值并向保守方向扩大：

| 项目 | 当前工程证据 | Slash-MARC 首发值 |
|---|---:|---:|
| 轴距 | `vesc.yaml` 中 `0.25 m` | `0.25 m` |
| 雷达相对 `base_link` | `(0.27, 0, 0.11) m` | 直接使用现有 TF |
| 驱动可用转角 | 约 `[-0.387,+0.437] rad` | `[-0.35,+0.40] rad` |
| 现有包络估计 | 长 `0.50 m`、宽 `0.30 m` | 虚拟包络长 `0.56 m`、宽 `0.36 m` |
| 雷达 | `/scan` 约 10 Hz、1462 束 | 按消息角度字段解析，不写死束数 |

用户不需要在每个赛道重新设置这些值。以后车辆换壳、移动雷达或修改舵机行程时才需更新静态配置。

## 3. 文献与开源代码检索结论

检索以 2024 年 F1TENTH 综述的分类为骨架，覆盖无图赛车、传统局部避障、局部地图、优化方法和学习方法的主要路线，并核对公开作者代码。这里的“覆盖”指与本车任务直接相关的主要算法族，不声称互联网中不存在未索引或未公开的工作。

| 方法 | 地图/训练 | 优点 | 不直接采用的原因 | 在本方案中的用途 |
|---|---|---|---|---|
| Follow-the-Gap，Sezer & Gokasan 2012 | 都不需要 | 极简、真实机器人验证、反应快 | 只追一个缝隙方向，容易贴墙、切弯和左右跳变 | 低置信度方向回退 |
| Disparity Extender，Otterness 2019 | 都不需要 | 把车辆宽度显式写入扫描，曾赢得 F1TENTH 比赛 | 仍没有车辆运动学轨迹和制动/可见距离推理 | 扫描预处理 |
| VFH，Borenstein & Koren 1991 | 局部栅格 | 对噪声稳健、实时 | 原始设计面向全向/差速低速机器人，栅格与目标方向不是赛车所必需 | 方向直方图和迟滞思想 |
| Curvature-Velocity Method，Simmons 1996 | 不需要全局地图 | 同时优化速度、安全和目标性，显式考虑动态约束 | 原实现不是 Ackermann 赛车 | 选定的主体思想 |
| Dynamic Window Approach，Fox 等 1997 | 不需要全局地图 | 在速度空间搜索可制动的运动 | 原始论文针对 synchro-drive，不能原样套到汽车 | 改写成曲率—速度搜索 |
| 局部地图赛车，Evans 等 2024 | 无全局地图 | 从可见边界生成中心线；仿真比 FTG 快 8.8% | 作者实现含固定赛道宽度、SciPy/优化依赖，边界失败时缺少强回退 | 局部走廊方向提示 |
| 局部点云 + Stanley，Fazekas 等 2024 | 无预建图 | 已在 1/10 实车验证；调好后平均速度仅比离线最优低约 8% | 论文明确包含赛道调参，不满足“放下即跑” | 证明局部点云路线可行 |
| 局部地图 + 最小曲率/MPC，Kusuma & Kim 2025 | 无全局地图 | 仿真和实车均优于两个无图基线 | 仍需要模型、MPC 权重和实车调节 | 后续性能版候选，不进首版 |
| 端到端/残差 RL、IL | 运行时可无图 | 未见赛道上可能泛化，速度潜力高 | “zero-shot”仍需仿真训练、参考线/定位或实车缩放调参，失效难解释 | 首版排除 |

主要原始资料：

- [Follow-the-Gap 原论文（DOI）](https://doi.org/10.1016/j.robot.2012.05.021)
- [Disparity Extender 作者说明与比赛记录](https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html)
- [Vector Field Histogram 原论文（密歇根大学作者页 PDF）](https://public.websites.umich.edu/~ykoren/uploads/The_Vector_Field_HistogramuFast_Obstacle_Avoidance.pdf)
- [Curvature-Velocity Method（CMU Robotics Institute）](https://publications.ri.cmu.edu/the-curvature-velocity-method-for-local-obstacle-avoidance/)
- [Dynamic Window Approach（CMU Robotics Institute）](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance/)
- [F1TENTH 方法综述与统一基准](https://arxiv.org/abs/2402.18558)
- [High-performance Racing on Unmapped Tracks using Local Maps](https://arxiv.org/abs/2401.17732)
- [Evaluation of Local Planner-Based Stanley Control](https://arxiv.org/abs/2408.15152)
- [Receding Horizon Smooth Trajectory Generation and Tracking](https://doi.org/10.1007/s12555-025-0581-9)
- [RaceMOP：无图残差策略学习](https://arxiv.org/abs/2403.07129)
- [RLPP：所谓 zero-shot 实车残差 RL](https://arxiv.org/abs/2501.17311)
- [TinyLidarNet：LiDAR 端到端网络](https://arxiv.org/abs/2410.07447)
- [End2Race：模仿学习](https://arxiv.org/abs/2509.16894)

核对过的代码：

- [RoboRacer/F1TENTH 官方组织](https://github.com/f1tenth)
- [官方 `f1tenth_planning`](https://github.com/f1tenth/f1tenth_planning)：MIT，可借用控制器接口；当前仓库是算法库，不是可直接部署的 ROS 2 导航节点。
- [论文作者的 `f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks)：Apache-2.0，含 FTG、局部地图、Pure Pursuit、MPCC 与 DRL。它是仿真基准；局部地图实现写有固定 `TRACK_WIDTH=1.8` 等假设，不能原封不动放到本车。
- [RaceMOP](https://github.com/raphajaner/racemop)：需要训练的残差策略，首版不用。
- [RLPP](https://github.com/forzaeth/rlpp)：需要仿真训练、参考轨迹和定位，首版不用。
- [End2Race](https://github.com/michigan-traffic-lab/End2Race)：需要示教/训练，首版不用。
- [CiMPCC](https://github.com/zhouhengli/CiMPCC)：优化器和局部轨迹方案，依赖更复杂且面向 ROS 1，首版不用。

结论不是选择某一个现成仓库复制，而是把已验证的三个原则组合起来：Disparity Extender 的车宽处理、局部地图的可见走廊、CVM/DWA 的速度—轨迹联合选择。

## 4. 详细算法

### 4.1 输入与健康门

必需输入只有：

- `/scan`：障碍扫描；按本地单调时钟检查到达年龄，不能信任当前配置中写成 `0.3333 s` 的 `scan_time`；
- `/odom.twist.twist.linear.x`：VESC ERPM 换算速度，仅用于当前速度、TTC 和超速监视。

可选输入：

- `/livox/imu.angular_velocity.z`：只用于失稳降速；缺失、零值或时间戳异常都不会阻止基本导航；
- `/joy`/人工授权：用于 arm 和急停。

启动后收到连续 5 帧合法 `/scan` 和 5 帧新鲜 `/odom` 才允许从零速进入 `CAUTIOUS`。以下任一条件同帧输出零速：

- scan 到达年龄大于 `0.25 s`；
- odom 到达年龄大于 `0.25 s`；
- scan 非法束比例超过 35%（按转换器契约产生的 `+Inf` 是合法 no-return，不计入非法束）；
- 没有任何可行曲率轨迹；
- 前方车身扫掠距离小于 `0.45 m`；
- 节点未 arm 或收到人工 stop。

### 4.2 扫描规范化

1. 使用 `angle_min + i * angle_increment` 生成角度，不依赖 1462 束、正负方向或固定索引；
2. 将射线按现有 TF 从 `livox_frame` 转为 `base_link`；
3. 小于 `range_min`、NaN、负值视为未知/占用，不能当自由空间；
4. 当前转换器 `use_inf=True`，因此 `+Inf` 表示该角度没有命中。首版最多把它当作 `2.5 m` 的自由射线，绝不当 10 m 无条件畅通；
5. 做 3 束空间中值滤波；障碍变近立即接受，障碍消失要连续两帧才释放，避免单帧空洞；
6. 方向提示仅使用车前约 `[-120°, +120°]`；碰撞检查放宽到 `[-135°, +135°]`。正后方束会稳定打到车辆自身后缘，因此不进入前进轨迹检查。

### 4.3 车宽扩展

对相邻束的距离跳变检测 disparity。令近端距离为 `r`，虚拟半宽为：

```text
R = footprint_half_width + lateral_margin = 0.18 + 0.06 = 0.24 m
```

需要覆盖的角宽为：

```text
alpha = asin(min(R / max(r, R), 1))
n = ceil(alpha / abs(angle_increment))
```

把跳变远端一侧的 `n` 束覆盖为近端距离。它只用于封闭车辆挤不过去的假缝；真正是否碰撞仍由后面的矩形车身扫掠判断。

### 4.4 局部走廊（软提示，不是依赖）

将有限扫描点按相邻点间距断开为线段，从车辆左右各选一条满足最小点数、前向长度和连续性的候选边界。左右都有可靠边界时：

1. 沿前向距离重采样边界；
2. 用互为最近且宽度合理的点对求中点；
3. 对中点作短窗稳健平滑，得到当前扫描可见范围内的中心线；
4. 根据点数、前向覆盖、宽度变化和两侧一致性给出 `c_corridor in [0,1]`。

走廊不跨帧累计成地图，也不猜固定赛道宽度。只有一侧墙、入口缺口、锥桶或边界提取失败时，`c_corridor` 降低并转入反应式方向提示，不会因缺少中心线直接崩溃。

### 4.5 FTG/Disparity 方向回退

在扩展后的扫描上寻找所有连续可通行角区，而不是拿到第一个区间就返回。每个 gap 按以下量评分：

```text
gap_score = 0.50 * 可通行角宽
          + 0.30 * 窗口化深度
          + 0.20 * 与上一帧目标方向的连续性
```

选中的 gap 只生成 `heading_hint`。规划器不会直接朝 gap 中点打方向，因此避免传统 FTG “方向看起来能过、车身弧线实际过不去”的问题。转向侧一旦在窄口被选中，保持 `0.30 s` 的短迟滞，除非该侧已不可行，防止左右振荡。

### 4.6 Ackermann 曲率轨迹簇

每帧生成 29 个均匀转角候选，覆盖 `[-0.35,+0.40] rad`，并额外插入零转角、上一帧转角及走廊/FTG 提示对应的候选。用现有轴距 `L=0.25 m` 转成曲率：

```text
kappa = tan(delta) / L
```

按弧长 `s` 以 `0.04 m` 步长前推：

```text
kappa ~= 0: x=s, y=0, psi=0
otherwise: x=sin(kappa*s)/kappa
           y=(1-cos(kappa*s))/kappa
           psi=kappa*s
```

规划长度随当前速度变化：

```text
S = clip(0.8 + 0.9 * abs(v_odom), 1.2, 3.2) m
```

在每个姿态放置 `0.56 x 0.36 m` 的虚拟矩形车身，与障碍点/未知角区做扫掠碰撞检查，得到该候选的可通行弧长 `d_free` 和最小侧向净空。越出当前可靠可见区域视为未知，不能把规划地平线外当作自由空间。

### 4.7 候选评分

碰撞候选先硬删除。其余候选全部归一化后评分：

```text
J = 2.0 * progress
  + 1.2 * heading_alignment
  + 0.8 * clearance
  + 0.6 * corridor_centring * c_corridor
  - 0.35 * steering_change
  - 0.15 * absolute_curvature
```

- `progress`：可安全前进弧长；
- `heading_alignment`：高置信走廊方向与 FTG 提示按 `c_corridor` 混合；
- `clearance`：整条扫掠带的最小净空，而非目标点单一距离；
- `steering_change`：相对上一帧转角，抑制抖动；
- `absolute_curvature`：在其他条件相当时偏好平顺轨迹。

输出还受 `1.8 rad/s` 转角斜率限制，但若当前候选即将碰撞，可以绕过平滑直接向安全方向收敛或停车。

### 4.8 无制动标定的速度策略

由于现车没有已验证的制动模型，首版不能伪造“停车距离安全证明”。使用保守的视距时间裕量和横向加速度上限：

```text
v_visibility = max(0, d_free - 0.25) / 1.0
v_lateral   = sqrt(1.2 / max(abs(kappa), 0.05))
v_target    = min(v_profile_cap, v_visibility, v_lateral,
                  v_confidence_cap)
```

`v_confidence_cap` 是以 m/s 表示的状态上限：走廊可靠时等于当前 profile 上限，只有单侧墙或仅 FTG 提示时降到 `0.80 m/s`，启动/故障恢复阶段降到 `0.60 m/s`。

首发 `drop_in` 配置：

| 参数 | 值 |
|---|---:|
| `v_profile_cap` | `1.20 m/s` |
| 加速命令上升斜率 | `0.80 m/s²` |
| 降速命令 | 立即生效，不加下降斜率 |
| 软 TTC | `1.00 s` |
| 硬 TTC | `0.55 s`，触发零速 |
| 低走廊置信度速度上限 | `0.80 m/s` |
| 启动/故障恢复 `CAUTIOUS` | `0.60 m/s`，持续 1 秒 |

这个配置不按赛道调节。车辆以 10 Hz 扫描、1.2 m/s 运行时，每帧约前进 0.12 m，仍有条件重新选择轨迹。

预留 `race_conservative` 配置上限 `1.8 m/s`，但在当前车辆上锁住：已完成的台架试验证明 ROS watchdog 能在约 `0.188 s` 发零速，却没有证明 VESC 固件在上位机失效后能于 `0.25 s` 内停车。没有独立硬件急停或修复固件 timeout 前，不把 1.8 m/s 配置称为安全可用。解除该门槛不需要赛道标定，只需要硬件安全链成立。

### 4.9 可选 IMU 的作用

如果 `/livox/imu` 新鲜且非零，计算：

```text
r_expected = v_odom * tan(delta_cmd) / L
a_y_measured = abs(v_odom * yaw_rate)
```

当横摆残差或 `a_y_measured` 持续超门限时，只降低 `v_target`，不修改转向、不学习模型。IMU 消失时移除这项加分/降速依据，基础 LiDAR + odom 规划仍运行。因此系统不存在“什么时候自适应补偿启动”的等待过程——新方案根本没有自适应补偿，每一帧扫描到达就直接重新规划。

## 5. 状态机与失效行为

```text
DISARMED
   └─ arm + 5 fresh frames -> CAUTIOUS (1 s, <=0.6 m/s)
                                ├─ corridor valid -> RUN_CORRIDOR
                                └─ corridor weak  -> RUN_REACTIVE

RUN_* -- visibility degrades --> BLIND_BRAKE --> RUN_* or STOPPED_FAULT
任何状态 -- stale/no path/manual stop --> zero command
```

- `RUN_CORRIDOR` 与 `RUN_REACTIVE` 只是方向提示不同，二者都执行同一套车身扫掠和速度限制；
- 瞬时少一侧边界会降速进入 `RUN_REACTIVE`，不会等待重新标定；
- scan/odom 超时、非法扫描、无可行轨迹或进程异常都由节点和独立 watchdog 双重停车；
- 连续故障超过 1 秒进入锁存 `STOPPED_FAULT`，需要重新 arm，避免传感器恢复后车辆突然自行起步；
- teleop 始终保持 mux 最高优先级 100。

## 6. 与当前部署的关系

当前 `battle-ar.service` 继续运行，本文档本身不改服务、不转动车轮。实施时新建 `mapless-reactive.service`，切换必须满足：

1. `battle_fast2_node` 和 `battle_ar_node` 都不运行；
2. `mapless_reactive_node` 是唯一导航源，发布 `/drive`；
3. 复用现有 priority-100 teleop、原子 mux envelope 和独立 command watchdog；
4. `/ackermann_cmd` 仍只能有一个 publisher，即 watchdog；
5. 保留原服务文件作为一条明确的人工回滚路径，但两个服务不能同时启动。

新包建议文件：

```text
roboracer_china_2025/
  roboracer_china_2025/
    mapless_reactive_node.py
    mapless_reactive/
      scan_model.py
      disparity.py
      corridor.py
      curvature_lattice.py
      speed_policy.py
      state_machine.py
  config/mapless_reactive.yaml
  launch/mapless_reactive.launch.py
  test/test_scan_model.py
  test/test_disparity.py
  test/test_curvature_lattice.py
  test/test_speed_policy.py
  test/test_failure_states.py
```

算法核心写成无 ROS 的 NumPy 纯函数；ROS 节点只负责 topic、时间健康门、arm 和诊断。这样可直接用合成扫描和已有 rosbag 做确定性回归测试。

## 7. 实施与验证顺序

这套流程没有参考圈或赛道调参，验证不等于标定：

1. **纯函数测试：** 直走廊、90° 弯、发卡弯、单侧墙、入口缺口、窄缝、孤立障碍、全 Inf、全 NaN 和扫描倒序；
2. **离线 rosbag：** 用已有 `/scan`、`/odom` 重放，检查每帧耗时、候选连续性和零速不变量，不修改参数来追求旧数据圈时；
3. **SHADOW：** 实车传感器在线但输出不接 mux，验证 10 Hz 下 P99 计算时间小于 `10 ms`；
4. **架空测试：** 验证 arm、转向限位、速度上升斜率、teleop 抢占、节点 kill 和 watchdog；
5. **直接未知赛道：** 使用冻结的 `drop_in` 参数，从静止 arm。赛道测试只判断通过/失败，不据此调参；
6. **硬件安全链修复后：** 才允许切换到冻结的 `race_conservative` 配置做独立验收。

最低验收条件：

- 进程从不订阅 `/map`、全局定位、航点或参考文件；
- 无 IMU 时仍能产生同样的基本路径选择；
- 每条非零命令对应一帧年龄不超过 `0.25 s` 的 scan 和 odom；
- 任意非法值、无轨迹、失去传感器或丢失导航源都输出/触发零速；
- `/ackermann_cmd` 始终只有 watchdog 一个 publisher；
- 规划 P99 小于 `10 ms`，不积压 10 Hz 扫描；
- 同一输入扫描和状态产生逐字段相同输出，便于复现问题；
- 运行图中确认没有 `battle_fast2_node`，避免把旧算法误认为新方案。

## 8. 已知边界

1. **无图不等于预知盲弯。** 只能按当前可见区域行驶，所以速度上限必须受视距约束；全局最佳线一定可能更快。
2. **无制动标定不等于有制动证明。** 首版选择低上限和大时间裕量，但不能宣称形式化碰撞保证。
3. **10 Hz 是当前性能瓶颈之一。** 若以后把真实扫描稳定提升到 20–40 Hz，可在不改算法的情况下提高可用速度；不能只改消息里的 `scan_time`。
4. **墙/锥桶必须被当前障碍分割和 2D 投影看到。** 低矮、透明或超出投影高度的物体仍需要独立传感/急停兜底。
5. **上位机完全失效仍有硬件缺口。** 当前 VESC 固件 timeout 实测未达到要求，ROS watchdog 无法覆盖 Jetson 整机冻结或断电。

## 9. 最终选型

首版选定“Disparity 车宽扩展 + 无状态局部走廊 + Ackermann 曲率轨迹簇 + 视距限速 + FTG 方向回退”。它比纯 FTG 多了运动学可行性和整车碰撞检查，又比 MPCC/RL 少了模型辨识、求解器、训练与赛道调参，最符合“车放到陌生赛道、确认传感器健康后直接 arm 运行”的要求。
