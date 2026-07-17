# Mapless RH：Battle Fast2 基线冻结与混合恢复正式 A/B 报告

**日期：** 2026-07-17
**状态：** 单赛道、单 seed 的 v5 正式双边仿真已跑通；严格相对 A/B 为 PASS。
v5 已修复 v4 中 rollout 曲率与最终执行转角的证据错配，并在同一源码提交
`a5e24be7200b5e521c85cf88d571c12f03229795` 上重跑 baseline/hybrid。多 seed
统计验证仍待完成。

## 结论与当前路线决策

从本报告开始，用户指定的
`/home/jetson/Downloads/battle_fast2_node.py` 是 Mapless RH 路线的权威性能基线，
不再以此前低速 VDA-RHP 功能复现的圈速作为主要对照。该文件已经按字节冻结，正式
MCO 单圈实验使用同一车辆、地图、起点、seed、仿真步长、命令中继和离线评估器。

当前 `mapless_rh_highspeed_hybrid` 的正式结果满足本阶段最重要的相对目标：

- 首圈 `84.04000092 s`，比本批次冻结 Battle 基线快 `1.55999756 s`，即
  `1.82243%`；
- 碰撞和重置均为 `0 / 0`；
- 最小车体净空从 `0.0423367065 m` 提升到 `0.0942185134 m`，增加
  `0.0518818070 m`，即 `122.546%`（约为基线的 `2.225` 倍）；
- `120 s` 内进度从 `258.4160461 m` 提升到 `267.7743530 m`，增加
  `9.3583069 m`，即 `3.621%`；
- 最大绝对转角记录为 `0.418900013 rad`，与仿真车辆合同中的
  `0.4189 rad` 限幅一致；多出的约 `1.3e-8 rad` 是 Float32 序列化误差。

因此，这一版可以作为“已经超过强手写基线的可运行起点”。它仍然只是一个 seed 的
工程事实，不能写成统计显著的论文结论，也不能直接外推到真车。

> **修正说明：** 最终审计发现 v4 的自适应 rollout 曾允许上游候选
> `path_curvature` 覆盖 P/D 与 turn-rate 处理后的实际执行转角。v4 的实测圈速、碰撞
> 和车体净空仍然有效，但不能把其内部预测净空称为严格的“已执行命令轨迹认证”。
> 当前代码已统一使用合同限幅后的实际主转角进行 rollout 和方向净空计算；修正后的
> 60 秒筛查为 `0` 碰撞、`0` 复位、`0.1246940 m` 最小净空和
> `132.4982 m` 进度。随后完成的 v5 正式单圈结果就是本报告当前主结论；v4 只保留
> 为审计历史，不再作为最终论文数值。

## 权威基线的冻结方式

原始文件：`/home/jetson/Downloads/battle_fast2_node.py`

```text
SHA256: 0e348d4218b8ccf924a65a6fb35a98addd6ce5918926520c3a566fe1cbe0b69c
size:   28040 bytes
method: battle_fast2_download_baseline
```

仓库中保存的是 Base64 冻结副本和来源说明：

- `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/frozen/battle_fast2_node.py.b64`
- `src/slash_sim/vda_rhp_benchmark/vda_rhp_benchmark/frozen/battle_fast2_node.provenance.yaml`

基线入口在启动前同时校验文件大小和 SHA256；校验不一致就拒绝运行。这保证后续调参
不能悄悄改变对照组。正式 manifest 还记录同一个摘要：

`src/slash_sim/vda_rhp_benchmark/config/cases/mco_battle_fast2_baseline_lap.yaml`

## 正式 A/B 证据

### 证据目录

冻结 Battle 基线（与 v5 同一源码提交重跑）：

```text
results/battle_baseline_formal_lap_v2_commit_a5e24be/
  battle_fast2_mco_baseline_lap/
  battle_fast2_download_baseline/mco/seed_001/
```

混合候选 v5：

```text
results/mapless_rh_hybrid_formal_lap_v5_commit_a5e24be/
  mapless_rh_highspeed_mco_lap/
  mapless_rh_highspeed_hybrid/mco/seed_001/
```

每个叶子目录均包含准备后的 manifest/params、原始 rosbag 绑定、`metrics.json` 和
`verdict.md`。首圈时间取自实验状态中 `lap_count` 第一次由 `0` 变为 `1` 的仿真
时间，不是进程墙钟时间或终端运行时长。

严格相对比较器的机器可读和 Markdown 报告位于：

```text
results/mapless_rh_ab_formal_v2_commit_a5e24be/relative_ab.json
results/mapless_rh_ab_formal_v2_commit_a5e24be/relative_ab.md
```

比较器除性能门外，还会 fail-closed 校验 evidence/vehicle schema、正式完成状态、
manifest 文件绑定、track/seed/duration、地图实际 SHA、车辆合同、几何、仿真步长和
起点；ROS domain 和控制器身份允许按 A/B 设计不同。

### 同条件结果

| 指标 | 冻结 Battle 基线 | Mapless RH hybrid v5 | 候选相对变化 |
| --- | ---: | ---: | ---: |
| first lap time | `85.59999847 s` | `84.04000092 s` | `-1.55999756 s` / `-1.82243%` |
| lap count | `1` | `1` | 相同 |
| collision / reset | `0 / 0` | `0 / 0` | 相同 |
| minimum footprint clearance | `0.0423367065 m` | `0.0942185134 m` | `+0.0518818070 m` / `+122.546%` |
| progress at `120 s` | `258.4160461 m` | `267.7743530 m` | `+9.3583069 m` / `+3.621%` |
| speed P50 | `1.9446601 m/s` | `2.1225886 m/s` | `+0.1779286 m/s` |
| speed P90 | `2.2456562 m/s` | `2.4206353 m/s` | `+0.1749791 m/s` |
| speed P99 | `2.6957822 m/s` | `2.8846541 m/s` | `+0.1888718 m/s` |
| maximum command speed | `2.6999996 m/s` | `2.9694836 m/s` | `+0.2694840 m/s` |
| maximum absolute steering | `0.3673826 rad` | `0.418900013 rad` | 候选达到合同边界 |
| command finite violations | `0` | `0` | 相同 |
| real-time factor | `1.000172` | `1.000147` | 均约为 `1.0` |

两条正式记录都以 `completed (duration_reached)` 正常结束。候选记录有 `5602` 条
控制命令、`6232` 条扫描/状态记录；基线有 `6093` 条控制命令和 `6094` 条扫描/
状态记录。

### 为什么两个 `verdict.md` 仍显示 FAIL

两个正式记录唯一失败项都是旧 VDA 功能基线遗留的绝对门限：

```text
minimum_clearance_m >= 0.43 m
```

冻结 Battle 的净空是 `0.0423367065 m`，混合候选是 `0.0942185134 m`，因此二者
都会触发这个绝对门限。这里的 `FAIL` 不能解释为“候选没有超过 Battle”，也不能
解释为碰撞或运行异常；二者碰撞/重置均为零，候选在同一评估器下的净空提高
`122.546%` 且首圈快 `1.82243%`。

后续报告必须同时保留两种结论，不得删除或放宽旧门限来制造 PASS：

1. **绝对安全合同结论：** 当前两者均未达到 `0.43 m`，仍需继续提高净空；
2. **相对 A/B 结论：** hybrid v5 在本次同条件单 seed 中同时更快、净空更大，
   严格比较器 11 个性能/安全门全部 PASS。

## 当前混合架构

```text
LaserScan
  -> BattleFast2 原有局部目标与转向逻辑（主候选）
  -> cap-only 自适应速度上限
       安全帧：保留 Battle 给出的速度
       风险帧：只向下限速，不凭空加速
  -> 主候选可行性检查
       可行：发布主候选
       不可行：进入混合恢复仲裁
          -> 满足前向净空与最低预测净空：低速保留主候选
          -> 备选常曲率弧满足独立净空下限，且比主候选至少改善规定裕度：切换备选弧
          -> 两者都不可行：停车
  -> 备选弧切换时限制转角变化率
  -> 最终速度/转角合同裁剪
  -> /drive_vda_shadow -> /drive_sim
```

关键点不是简单把 Battle 全局加速。`adaptive_passthrough_ceiling` 把安全层定义为
“上限”而不是第二个速度规划器，安全帧不会破坏原控制器已经验证过的速度形状。
当单一主弧被判不可行时，过去会反复输出零速，使车辆姿态和扫描都不变化，形成
“零速吸收态”。混合恢复把 Battle 主命令和独立常曲率可达弧同时作为候选：

- 主候选满足较低但明确的预测净空及前向净空时，以受限速度继续前进；
- 备选弧只有达到独立净空下限，并且相对主候选取得足够净空增益时才能取代主候选；
- 转角速率限制只用于真正的弧源切换，不在偶发风险帧中二次扭曲 Battle 已选转角；
- 没有任何可行候选时才停车。

正式 v5 使用 `15` 条转角采样弧和 `scan_stride=2`，把恢复搜索的计算量控制在仿真
实时预算内。全局地图、中心线、真值里程、圈数和碰撞状态只供仿真/评估使用，不是
控制器输入；正式控制权始终经过 `/drive_vda_shadow -> /drive_sim`，没有发布公共
`/drive`。

## 可以写进硕士论文的小创新与边界

建议论文工作题目为：

> 基于局部走廊置信度与制动可行裕度的多源轨迹仲裁及多弧恢复方法

当前 v5 已实现其中最小可运行核心：**强手写主策略 + 独立可达弧的可行性/净空增益
仲裁，以及对零速吸收态的显式消除**。下一阶段再加入局部走廊置信度、时间迟滞和
制动裕度分级，形成完整论文方法。换言之，v5 是创新点的工程起点，不应声称已经
完成“置信度时序模型”。

以下内容已有大量公开工作，不能单独当成创新：

- Follow-the-Gap、Pure Pursuit、Stanley 或其普通调参；
- 从当前 LiDAR 扫描提取局部边界/中心线；
- 最小曲率轨迹、前向/后向速度规划、MPCC/MPC；
- 常曲率 motion primitives 或普通多候选打分；
- 单独增加安全限速器、碰撞检查或转角限幅；
- 直接照搬公开代码，或仅把几个已有模块串联。

可辩护的贡献应限定为：在**无全局地图控制输入**的约束下，用统一的车体净空、
制动可行裕度和局部几何置信度，对强反应式主策略与多弧恢复候选进行保守仲裁；
通过主候选保活、备选净空增益门限、切换迟滞/转角连续性，消除安全过滤器造成的
零速死锁，并用严格同条件基线证明安全—速度折中改善。

论文写作必须区分：

- **已实现并有证据：** v5 的主/备候选仲裁、净空改善门限、受限恢复、cap-only
  速度层、正式单 seed A/B；
- **下一阶段待实现/验证：** 显式走廊置信度、时序迟滞、制动裕度分级、多 seed
  统计、第二赛道、真车；
- **不作声明：** 复现了 2025 论文原作者源码、达到论文完全相同参数/赛道/性能，
  或当前单 seed 已达到统计显著。

## 失败调参与得到的工程教训

下面的失败不是无效工作，而是确定最终结构的消融证据。

| 尝试 | 结果 | 保留下来的结论 |
| --- | --- | --- |
| 启用旧 local racing-line + adaptive | 局部线把车辆带近墙并提前停止 | 当前最终配置关闭 local racing-line；在局部走廊可靠性不足前不让它取得控制权 |
| 最初恢复弧只要求约 `0.016 m` 净空 | 选择贴墙弧并碰撞 | 备选弧必须有独立绝对下限，还必须相对主候选取得净空增益 |
| 直接把最高速度推到 `3.2 m/s` | 碰撞 | 速度上限不能代替转弯可行性和制动裕度 |
| 仅调整 `.25/.35/.40` 一组阈值 | 在同一弯道重复碰撞 | 单阈值调参不能解决候选源错误和零速死锁 |
| 保守 `0.43 m` 目标、fallback `1.2 m/s` | 手动约 `84.24 s`，正式约 `86.52 s` | 能提高保守性但不足以稳定超过强基线；必须保留安全帧的原策略速度 |
| fallback `1.4 m/s` | 手动约 `81.66 s` 且无碰撞 | 表明恢复速度有收益，但单次手动结果不能替代正式证据 |
| fallback `1.6 m/s` | 碰撞 | 恢复速度存在清晰上界，不能继续线性外推 |
| `43` 条弧、全 `1080` 束扫描 | 正式运行计算过慢，控制命令显著少于扫描 | 采用 `15` 条弧和 `scan_stride=2`，算法可行性必须包含实时计算可行性 |
| 普通安全调度器全面重写 Battle 速度 | 破坏原策略在安全帧的速度形状 | 改为 cap-only：安全时透传，只在必要时向下限速 |

最终手动候选曾达到约 `81.80 s`，但正式可引用结果只能是绑定 rosbag、metrics、
manifest 和相对 A/B 报告的 v5：`84.04000092 s`。调参中更快的临时观察不得替代
正式记录；存在预测—执行错配的 v4 也不得替代 v5。

## 公开研究与代码边界

调研结论是：2025 目标论文可公开访问论文和项目视频，但截至本次检索没有找到作者
发布的完整对应源码或全部复现参数。因此本工程只能称为受论文启发的独立实现，不能
称为原仓库复现。

| 来源 | 可借鉴内容 | 许可证/使用边界 |
| --- | --- | --- |
| [Kusuma & Kim, Receding Horizon Smooth Trajectory Generation and Tracking for Autonomous Mapless Racing](https://doi.org/10.1007/s12555-025-0581-9)；[作者项目页](https://sites.google.com/view/recedinghorizonplanner) | 目标效果、receding-horizon 局部轨迹结构和实验表达 | 论文思想可引用；没有找到可直接复用的完整源码，必须标为独立功能实现 |
| [Evans 等人的 local-map 工作](https://arxiv.org/abs/2401.17732)；[BDEvan5/f1tenth_benchmarks](https://github.com/BDEvan5/f1tenth_benchmarks) | 从 LiDAR 建局部赛道、不同规划器的统一 benchmark | 主仓库 Apache-2.0；其 `trajectory_planning_helpers` 子模块另有 LGPL-3.0，复用时需分别审计 |
| [TUM trajectory_planning_helpers](https://github.com/TUMFTM/trajectory_planning_helpers) | 样条、曲率、最小曲率和速度剖面参考 | LGPL-3.0；当前路线优先 clean-room 重写数学接口，不直接复制源码 |
| [TUM GraphBasedLocalTrajectoryPlanner](https://github.com/TUMFTM/GraphBasedLocalTrajectoryPlanner) | 多动作/多轨迹候选、不可行候选剔除和行为选择思想 | LGPL-3.0；只借鉴架构概念，若链接或复制代码必须履行许可证义务 |
| [F1TENTH planning](https://github.com/f1tenth/f1tenth_planning) | Follow-the-Gap、Pure Pursuit、Stanley 等标准基线 | MIT；可作为算法基线，不作为本文创新 |
| [MCTR](https://arxiv.org/html/2508.12729)；[代码](https://github.com/ZJU-DDRX/MCTR) | 中点修正/三角化的局部几何思路 | 检索时仓库未见明确许可证；默认只读论文和算法思想，不复制/分发代码 |
| [DTR](https://arxiv.org/html/2505.24320) | 动态轨迹重规划、速度与局部风险联合考虑 | 论文思想对比；实现需自行完成并引用 |
| [RaceMOP](https://arxiv.org/abs/2403.07129)；[代码](https://github.com/raphajaner/raceMOP) | mapless 在线规划和 residual policy 对比 | GPL；不是最快毕业路线，当前不引入其代码或 RL 依赖 |
| [Local Stanley](https://arxiv.org/abs/2408.15152) | 局部路径跟踪基线和误差定义参考 | 论文引用；不把普通 Stanley 改进包装成本文核心创新 |

最快路线不会从零重做 RL、非线性 MPCC 或大型图规划器。公开项目主要用于确定合理
模块边界、比较指标和消融组；任何实际复制或链接第三方代码前，都要重新核对其精确
commit 的许可证和 NOTICE，而不是只依据本表。

## RViz 可视化

在 Jetson 桌面终端运行 hybrid：

```bash
cd /home/jetson/slash_ws/.worktrees/vda-rhp-foundation
scripts/run_mapless_rh_mco_rviz.sh hybrid
```

运行冻结 baseline：

```bash
cd /home/jetson/slash_ws/.worktrees/vda-rhp-foundation
scripts/run_mapless_rh_mco_rviz.sh baseline
```

脚本会显示 MCO 地图、车辆、LaserScan、中心线、实际轨迹和当前控制箭头。它使用独立
ROS domain（默认 hybrid `161`、baseline `160`），并在退出时清理所有子进程。
这是可视化运行，不会生成可用于论文的正式 benchmark 证据。

## 测试与正式复现实验

### 构建和针对性回归

```bash
cd /home/jetson/slash_ws/.worktrees/vda-rhp-foundation
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  roboracer_china_2025 vda_rhp_benchmark f1tenth_gym_ros_bridge
source install/setup.bash

PYTHONDONTWRITEBYTECODE=1 pytest -q \
  src/slash_navigation/roboracer_china_2025/test/test_battle_fast2_defaults.py \
  src/slash_navigation/roboracer_china_2025/test/test_adaptive_speed_scheduler.py \
  src/slash_navigation/roboracer_china_2025/test/test_hybrid_recovery.py \
  src/slash_navigation/roboracer_china_2025/test/test_mapless_rh_highspeed_node.py \
  src/slash_sim/vda_rhp_benchmark/test/test_battle_fast2_baseline.py \
  src/slash_sim/vda_rhp_benchmark/test/test_mapless_rh_highspeed_candidate.py \
  src/slash_sim/vda_rhp_benchmark/test/test_rviz_simulation_assets.py
```

### 重新跑冻结 Battle 正式单圈

输出目录必须不存在；不要覆盖上面已经接受的证据。

```bash
cd /home/jetson/slash_ws/.worktrees/vda-rhp-foundation
source /opt/ros/foxy/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/src/slash_navigation/vda_rhp_core:$PWD/src/slash_navigation/vda_rhp_planner:$PWD/src/slash_navigation/roboracer_china_2025:$PWD/src/slash_sim/vda_rhp_benchmark:$PWD/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

bash scripts/run_vda_rhp_benchmark.sh \
  --manifest "$PWD/src/slash_sim/vda_rhp_benchmark/config/cases/mco_battle_fast2_baseline_lap.yaml" \
  --results-root "$PWD/results/battle_baseline_formal_lap_repro" \
  --entrypoint vda_rhp_run_case \
  --run-id battle_fast2_mco_baseline_lap \
  --method battle_fast2_download_baseline \
  --track mco --seed 1 --domain 149 --vehicle-domain 10 \
  --ros-localhost-only 1
```

### 重新跑 hybrid 正式单圈

```bash
cd /home/jetson/slash_ws/.worktrees/vda-rhp-foundation
source /opt/ros/foxy/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/src/slash_navigation/vda_rhp_core:$PWD/src/slash_navigation/vda_rhp_planner:$PWD/src/slash_navigation/roboracer_china_2025:$PWD/src/slash_sim/vda_rhp_benchmark:$PWD/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

bash scripts/run_vda_rhp_benchmark.sh \
  --manifest "$PWD/src/slash_sim/vda_rhp_benchmark/config/cases/mco_mapless_rh_highspeed_lap.yaml" \
  --results-root "$PWD/results/mapless_rh_hybrid_formal_lap_repro" \
  --entrypoint vda_rhp_run_case \
  --run-id mapless_rh_highspeed_mco_lap \
  --method mapless_rh_highspeed_hybrid \
  --track mco --seed 1 --domain 151 --vehicle-domain 10 \
  --ros-localhost-only 1
```

### 生成严格相对 A/B 报告

把下面两个 metrics 路径替换成刚生成的叶子目录。比较器任一共同条件不一致、字段
缺失、非有限数值、未完赛、碰撞/复位、圈速不快、净空不增或转角越界都会返回非零：

```bash
vda_rhp_compare_mapless_rh_ab \
  --baseline-metrics results/battle_baseline_formal_lap_repro/battle_fast2_mco_baseline_lap/battle_fast2_download_baseline/mco/seed_001/metrics.json \
  --hybrid-metrics results/mapless_rh_hybrid_formal_lap_repro/mapless_rh_highspeed_mco_lap/mapless_rh_highspeed_hybrid/mco/seed_001/metrics.json \
  --json-out results/mapless_rh_ab_repro/relative_ab.json \
  --markdown-out results/mapless_rh_ab_repro/relative_ab.md
```

正式对比只接受完整、非覆盖、输入绑定一致的结果目录。若代码、manifest、车辆合同、
地图摘要或依赖锁变化，应视为新实验批次，不与旧批次伪装成同一冻结 A/B。

## 最快的后续论文路线

### P0：立即冻结本阶段结果

1. 固定当前代码 revision、车辆合同、MCO 地图摘要和两个 manifest；
2. 保存严格相对 A/B 报告：圈速、碰撞/重置、净空、进度、命令有限性和 RTF；
3. 把 `0.43 m` 绝对门限与“相对优于 Battle”的结论并列，不为了 PASS 改门限；
4. 将 hybrid v5（commit `a5e24be`）作为后续所有改动的消融起点。

### P1：补齐最小论文方法，不大改控制器

1. 从当前扫描构造短时局部走廊质量/置信度，禁止使用全局地图真值；
2. 把候选评价统一成车体净空、前向自由距离、制动停止距离和转角连续性；
3. 为主候选、备选弧和停车加入进入/退出迟滞，明确证明不再出现零速吸收态；
4. 保留 Battle 为强主策略，不从零替换成复杂优化器；
5. 只做能直接支持论文主张的参数，不引入 RL、完整 MPCC 或动态障碍大系统。

### P2：冻结后做多 seed 统计

先在 MCO 上至少运行 `6` 个 seed 的 baseline/hybrid 配对实验，且批次内禁止调参。
推荐最终使用 `10` 个或以上 seed。报告：

- 首圈时间的均值、中位数、标准差、95% 置信区间和配对差；
- 碰撞率、重置率、完成率；
- 最小净空及其低分位数，而不只报告均值；
- `120 s` 进度、速度 P50/P90/P99、转角峰值、RTF 和控制命令缺失率；
- 恢复触发率、主 fallback/备选弧占比、连续停车最长时长；
- Battle、仅 cap-only、仅多弧恢复、完整方法四组消融。

预先登记成功标准，建议至少包括：碰撞/重置不劣于 Battle、首圈时间均值显著不慢，
且净空分布有实质改善。不要以某一个最好的 seed 代表整体。

### P3：第二赛道与毕业闭环

在 MCO 冻结后再选择一个来源明确的第二赛道，原样复用参数，重复同样的 paired
multi-seed 实验。若 MCO 和第二赛道方向一致，就已经形成一个规模合适的硕士闭环：

1. 强公开/用户基线；
2. 一个明确且有限的仲裁与恢复创新；
3. 同条件正式仿真、消融、多 seed 和跨赛道验证；
4. 最后再做保守低速真车可行性展示。

如果多 seed 结果不显著，应如实报告，并开启一个新的、明确标记的调参批次；不得把
当前单 seed 的 `1.82243%` 写成已证明的总体性能提升。
