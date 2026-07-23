# Battle / Slash-MARC / Slash-MARC-Joint 闭环仿真：失败复现、修复与最终对照

## 结论

三种算法已经在同一 F1TENTH Gym 闭环中运行。初测发现联合评分的稳定环绕
吸引子后，已完成结构修复、权重消融、固定失败轨迹回归和两张地图的最终重跑。
最终部署采用横向加速度软代价权重 `w=0.60`。

- `example_map`：最终 Joint 平均进度 `15.152 m`，高于修复前 Joint 的
  `8.598 m` 和冻结顺序版的 `11.641 m`；末 5 s 稳定环绕由修复前 `6/9`
  降为 `0/9`。
- Spielberg：最终 Joint 平均进度 `21.548 m`，与顺序版 `21.725 m` 接近，
  相比修复前 Joint `21.813 m` 下降约 `1.2%`。
- 最终共同速度上限实验共计 2 张地图 × 3 算法 × 9 回合 = **54 回合**，全部
  完成 20 s 时域，碰撞和运行错误均为 `0/54`。
- 规划器核心测试为 `27 passed`，ROS 包连同 lint 为 `30 passed`；两条原始
  失败轨迹及一个权重消融反例组成的固定闭环回归为 `3 passed`。

因此，“创新点二”现在可以准确表述为：**已经实现真正的转向—速度二维候选
统一评分，并针对已观测环绕失效完成了可复现修复验证**。这些有限结果仍不能
推出全局无环保证、任一算法绝对安全，或新算法在所有赛道都显著更优。

2026-07-23 增加的 MCO `300 s` 完整圈测试进一步验证了这个限制：三个算法在
seed `11、29、47` 下完整圈率均为 `0/3`。Battle 三次碰撞；Slash 两版虽均未
碰撞，却被 `no_feasible_trajectory` 长期停车卡住。完整口径、逐 seed 数据和
失败位置见 [MCO_FULL_LAP_REPORT.md](MCO_FULL_LAP_REPORT.md)。这说明当前联合
评分修复已经解决已知环绕吸引子，但尚未解决窄弯中的速度相关可行性与恢复问题。
seed 11 静态复算还发现：Joint 停车时单周期转向可达窗内无解，而全转角域存在
逃生弧；无解早退分支保持旧转角，使车轮无法在零速时逐周期转向逃生侧。

## 固定的三版算法

| 名称 | 实际载入方式 | 固定标识 |
|---|---|---|
| 原始 Battle | 直接动态载入原文件并执行原 `middle_line_callback()`，没有重写算法 | `battle_fast2_node.py` SHA-256 `0e348d4218b8cc...b69c` |
| Slash-MARC | 从 Git 对象库载入“先选转向、后独立定速度”的六个模块 | revision `e02768c147b65a3b9c74176b4a72e81f06dfdc7a` |
| Slash-MARC-Joint | 载入当前工作区修复后的二维 `(steering, speed)` 搜索 | 最终结果记录的核心文件组合 SHA-256 `5a168e7089d3108b...2260929` |

Battle 的 ROS 消息、日志和发布器只由无副作用的仿真容器替代；控制数值仍由原文件回调产生。每个回合都会重新构造 Battle 节点对象和 Slash planner，避免跨回合状态泄漏。

## 实验口径

- 仿真器：本机 F1TENTH Gym `0.2.1`，RK4 单轨车辆模型。
- 车辆动力学频率：`100 Hz`；规划与 LiDAR 频率：`10 Hz`。
- 车辆：轴距 `0.25 m`，尺寸 `0.56 × 0.36 m`，转角 `[-0.35, 0.40] rad`。
- 执行器：转向速率 `3.2 rad/s`，最大纵向加速度 `2.5 m/s²`，含 Gym 的两步转向延迟。
- LiDAR：1080 束，视场 `4.7 rad`，安装偏置 `x=0.27 m`，强度为空。
- Gym 略大于 `30 m` 的无回波哨兵先统一转换成 ROS `LaserScan` 规定的 `+Inf`；三个控制器收到相同合同的数据。
- 每张地图在参考线 `0、1/3、2/3` 三处起步，每处使用 seed `11、29、47`，每回合 `20 s`。
- Slash 两版都使用部署 YAML 的共有参数，而不是旧代码默认值；启动后的前 `1 s` 使用谨慎速度上限。
- 主对照把 Battle 执行速度也限制为 `1.2 m/s`，同时保留其原始速度输出；补充组让 Battle 使用原生速度。

这轮共有：

- 共同 `1.2 m/s` 上限：2 张地图 × 3 算法 × 3 起点 × 3 seed = **54 回合**；
- Battle 原生速度补充组：Spielberg 3 起点 × 3 seed = **9 回合**。

## 最终 `final_fixed` 共同速度上限结果

下表均为 `w=0.60` 最终重跑。`完成` 表示完成规定的 20 s 时域，不表示完成整圈。

### F1TENTH Gym `example_map`

| 算法 | 回合 | 碰撞 | 错误 | 完成 | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 转向 TV rad/s | 规划均值 ms | 规划 P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | 9 | 0/9 | 0/9 | 9/9 | **23.194** | **1.182** | **0.459** | **0.472** | 0.091 | 7.757 | **8.015** |
| Slash-MARC | 9 | 0/9 | 0/9 | 9/9 | 11.641 | 0.881 | 0.679 | 0.469 | 0.075 | 7.883 | 9.002 |
| Slash-MARC-Joint | 9 | 0/9 | 0/9 | 9/9 | 15.152 | 0.872 | 0.741 | 0.269 | **0.070** | **6.905** | 8.206 |

Joint 相对修复前提高 `6.554 m`（约 `76.2%`），相对顺序版提高 `3.511 m`
（约 `30.2%`）。它没有超过 Battle，也没有改善横向误差，因此这里的结论是
“已消除主导平均值的已知环绕失败并恢复有效进度”，而不是全面占优。

![Final fixed example-map comparison](results/final_fixed_example_common_1p2_20s/comparison.png)

### Spielberg

| 算法 | 回合 | 碰撞 | 错误 | 完成 | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 转向 TV rad/s | 规划均值 ms | 规划 P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | 9 | 0/9 | 0/9 | 9/9 | **23.974** | **1.182** | 0.139 | 0.729 | 0.053 | 7.861 | 8.039 |
| Slash-MARC | 9 | 0/9 | 0/9 | 9/9 | 21.725 | 1.082 | **0.102** | 0.831 | 0.029 | 7.779 | 8.600 |
| Slash-MARC-Joint | 9 | 0/9 | 0/9 | 9/9 | 21.548 | 1.072 | 0.103 | **0.909** | **0.027** | **6.649** | **7.542** |

Joint 相对顺序版少 `0.177 m`（约 `0.8%`），相对修复前少 `0.265 m`（约
`1.2%`），横向误差基本不变。该地图用于防退化检查：结构修复没有换来明显的
常规赛道性能崩塌，但也没有证明显著性能优势。

![Final fixed Spielberg comparison](results/final_fixed_spielberg_common_1p2_20s/comparison.png)

## 修复前基线：保留的失败证据

以下是结构修复前相同 20 s、相同起点、相同 seed 和 `1.2 m/s` 上限的结果，
保留用于追溯问题，而不是当前部署性能：

| 赛道 | 算法 | 碰撞 | 平均进度 m | 平均路程 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 规划 P95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| example | battle_fast2 | 0/9 | 23.194 | 23.693 | 1.182 | 0.459 | 0.472 | 8.021 |
| example | Slash-MARC | 0/9 | 11.641 | 17.664 | 0.881 | 0.679 | 0.469 | 9.706 |
| example | 旧 Joint | 0/9 | **8.598** | **16.991** | 0.847 | 0.746 | 0.447 | 7.514 |
| Spielberg | battle_fast2 | 0/9 | 23.974 | 23.693 | 1.182 | 0.139 | 0.729 | 8.072 |
| Spielberg | Slash-MARC | 0/9 | 21.725 | 21.711 | 1.082 | 0.102 | 0.831 | 8.554 |
| Spielberg | 旧 Joint | 0/9 | **21.813** | **21.822** | 1.088 | 0.102 | 0.919 | 7.037 |

旧 Joint 在 Spielberg 与顺序版基本打平，但在 `example_map` 上路程明显大于
净进度，并在两个起点反复进入满舵定圆环绕。这一跨地图差异正是后续根因分析
和固定回归的来源。

![Before-fix example-map failure](results/final_example_common_1p2_20s/comparison.png)

## 修复前 Joint 环绕的直接原因

修复前车辆执行器口径下，旧 Joint 表现为：

| 场景 | 平均进度 m | 平均路程 m | `+0.4 rad` 满舵占比 | 拟合环半径 |
|---|---:|---:|---:|---:|
| example segment 0 | **0.133** | 15.507 | **71.0%** | 约 0.629 m |
| example segment 1 | **6.998** | 15.999 | **51.7%** | 约 0.629 m |

这些回合的 stop 比例都是 0；车不是停住，而是在空旷区域持续绕圆。

旧联合评分在速度 `v=0.8 m/s`、联合时间窗 `T=1.0 s` 时，以 `vT=0.8 m`
处的预测航向计算 alignment。reactive 回退又会把方向提示限制在约
`1.35 rad`。最大转角对应：

\[
\kappa=\frac{\tan(0.4)}{0.25}=1.691\ \mathrm{m^{-1}},
\qquad
\Delta\psi=\kappa vT\approx1.353\ \mathrm{rad}.
\]

这与方向提示几乎精确相等，因此最大转角得到接近满分的方向一致性。同时：

\[
v^2|\kappa|=0.8^2\times1.691=1.083\ \mathrm{m/s^2}<1.2\ \mathrm{m/s^2},
\]

所以横向加速度硬门也允许这个组合。旧评分中的 executed progress 是局部圆弧
长度，不是沿局部出口的净前进；一旦上一指令变成 `0.4 rad`，保持该转角的
变化代价又为零，吸引子便会自我维持。

为了把“绕圈”变成可计算的判据，对每个回合取末 5 s，并同时要求：行驶距离
不少于 `3.0 m`、有向累计 yaw 的绝对值不少于 `1.5π`、弦长/路程不高于 `0.30`、
进度/路程不高于 `0.25`。结果为：

| Joint 版本 | `example_map` 末 5 s 稳定环绕 |
|---|---:|
| 修复前 | **6 / 9** |
| 最终 `w=0.60` | **0 / 9** |

这一定义只用于识别本次观测到的稳定圆环，不是所有局部死锁或环绕行为的完备
分类器。

## 联合评分修复摘要

修复没有引入地图、定位或跨周期位置回访状态，也没有改变碰撞、硬 TTC、当前
速度横向加速度、转角可达窗口和速度上升斜率等硬门槛。它修改的是硬约束集合
内部的联合效用排序。

首先，每条转角行的方向和居中项都在固定空间导向距离评价：

\[
s_i^g=\min(d_i^{free},1.20\ \mathrm{m})
\]

同一转角行的所有速度档共享该点，方向项不再包含
\(\kappa_i v_{ij}T\approx\theta_h\) 的速度—提示共振。对每个真实短时弧长

\[
s_{ij}=\min(d_i^{free},v_{ij}T)
\]

直接用恒曲率解析式计算执行端点 \(p_{ij}^e=(x_{ij}^e,y_{ij}^e)\)，而不是用
离散轨迹上的近似点。令 \(c\) 为 corridor confidence，局部出口投影方向为：

\[
u(c)=\frac{(1-c)(1,0)+c(\cos\theta_h,\sin\theta_h)}
{\|(1-c)(1,0)+c(\cos\theta_h,\sin\theta_h)\|}
\]

执行进度改为净位移投影：

\[
E_{ij}=\operatorname{clip}
\left(\frac{u(c)^Tp_{ij}^e}{v_{cap}T},0,1\right)
\]

再加入预测 yaw sweep 和由转弯需求调制的横向加速度利用率：

\[
Y_{ij}=\operatorname{clip}
\left(\frac{|\kappa_i s_{ij}|}{1.20},0,1\right)
\]

\[
G(\theta_h)=\operatorname{clip}
\left(\frac{|\theta_h|-0.20}{0.60},0,1\right),\qquad
L_{ij}=\operatorname{clip}
\left(\frac{v_{ij}^2|\kappa_i|}{a_{y,max}},0,1\right)
\]

最终评分为：

\[
J_{ij}=0.7P_i+2.0E_{ij}+1.2A_i+0.8C_i
+0.6cQ_i-0.35D_i-0.15K_i-0.20Y_{ij}
-0.60G(\theta_h)L_{ij}
\]

固定空间评价消除了这次失败中的 \(vT=\theta_h\) 代数共振，净进度不再把绕
一圈的弧长当作持续前进；\(Y_{ij}\) 和随 \(v^2\) 变化的 \(L_{ij}\) 使同一转角
行内的不同速度档得到不同效用。因此速度维没有退化成“总选该行最高速度”。
这些局部修改仍不提供全局无环保证。

## 横向软代价权重消融

下表只比较已经完成上述结构修复的评分，`w` 是
\(G(\theta_h)L_{ij}\) 的系数；不是修复前旧评分。进度均来自 `example_map`
的 3 个赛段 × 3 个 seed；“内部速度档”是明确选择低于该转角行速度上限的次数。

| `w` | segment 0 平均 / 最差 m | segment 1 平均 / 最差 m | segment 2 平均 / 最差 m | 全局平均 / 最差 m | 内部速度档 | 稳定环绕 |
|---:|---:|---:|---:|---:|---:|---:|
| **0.60** | **13.197 / 13.197** | **13.930 / 13.396** | 18.328 / 17.395 | **15.152 / 13.197** | 8 | **0/9** |
| 0.80 | 13.396 / 13.197 | 13.396 / 13.197 | 18.395 / 17.795 | 15.063 / 13.197 | 9 | 0/9 |
| 0.90 | 9.331 / 3.399 | 13.130 / 12.797 | **18.595 / 17.795** | 13.685 / 3.399 | 61 | 0/9，存在近环绕 |
| 1.00 | 9.797 / 4.399 | 12.863 / 12.197 | **18.595 / 17.795** | 13.752 / 4.399 | 70 | **1/9** |

权重越大并不等于越安全：过强的横向软代价会跨过离散候选决策边界，转而进入
另一条局部闭环。`w=0.60` 在 9/9 回合不触发稳定环绕判据、全局平均进度最高，
并保留了内部速度档选择；Spielberg 的最终防退化结果也在可接受范围内，因此
选为部署值。`segment_0/seed=11` 能检出 `w=0.90/1.00` 的残余缺陷，已额外固化
为回归用例。

## Battle 原生速度补充组

Spielberg 上 Battle 原始指令最高达到约 `2.70 m/s`，原生组结果为：

| 回合 | 碰撞率 | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m |
|---:|---:|---:|---:|---:|---:|
| 9 | 0/9 | 47.819 | 2.369 | 0.134 | 0.507 |

这说明 Battle 在当前宽、静态、短时赛道样本中并没有表现出碰撞，不能为了突出新算法而把它写成“仿真失败”。但它的高速度与 Slash 的 `1.2 m/s`上限不是同一工作点，因此该组不能直接用于证明路径算法优劣；还需要窄弯、盲弯、错位障碍和故障注入下的安全—效率曲线。

## 当前能下和不能下的结论

可以下的结论：

1. 三版算法均可在同一闭环动力学仿真中运行，适配器与结果文件已固化。
2. 修复前 Joint 的定圆局部最优可重复，并由解析上的 \(vT=\theta_h\) 共振解释；
   它不是进度指标或 Gym 完赛判定造成的假象。
3. 最终评分在两个原始失败用例、一个权重消融反例和 9 个 `example_map` 正式
   回合中均未再触发稳定环绕判据。
4. `example_map` 上 Joint 平均进度高于修复前自身和顺序版；Spielberg 上相对
   顺序版差约 `0.8%`，说明已通过这一有限的防退化检查，但不能说明显著占优。
5. 最终 Joint 仍出现 8 次明确的内部速度档选择；解析净进度、yaw sweep 和
   \(v^2|\kappa|\) 软代价共同证明速度档实际参与效用排序，而非附加在转向选择
   之后的单独限幅。
6. 最终 Joint 的规划 P95 在 example 和 Spielberg 分别比顺序版低约
   `0.80 ms` 和 `1.06 ms`；当前向量化实现没有引入计算退化。

本轮不能下的结论：

1. 不能用 0 次碰撞宣称任一算法安全性更高；场景太宽、样本太少。
2. 不能从 `0/9` 稳定环绕外推为全局无环保证；当前规划器仍是无全局状态的
   局部反应式方法。
3. 不能把 planner-core 仿真当成完整部署验证；arm、freshness、mux、watchdog、
   applied-feedback 和 fault latch 未在本轮闭环内运行。
4. 不能把这 54 个短回合直接作为硕士论文最终实验；尚缺完整跑圈、定制冲突场景、初始偏差网格、延迟/丢点/故障和统计检验。

完整 ROS 的 arm、mux、watchdog 和 applied-feedback 安全链明确不属于本次三算法
性能对照。这里的 `0/54` 碰撞/错误只描述 planner-core 仿真，不能作为安全链
端到端正确性的证据。

## 后续实验顺序

1. 扩展到完整跑圈、更多地图、更多 seed 和初始横向/航向偏差网格，并报告
   置信区间而非只报均值。
2. 增加窄弯、盲弯、错位障碍和低净空场景，绘制碰撞率—进度—横向误差曲线。
3. 对固定空间前视、净进度、yaw sweep 和横向软代价分别做结构消融，区分各项
   的独立贡献。
4. 另开系统级实验验证完整 ROS 安全链的来源切换、超时、乱序、丢包和 watchdog
   停车；该实验不能由本报告的 planner-core 结果替代。
5. 只有扩大样本后仍出现同类局部闭环，才考虑加入跨周期实际 yaw 或位置回访
   状态；加入前需同时验证合法长弯不会被误罚。

## 文件与复现

- 仿真入口：[run_three_way_benchmark.py](run_three_way_benchmark.py)
- 绘图入口：[plot_benchmark.py](plot_benchmark.py)
- 固定闭环回归：[test_joint_orbit_regression.py](test_joint_orbit_regression.py)
- MCO 完整圈报告：[MCO_FULL_LAP_REPORT.md](MCO_FULL_LAP_REPORT.md)
- 单圈判据测试：[test_benchmark_progress.py](test_benchmark_progress.py)
- 理论与当前评分：[Slash-MARC.md](../Slash-MARC.md)
- 最终 example_map 共同上限结果：[REPORT.md](results/final_fixed_example_common_1p2_20s/REPORT.md)
- 最终 Spielberg 共同上限结果：[REPORT.md](results/final_fixed_spielberg_common_1p2_20s/REPORT.md)
- 修复前 example_map 结果：[REPORT.md](results/final_example_common_1p2_20s/REPORT.md)
- 修复前 Spielberg 结果：[REPORT.md](results/final_spielberg_common_1p2_20s/REPORT.md)
- `w=1.00` example_map 消融结果：[REPORT.md](results/ablation_w1_example_common_1p2_20s/REPORT.md)
- `w=1.00` Spielberg 消融结果：[REPORT.md](results/ablation_w1_spielberg_common_1p2_20s/REPORT.md)
- Battle 原生速度结果：[REPORT.md](results/final_spielberg_battle_native_20s/REPORT.md)

复现最终两张地图主对照：

```bash
cd /home/jetson/slash_ws
NUMBA_CACHE_DIR=/tmp/slash_marc_numba_cache \
PYTHONDONTWRITEBYTECODE=1 \
python3 simulation/run_three_way_benchmark.py \
  --track example \
  --scenario-set segments \
  --duration 20 \
  --seeds 11,29,47 \
  --battle-speed-cap 1.2 \
  --output-dir simulation/results/final_fixed_example_common_1p2_20s

NUMBA_CACHE_DIR=/tmp/slash_marc_numba_cache \
PYTHONDONTWRITEBYTECODE=1 \
python3 simulation/run_three_way_benchmark.py \
  --track spielberg \
  --scenario-set segments \
  --duration 20 \
  --seeds 11,29,47 \
  --battle-speed-cap 1.2 \
  --output-dir simulation/results/final_fixed_spielberg_common_1p2_20s

python3 simulation/plot_benchmark.py \
  simulation/results/final_fixed_example_common_1p2_20s
python3 simulation/plot_benchmark.py \
  simulation/results/final_fixed_spielberg_common_1p2_20s
```

算法与固定轨迹回归：

```bash
PYTHONPATH=src/slash_navigation/roboracer_china_2025 \
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q \
  src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py

PYTHONPATH=src/slash_navigation/roboracer_china_2025 \
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q \
  simulation/test_joint_orbit_regression.py
```

当前两条命令的结果分别为 `27 passed` 和 `3 passed`；另经 `colcon test`
验证 ROS 包连同 copyright/flake8/pep257 为 `30 passed`。闭环回归固定
`segment_0/seed=29`、`segment_1/seed=29` 两个原始失败轨迹，以及用于检出
过强软代价残余环绕的 `segment_0/seed=11`。

## 局限

本报告已经覆盖失败复现、针对性修复、消融和小样本闭环防退化，但仍不是最终
论文实验。F1TENTH Gym 的墙体碰撞与轮胎模型、LiDAR 噪声、实车执行器和实际
地面附着仍有差距；前向最小量测也不等同于真值车体净空。当前轨迹只有 20 s，
地图和 seed 数量有限，也没有独立统计显著性检验。正式论文还应按上节扩大规划
性能实验，并另做完整 ROS 安全链的系统级超时与故障试验。
