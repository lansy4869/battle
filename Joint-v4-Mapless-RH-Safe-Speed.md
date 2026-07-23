# Joint v4 × Mapless-RH：面向实车的安全提速整合

> **状态：** 已写入当前生产配置，默认保持未解锁  
> **日期：** 2026-07-23  
> **外部来源快照：** `lansy4869/battle` 的 `Mapless-RH` 分支，
> 审计提交 `d6af2dc5c48431f5b67ef03636a48b0d88403491`

## 1. 结论

本次没有把 Mapless-RH 控制器整体移植到实车栈，而是只吸收了它最有价值的
思想：**速度应由前方可见距离、系统延迟、制动能力和曲率共同限制**。这一思想
被放回 Joint v4 原有的 \((\delta,v)\) 二维联合格点中，并增加“机会式高速许可”
状态机。

最终生产策略是：

- 默认仍按 `0.60 / 0.80 / 1.20 m/s` 的谨慎、低置信度、正常上限工作；
- 只有连续 3 帧同时满足高置信度、低航向偏差、低曲率、完整预测视野和附加
  净空的转角行，才可使用 `2.00 m/s` 绝对上限；
- 任意一帧出现转弯提示、观测不确定或预测前缀不足，立即撤销高速许可；
- 每个 \((\delta,v)\) 候选都受延迟—制动距离硬上限约束；
- 保留 Slash-MARC 原有的车体包络、转角/速度联合评分、停止恢复、arm、mux、
  watchdog 和 applied-feedback 软件安全链；
- `armed_on_start: false` 未改变，本次没有启动实车或给底盘解锁。

在当前 MCO planner-core 仿真口径下，新版本 3/3 完圈、0 碰撞，平均圈时从
原 Joint v4 的 `276.19 s` 降到 `202.71 s`，缩短 `26.60%`。在共同
`2.00 m/s` 执行上限下，原始 Battle 3/3 在约 `72.07 m` 处碰撞，因而没有
可比较的有效圈时。

这说明当前版本在这组 MCO 测试中同时改善了有效圈速和完圈可靠性，但**不能**
由此推出实车绝对安全。实车使用前仍必须测出最差制动减速度和端到端延迟，
再用实测保守值替换当前参数。

## 2. Mapless-RH 为什么快

审计来源：

- [Mapless-RH 分支](https://github.com/lansy4869/battle/tree/Mapless-RH)
- [高速候选入口](https://github.com/lansy4869/battle/blob/Mapless-RH/src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_rh_highspeed_node.py)
- [自适应速度调度器](https://github.com/lansy4869/battle/blob/Mapless-RH/src/slash_navigation/roboracer_china_2025/roboracer_china_2025/adaptive_speed_scheduler.py)
- [MCO 高速圈配置](https://github.com/lansy4869/battle/blob/Mapless-RH/src/slash_sim/vda_rhp_benchmark/config/cases/mco_mapless_rh_highspeed_lap.yaml)

高速入口本身只有一层薄包装：关闭 Battle 每帧 `print`，然后继续运行
`BattleVehicleNode`。主要方向决策仍来自 Battle，其速度基础式可写为：

\[
v_B =
s_B\left[
0.3\exp\left(-\operatorname{clip}(|\delta_B|,0,0.5)\right)+0.7
\right]r_v
\]

其中高速 MCO 配置把 `base_speed_scale` 从常用的 `1.50` 提到 `1.65`，
并把命令、调度器和仿真上限放宽到 `3.20 m/s`。在原 Battle
`speed_rate=1.8` 的峰值条件下，基础指令理论峰值会由约 `2.70` 增到
`2.97 m/s`。

Mapless-RH 的自适应调度器再计算几类速度帽：

\[
v_{\kappa}=\sqrt{\frac{a_{y,\max}}{\max(|\kappa|,\epsilon)}}
\]

\[
d_{\mathrm{stop}}(v)
=v\tau+\frac{v^2}{2a_b}
\]

\[
v_{\mathrm{stop}}
=-a_b\tau+\sqrt{(a_b\tau)^2+2a_b d_{\mathrm{room}}}
\]

然后对 Battle 已选出的速度做 cap-only 限制。它之所以在 MCO 快，核心不是
“更聪明地联合选择方向和速度”，而是：

1. Battle 本身给出较激进的方向和速度；
2. 绝对速度上限提高到 `3.20 m/s`；
3. 仿真假设 `5 m/s²` 安全制动、`7 m/s²` 紧急制动以及较高横向加速度；
4. 速度调度器通常只削顶，不能把低速 Battle 指令主动提升到更优高速候选；
5. 正式高速 MCO 配置关闭了 reachability core 和 shield。

该分支文档报告的单次 MCO 首圈为 `84.04000092 s`，冻结 Battle 基线为
`85.59999847 s`。这是该分支内的报告值；对应的完整原始证据在当前审计快照中
不齐全，且不是独立多 seed 统计，因此本项目不把它当作可以直接复现的实车
安全证据。

## 3. 被拒绝的部分

### 3.1 不采用直接高速 Battle 发布

Mapless-RH 高速入口继续由 Battle 节点直接发布控制命令。它没有 Slash-MARC
当前部署所要求的：

- 默认未解锁；
- fresh scan、odom 和 applied-feedback 启动握手；
- 来源切换后的自身零速重获；
- 独立 post-mux watchdog；
- 发布者失联后的持续零速保持；
- shutdown 最终零命令。

因此没有把该 ROS 发布结构合并进生产启动链。

### 3.2 不采用仿真制动能力

Mapless-RH 的典型高速配置使用：

- 安全减速度 `5.0 m/s²`；
- 紧急减速度 `7.0 m/s²`；
- 最大减速命令 `5.0 m/s²`。

这些值对未完成轮胎、地面、电池、VESC、传动和负载最差工况测试的实车过于
乐观。当前 Joint v4 先使用明显更保守的 `1.50 m/s²`，但它仍只是待实测确认
的部署假设，不是车辆铭牌保证。

### 3.3 不采用错误或不一致的车辆几何

Mapless-RH 根配置中存在 `reachability_wheelbase: 0.33`。正式高速 manifest
虽把 reachability 参数覆盖为 `0.25 m`，但主 reachability 又被关闭；实际
自适应调度路径读取的另一组 `shield_wheelbase` 仍可能保持 `0.33 m`，与
`0.25 m` 车辆契约不一致。若用 `0.33 m` 预测同一个转角，会低估约 `24.2%`
的曲率，并放宽曲率速度上限。

当前部署继续使用：

\[
L=0.25\ \mathrm m,\qquad
\delta\in[-0.35,0.40]\ \mathrm{rad}
\]

该转角范围也位于当前舵机标定推得的近似物理范围
`[-0.387, 0.437] rad` 内。没有采用 Mapless-RH 配置中的
`\pm0.4189 rad` 或其他更宽转角范围。

### 3.4 不采用短提交前缀作为高速安全证明

Mapless-RH 部分调度逻辑只检查有限足迹点和较短 committed prefix。高速时，
制动距离可能明显长于已检查前缀；若再把减速命令按斜率缓慢下降，计算出的
“安全目标速度”也不一定能在当前周期立刻成为硬上界。

当前实现要求高速行的恒曲率轨迹具有完整动态预测距离，并把制动根直接作为
每个候选的硬 cap；安全目标不会被“减速斜率”重新抬高。

### 3.5 不采用仿真专用的最小恢复速度

Mapless-RH 的一些恢复配置允许将低目标速度抬到固定最小速度。真实狭窄区域中，
这种“为了不断走而抬速”会破坏可见距离和制动余量的语义。

当前 Joint v4 只在车辆接近停止时保留原有 `0.10 m/s` creep/两段恢复，并
继续受几何、可见前缀和状态门控；正常高速逻辑不能调用该恢复层抬速。

## 4. 吸收后的数学模型

### 4.1 保守当前速度

实车加速时 odom 可能滞后于已下发命令，因此制动检查使用：

\[
v_k^{cur}
=\max\left(|v_k^{odom}|,\max(v_{k-1}^{cmd},0)\right)
\]

这不是底盘物理状态观测器，但能避免“刚下发较高速度、odom 尚未跟上”时用过低
速度计算停车距离。

### 4.2 延迟—制动硬证书

对转角行 \(i\)，先扣除可见余量：

\[
d_i^u=\max(0,d_i^{free}-m_{vis})
\]

生产值：

\[
m_{vis}=0.22\ \mathrm m,\quad
\tau=0.20\ \mathrm s,\quad
a_b=1.50\ \mathrm{m/s^2}
\]

当前行必须满足：

\[
v_k^{cur}\tau+
\frac{(v_k^{cur})^2}{2a_b}
\le d_i^u
\]

否则整行速度上限置零。候选速度还必须满足：

\[
v\tau+\frac{v^2}{2a_b}\le d_i^u
\]

求正根得到：

\[
v_i^{brake}
=-a_b\tau+
\sqrt{(a_b\tau)^2+2a_b d_i^u}
\]

这个上限与原有可见前缀、TTC、横向加速度和命令上升窗口共同取最小值：

\[
v_i^{limit}=\min
\left(
v_{cap,i},
v_i^{vis},
v_i^{brake},
v_i^{lat},
v_i^{acc}
\right)
\]

这里的“证书”只表示：在恒定延迟、至少达到 \(a_b\) 的纵向减速度、静态障碍、
当前离散扫描前缀和运动学轨迹假设下，标量停车距离不超过已知自由距离。
它不是连续空间避碰或实车闭环稳定性的形式化证明。

### 4.3 机会式高速许可

高速许可不全局放宽所有候选，只作用于满足下列条件的转角行：

\[
\begin{aligned}
c_k &\ge 0.60\\
|\theta_{h,k}| &\le 0.35\ \mathrm{rad}\\
d_i^{free} &\ge H_k-\frac{\Delta s}{2}\\
q_i^{clear} &\ge 0.12\ \mathrm m\\
|\kappa_i| &\le0.35\ \mathrm{m^{-1}}\\
\text{cautious}_k&=\mathrm{false}
\end{aligned}
\]

其中 \(H_k\) 是随当前速度增长的完整空间预测距离，`\Delta s=0.04 m`。
`q_i^{clear}` 是当前两圆车体/膨胀模型得到的额外离散净空，不是车体中心到墙
的距离。

若当前至少一行满足条件，连续计数增加；计数达到 3 帧后进入高速状态：

\[
z_k^{fast}=
\begin{cases}
1,&E_k\land n_k\ge3\\
0,&\neg E_k
\end{cases}
\]

进入需要持久性，退出不设迟滞。这样可过滤单帧开阔误判，同时确保弯道或不确定
观测出现后不会继续持有旧高速许可。

### 4.4 分层速度帽

生产速度帽为：

\[
v_i^{mode}=
\begin{cases}
0.60,&\text{谨慎/动态异常}\\
0.80,&c_k<0.55\\
2.00,&z_k^{fast}=1\land i\in\mathcal E_k\\
1.20,&\text{其他正常行}
\end{cases}
\quad\mathrm{m/s}
\]

即 `2.00 m/s` 是条件式绝对上限，不是新的巡航下限。所有速度仍由 Joint v4
在同一 \((\delta,v)\) 评分矩阵内选择，并保留 `0.80 m/s²` 命令加速窗口。

## 5. 为什么先把“全局提速版”判为失败

第一次尝试直接把所有高置信度正常行放宽到较高速度帽。它在 seed 11 完圈，
但多 seed 回归暴露出分支稳定性问题：

| Seed | 结果 | 关键现象 |
|---:|---|---|
| 11 | `191.07 s` 完圈 | 表面上很快 |
| 29 | `340 s` 超时 | 仅到 `158.84 m`，大量无可行帧 |
| 47 | `340 s` 超时 | 最终净进度 `-0.66 m`，发生反向循环 |

这组失败结果保存在：
`simulation/results/jointv4_mapless_rh_safe_speed_mco_3seeds/`。

因此最终方案没有把“seed 11 更快”当作调参成功，而是恢复正常/低置信度速度帽，
只在有完整高速证据的行上临时释放 `2.00 m/s`。

## 6. 最终 MCO 结果

正式结果目录：
`simulation/results/jointv4_safe_fast_v2_mco_3seeds/`。

共同条件：

- 地图 `mco`，参考线长 `178.944 m`；
- 物理步长 `0.01 s`，控制周期 `0.10 s`；
- seeds `11 / 29 / 47`；
- 同一车辆模型：轴距 `0.25 m`、宽 `0.36 m`、
  转角 `[-0.35,0.40] rad`；
- Battle 与 Joint 都施加 `2.00 m/s` 执行上限；
- 只运行规划器核心，没有启动 ROS 硬件、arm、mux 或 watchdog。

### 6.1 最终单回合

| 控制器 | Seed | 结果 | 时间 | 平均实速 |
|---|---:|---|---:|---:|
| Battle | 11 | `72.07 m` 碰撞 | `35.28 s` | `1.931 m/s` |
| Battle | 29 | `72.07 m` 碰撞 | `35.29 s` | `1.931 m/s` |
| Battle | 47 | `72.07 m` 碰撞 | `35.25 s` | `1.932 m/s` |
| 安全提速 Joint v4 | 11 | 完圈，无碰撞 | `200.17 s` | `0.902 m/s` |
| 安全提速 Joint v4 | 29 | 完圈，无碰撞 | `200.20 s` | `0.902 m/s` |
| 安全提速 Joint v4 | 47 | 完圈，无碰撞 | `207.76 s` | `0.876 m/s` |

### 6.2 相对原 Joint v4

| 指标 | 原 Joint v4 | 安全提速版 | 变化 |
|---|---:|---:|---:|
| 完整圈率 | `3/3` | `3/3` | 保持 |
| 碰撞 | `0/3` | `0/3` | 保持 |
| 平均圈时 | `276.19 s` | `202.71 s` | `-26.60%` |
| 平均实速 | `0.693 m/s` | `0.894 m/s` | `+28.94%` |
| 平均横向误差 | `0.268 m` | `0.170 m` | `-36.5%` |
| 横向误差 P95 | 原结果统计值 | 降低约 `38.5%` | 改善 |
| 转向总变差率 | `0.115 rad/s` | `0.086 rad/s` | `-25.0%` |
| 最差前向量测 | `0.222 m` | `0.326 m` | `+47.2%` |
| 停车占比 | 约 `2.13%` | `0.083%` | `-96.1%` |
| 规划均值 / P95 | `9.99 / 12.14 ms` | `9.30 / 10.40 ms` | 未恶化 |

高速许可在三回合中只激活约 `14.7%～18.7%` 的控制帧；激活帧平均指令约
`1.49～1.53 m/s`，峰值 `2.00 m/s`。圈时改善来自有限直道机会，而不是整圈
取消安全上限。

Battle 的碰撞前平均速度仍明显更高，但它没有有效圈。因此准确结论是：
**安全提速 Joint v4 在这组 MCO 测试中有有效且更快的完赛结果；不能宣称它的
瞬时或碰撞前平均速度高于 Battle。**

## 7. 软件验证

已通过：

- 规划器、applied gate 和安全提速单元/回归测试：`58 passed`；
- ROS 包测试：`54 tests, 0 failures`；
- `colcon build --packages-select roboracer_china_2025 --symlink-install`；
- MCO 三 seed 完整圈：`3/3`，碰撞 `0/3`；
- 高速许可进入持久性、转弯立即退出、制动正根和当前状态 fail-closed 测试；
- benchmark trace 增加 `fast_cap_active`，便于复核高速帧。

本轮没有完成：

- 真车轮胎/地面/电池最差工况制动标定；
- LiDAR、USB/串口、odom、mux、planner 进程故障的端到端动态注入；
- VESC 实际速度和舵机实际角度的独立传感反馈闭环；
- 多地图、多个起点和统计置信区间；
- 动态障碍或多车交互测试。

`/safety/applied_envelope` 表示 watchdog 已发布的最终命令及来源所有权，不等于
轮速、舵角传感器证明底盘已经准确执行该命令。

## 8. 实车部署前置条件

当前生产配置仍是 `armed_on_start: false`。在完成以下步骤前，不应直接把
`2.00 m/s` 当作已验证实车速度：

1. 架空车轮或拆除动力条件下验证转角符号、零速、急停、遥控接管和 shutdown；
2. 在低附着、低电压和最大负载条件下，从多个速度测量“命令为零后”的
   端到端停车距离；
3. 用第 1 百分位或更保守的有效减速度作为 `braking_deceleration`，不要使用
   平均减速度；
4. 测量 scan 时间戳到 `/ackermann_cmd` 发布、再到底盘建立制动力的尾延迟，
   用高分位上界作为 `control_delay_s`；
5. 若实测最差减速度低于 `1.50 m/s²`，必须下调 YAML；若尾延迟高于
   `0.20 s`，必须上调 YAML；
6. 先将 `speed_cap` 临时设回 `1.20 m/s`，完成 watchdog 失联、scan/odom
   超时、teleop 抢占和来源恢复测试；
7. 按 `1.20 → 1.40 → 1.60 → 1.80 → 2.00 m/s` 分级放开，每级保存 rosbag，
   检查最小净空、停车距离、横摆残差、转向饱和和 `fast_cap_active`；
8. 任一故障不能在 watchdog 截止时间内形成持续零速输出，或出现实际制动能力
   低于配置假设时，停止升速并回退参数。

对于实车，安全参数的方向是：

- `braking_deceleration` 越小越保守；
- `control_delay_s` 越大越保守；
- `visibility_margin` 越大越保守；
- `fast_min_clearance`、`fast_min_confidence` 和 `fast_enter_frames` 越大，
  高速许可越难获得；
- `fast_max_heading`、`fast_max_curvature` 和 `speed_cap` 越小越保守。

## 9. 源码映射

| 内容 | 文件 |
|---|---|
| 延迟制动证书、高速许可和联合速度行 | `src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/curvature_lattice.py` |
| 参数组合与结果透传 | `src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/planner.py` |
| ROS 参数和诊断 `fast_cap_active` | `src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive_node.py` |
| 生产参数 | `src/slash_navigation/roboracer_china_2025/config/mapless_reactive.yaml` |
| 单元与状态机测试 | `src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py` |
| MCO 执行与 trace | `simulation/run_three_way_benchmark.py` |
| 最终机器可读结果 | `simulation/results/jointv4_safe_fast_v2_mco_3seeds/results.json` |
| 最终自动报告 | `simulation/results/jointv4_safe_fast_v2_mco_3seeds/REPORT.md` |

## 10. 论文表述边界

适合写成：

> 在速度—转角联合曲率格点中，引入基于观测置信度、完整预测前缀、路径净空和
> 曲率的机会式高速可行域，并以进入持久、退出即时的状态机抑制单帧误释放；
> 同时利用含系统延迟的停车距离正根对每个联合候选实施硬速度约束。

需要谨慎：

- 延迟—制动形式本身是已有安全速度包络思想，不应单独宣称原创；
- 可主张的组合贡献是它与 Joint v4 联合候选、观测门控、非对称持久状态和
  fail-locked 部署链的具体耦合；
- 当前证据支持单地图三 seed 的仿真有效性，不支持实车形式化安全；
- 在完成动态故障注入和实车制动标定前，论文应使用“面向实车的保守部署设计”
  或“仿真验证的安全提速机制”，不能使用“已保证实车无问题”。
