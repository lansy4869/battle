# Slash-MARC：理论依据、当前实现与安全边界

> **状态：** 当前部署实现说明（2026-07-23）  
> **全称：** Mapless Ackermann Reactive Corridor  
> **平台：** Jetson Orin NX、ROS 2 Foxy、Livox MID360、VESC 6.5

本文是 Slash-MARC 当前代码和部署参数的理论说明。文中的“保守”“可行”
和“失效闭锁”只表示下文明确列出的软件性质，不等于经过形式化证明的整车
无碰撞保证。历史设计过程见
[MAPLESS_REACTIVE_REDESIGN.md](MAPLESS_REACTIVE_REDESIGN.md)，如两者冲突，
以本文、生产 YAML 和源码为准。

## 1. 目标与适用范围

Slash-MARC 是面向 Ackermann 小车的无图局部反应式规划器。它不读取预建
地图、全局定位、参考圈或赛道宽度文件，而是在每个 LaserScan 周期重新完成：

```text
LaserScan 归一化
  -> 保守空间滤波与开口延迟释放
  -> Disparity 边缘扩展
  -> Battle 等价开口方向提示（部署）/ 走廊-gap 提示（消融）
  -> 单步转角命令窗口
  -> (转角, 速度) 二维联合候选
  -> 两圆车体包络碰撞检查和速度硬约束
  -> 恒曲率无解时的两段曲率低速恢复
  -> ROS 健康门控
  -> mux 原子命令包络
  -> 独立稳态时钟 watchdog
  -> applied envelope 所有权/零速重获握手
  -> VESC
```

当前范围是单车、局部静态赛道边界和静态障碍。它不解决全局赛车线、动态
目标跟踪、超车决策、轮胎极限控制或全局完备性。

系统仍需要一次性的传感器外参、轴距、速度换算和转向换算。因此准确表述是：

> 无需预建地图、参考圈和逐赛道调参，但需要车辆与传感器基础标定。

## 2. 坐标、模型与输入

车辆局部坐标系采用 \(x\) 向前、\(y\) 向左、航向角 \(\psi\) 逆时针为正。
主要符号如下：

- \(L\)：轴距；
- \(\delta\)：前轮等效转角；
- \(\kappa\)：路径曲率；
- \(v\)：纵向速度；
- \(r_i,\theta_i\)：第 \(i\) 束激光的距离和角度。

激光角度完全来自消息元数据：

\[
\theta_i=\theta_{\min}+i\Delta\theta
\]

传感器平面外参 \((x_s,y_s,\psi_s)\) 将激光端点变换到 `base_link`：

\[
p_i=
\begin{bmatrix}
x_s+r_i\cos(\theta_i+\psi_s)\\
y_s+r_i\sin(\theta_i+\psi_s)
\end{bmatrix}
\]

实现见
[scan_model.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/scan_model.py)
和
[planner.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/planner.py)。

## 3. LaserScan 的保守处理

### 3.1 距离语义

输入束先归一化为：

\[
\bar r_i=
\begin{cases}
\operatorname{clip}(r_i,r_{\min},r_{\max}), & \text{范围内有限回波}\\
\min(r_{\mathrm{cap}},r_{\max}), & r_i=+\infty\\
r_{\min}, & \text{NaN、负无穷或其他非法值}
\end{cases}
\]

其中 `no_return_cap=2.5 m`，所以无回波不会被解释成量程上限内全部自由。
规划器同时要求：

\[
f_{\mathrm{invalid}}\le0.35,
\qquad
f_{\mathrm{hit}}\ge0.02
\]

全 NaN 和全无回波扫描都会输出零速。

### 3.2 三束保守中值

对每束计算三束中值：

\[
m_i=\operatorname{median}(\bar r_{i-1},\bar r_i,\bar r_{i+1})
\]

输出采用：

\[
r_i^s=\min(\bar r_i,m_i)
\]

因此有 \(r_i^s\le\bar r_i\)：滤波可以封闭孤立的远距离空洞，但不会用邻束
更远的距离覆盖当前新出现的近障碍。

### 3.3 开口延迟释放

新近障碍立即接受；如果某束突然变远，则需连续两帧一致后才释放旧的较近
距离。这是非对称时间迟滞，不是障碍跟踪器。扫描束数或角度结构变化时历史
状态会重置。

## 4. Disparity 几何扩展

相邻束满足

\[
|r_{i+1}-r_i|\ge\Delta r_{\mathrm{jump}}
\]

时视为深度边缘。令近侧距离为 \(d\)，额外边缘缓冲为 \(R\)，覆盖半角和束数为：

\[
\beta=\arcsin\left(
\min\left(\frac{R}{\max(d,R)},1\right)\right)
\]

\[
N=\max\left(1,\left\lceil\frac{\beta}{|\Delta\theta|}\right\rceil\right)
\]

随后沿远侧方向把 \(N\) 束覆盖为近侧距离。该操作满足：

\[
r_i^{\mathrm{expanded}}\le r_i^{\mathrm{input}}
\]

生产配置的 `inflation_radius=0.12 m` 是车体碰撞检查之外的额外边缘缓冲，
不是完整车宽。实现见
[disparity.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/disparity.py)。

该步骤依赖相邻束深度突变，并不等价于完整二维 Minkowski 膨胀，也没有包含
运动畸变、测距方差和外参误差。

## 5. 软方向提示

方向模块只产生软提示 \(\theta_h\)，不能直接宣布轨迹安全、决定速度或绕过
第 7、8 节的车体包络与联合约束。

### 5.1 局部走廊

有限命中点按索引间隔和欧氏距离断开为线段，在左右两侧分别选择具有足够
前向跨度的边界，并拟合：

\[
y_L(x)=a_Lx^2+b_Lx+c_L,
\qquad
y_R(x)=a_Rx^2+b_Rx+c_R
\]

共同可见区间的宽度为：

\[
w(x)=y_L(x)-y_R(x)
\]

走廊置信度由前向覆盖与宽度标准差构成：

\[
c_{\mathrm{coverage}}=
\min\left(1,\frac{x_{end}-x_{start}}{1.5}\right)
\]

\[
c_{\mathrm{consistency}}=
\max\left(0,1-\frac{\sigma_w}{0.6}\right)
\]

\[
c_{\mathrm{corridor}}=
\operatorname{clip}
(c_{\mathrm{coverage}}c_{\mathrm{consistency}},0,1)
\]

它是经验质量指标，不是经过标定的概率。

### 5.2 Gap 回退与融合消融

在扩展后的扫描中提取连续可行 gap，综合角宽、距离 70% 分位数、上一帧方向
连续性和向前偏好评分。`fused_corridor_gap` 消融模式的最终提示为：

\[
\theta_h=
c_{\mathrm{corridor}}\theta_c+
(1-c_{\mathrm{corridor}})\theta_g
\]

该模式实现见
[corridor.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/corridor.py)。
该凸组合不保证全局最短、最快或无振荡。

### 5.3 当前部署的 Battle 等价开口提示

MCO 多 seed 闭环表明，上述凸融合对连续 S 弯的分支时序过于敏感。因此生产
参数 `direction_mode=battle_opening` 使用一个纯 NumPy、无 ROS 的状态化开口
提示器。它等价提取自用户提供的 `battle_fast2_node.py` 中与方向有关的扫描
采样、饱和开口选择、过渡状态和 PD 转向链；速度、发布、日志和仿真中未激活
的强度动态障碍分支均未继承。该提取用于互操作与公平复用，**不把 Battle 的
底层方向启发式声明为 Slash-MARC 的原创贡献**。

提示器在正前方约 \([-89^\circ,90^\circ]\) 以 1 度采样，将方向探测距离截断到
`2.5 m`，提取达到该截断值的连续开口，并保留直道、过渡、隐藏区以及上一
方向的有限状态。其输出转角 \(\delta_B\) 先裁剪到 Slash 的实际转角范围，再
按当前格点提示转角公式的逆映射变成软航向：

\[
\theta_B=\operatorname{clip}\left[
\arcsin\left(
\frac{1.20\tan(\operatorname{clip}(\delta_B,\delta_{min},\delta_{max}))}
{2L}
\right),-1.35,1.35\right]
\]

随后只对该提示执行 `6.0 rad/s` 的时间变化限幅。走廊置信度仍用于速度模式，
但不会重新混合进部署提示。纯 NumPy 提取在 MCO seed 11/29/47 的原 Battle
碰撞前共 1572 帧上，与原节点的 steering、映射后 heading、原始 angle 和开口
索引逐帧误差均为零。实现与归因说明见
[battle_opening.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/battle_opening.py)。

## 6. Ackermann 曲率几何

Slash-MARC 使用无侧滑运动学自行车模型：

\[
\dot x=v\cos\psi,
\qquad
\dot y=v\sin\psi,
\qquad
\dot\psi=v\kappa
\]

\[
\kappa=\frac{\tan\delta}{L}
\]

用弧长 \(s\) 参数化恒曲率轨迹：

\[
\psi(s)=\kappa s
\]

当 \(\kappa\ne0\) 时：

\[
x(s)=\frac{\sin(\kappa s)}{\kappa},
\qquad
y(s)=\frac{1-\cos(\kappa s)}{\kappa}
\]

当 \(\kappa=0\) 时，\(x(s)=s,y(s)=0\)。模型假设平面运动、低侧偏、轴距和
转角换算正确，并且候选预测段从起点起采用最终命令转角对应的恒定曲率；它
没有积分舵机从当前转角过渡到命令转角的过程。

共同规划距离采用：

\[
H=\operatorname{clip}
\left(0.8+0.9\max(|v_{meas}|,v_{reachable}),1.2,3.2\right)
\]

其中 \(v_{reachable}\) 是本周期按命令上升斜率允许提高到的速度命令。

### 6.1 无解时的两段曲率恢复

常规联合格点仍使用上面的恒曲率行。只有完整常曲率选择器返回“不可行”、没有
正在执行的全局零速转角恢复、并且实测速度不高于 `0.05 m/s` 时，才额外评价
两段曲率路径：

\[
\delta(s)=
\begin{cases}
\delta_1,&0\le s\le s_{sw}\\
\delta_2,&s_{sw}<s\le H_2
\end{cases}
\qquad
s_{sw}=0.20\ \mathrm{m},\quad H_2=1.20\ \mathrm{m}
\]

第一段从当前周期实际可达窗口中取 5 个转角，第二段从全转角范围取 9 个稀疏
目标并加入零转角和提示转角。第二段局部圆弧通过第一段终端位姿的 SE(2) 变换
拼接到当前车体坐标系；整个拼接路径继续使用同一离散两圆包络检查。只保留：

\[
d_{12}^{free}\ge0.55\ \mathrm{m}
\]

的组合，再按自由距离、终端方向、提示方向投影、净空以及两次转角变化评分。
恢复时只下发 \(\delta_1\) 和低速命令：

\[
v_{rec}=\min(0.10,a_{slew}\Delta t)=0.08\ \mathrm{m/s}
\]

其中末项数值对应本次仿真的名义 \(\Delta t=0.10\ \mathrm{s}\)；实现按每帧
实际 `dt` 重新计算。

\(\delta_2\) 只是当前扫描下“前段之后仍存在转向出口”的可行性见证，不会被
开环排队执行；下一帧会重新扫描并重新规划。按生产参数，从第一段起点到
`0.20 m` 切换点至少需要 2 s，长于舵机以 `1.8 rad/s` 穿过完整配置转角区间
所需时间。实现仍会再次检查
\(v_{rec}T_J+m_{visibility}\le d_{12}^{free}\)。

该机制可表达单一圆弧不能表达的短 S 形出口，但它只在停止附近作为恢复层
启用，不等同于全时域两段 MPC，也不构成递归可行性或全局无死锁证明。

## 7. 两圆车体包络

配置的矩形车体纵向范围为 \([x_r,x_f]\)，半宽为 \(w\)，长度
\(\ell=x_f-x_r\)，令 \(q=\ell/4\)。两个圆心纵向偏置和半径为：

\[
o_1=x_r+q,
\qquad
o_2=x_f-q
\]

\[
R_c=\sqrt{q^2+w^2}
\]

矩形前后两半的任一点相对对应圆心均满足
\(|x-o_j|\le q,|y|\le w\)，所以两个圆的并集覆盖离散姿态下的矩形车体。

沿轨迹的圆心为：

\[
c_j(s)=
\begin{bmatrix}x(s)\\y(s)\end{bmatrix}+
o_j\begin{bmatrix}\cos\psi(s)\\\sin\psi(s)\end{bmatrix}
\]

若激光障碍端点满足 \(\|p_i-c_j(s)\|<R_c\)，则该离散姿态碰撞。

这里必须限定：轨迹按 `path_step=0.04 m` 离散，障碍表示为压缩后的激光端点；
因此这是离散两圆包络检查，不是严格的连续矩形 swept-volume 证明。

## 8. 速度—转向联合搜索

当前部署不再“先选转角、再单独限速”。昂贵的几何碰撞计算仍只对转角行
执行一次，随后为每一行生成多档速度，统一评价二维候选 \((\delta_i,v_{ij})\)。

### 8.1 单步转角命令窗口

本周期只生成实际可下发的转角：

\[
\delta_i\in
\left[
\max(\delta_{min},\delta_{k-1}-\dot\delta_{max}\Delta t),
\min(\delta_{max},\delta_{k-1}+\dot\delta_{max}\Delta t)
\right]
\]

候选包含均匀转角格点、窗口端点、上一转角，以及零转角和提示转角向当前
窗口的投影：

\[
\kappa_h=\frac{2\sin\theta_h}{1.20},
\qquad
\delta_h=\arctan(L\kappa_h)
\]

选出的转角不再做“选后限幅”，所以评分的就是最终能够下发的转角。
这里的上一命令来自规划器自己的连续输出；如果 teleop、watchdog 或 mux 改变了
实际执行来源，则第 11 节的 applied-feedback 门先以实际应用转角重新同步并将
速度状态归零，完成零速重获握手后才允许重新进入本搜索。

### 8.2 每条轨迹的硬速度包络

对第 \(i\) 条转角轨迹，碰撞前可用距离为：

\[
d_i^u=\max(0,d_i^{free}-m_{visibility})
\]

软视距上限：

\[
v_i^{vis}=\frac{d_i^u}{\max(T_{soft},T_J)}
\]

生产配置的 \(m_{visibility}=0.22\ \mathrm{m}\)。使用
\(\max(T_{soft},T_J)\) 保证评分端点采用的联合预测时间不长于已经认证的
视距时间。

为避免加速时 odom 滞后低估当前动能，定义保守当前速度：

\[
v^{cur}=\max(|v_{meas}|,\max(v_{cmd,k-1},0))
\]

含控制/制动建立延迟的停车距离为：

\[
d^{stop}(v)=v\tau+\frac{v^2}{2a_b}
\]

生产暂定 \(\tau=0.20\ \mathrm{s}\)、\(a_b=1.50\ \mathrm{m/s^2}\)。
当前行首先要求 \(d^{stop}(v^{cur})\le d_i^u\)，候选速度的制动上限取正根：

\[
v_i^{brake}=
-a_b\tau+\sqrt{(a_b\tau)^2+2a_bd_i^u}
\]

由 \(a_y=v^2|\kappa|\) 得横向加速度上限：

\[
v_i^{lat}=\sqrt{
\frac{a_{y,max}}{\max(|\kappa_i|,0.05)}}
\]

模式上限为：

\[
v^{mode}=
\begin{cases}
v_{cautious}, & \text{启动谨慎期}\\
v_{reactive}, & c_{corridor}<0.55\\
2.00, & \text{高速许可且当前转角行为资格行}\\
v_{nominal}, & \text{其他正常情况}
\end{cases}
\]

高速资格要求走廊置信度至少 `0.60`、方向偏差不超过 `0.35 rad`、当前轨迹
具有完整动态预测前缀、附加离散净空至少 `0.12 m` 且曲率不超过
`0.35 m^-1`。连续 3 帧满足后才进入高速状态；任一不满足帧立即退出。

若 IMU 横摆率与 \(v_{meas}\kappa_i\) 的残差超过阈值，或实测横向加速度近似
超过阈值，则该转角行的模式上限降到 `cautious_speed_cap`。

命令速度正向上升可达上限为：

\[
v^{acc}=v_{cmd,k-1}+a_{slew}\Delta t
\]

每条轨迹最终上限：

\[
v_i^{limit}=\min
(v_{cap},v_i^{vis},v_i^{brake},v_i^{lat},v_i^{mode},v^{acc})
\]

此外施加逐轨迹硬约束：

\[
d_i^{free}\ge d_{hard}=0.55\ \mathrm{m}
\]

保守当前速度还必须和候选曲率共同满足：

\[
(v^{cur})^2|\kappa_i|\le a_{y,max}
\]

这避免车辆尚未降速时立即选择横向需求过高的曲率命令。以及当
\(v^{cur}>0.2\) 时：

\[
\frac{d_i^u}{v^{cur}}\ge T_{hard}
\]

违反硬 TTC、当前制动距离或当前横向动态的直行轨迹不会导致算法“选完直行再
全局停车”；其他转角行若具有更长自由距离，仍可作为联合候选。

### 8.3 速度格点

对每条轨迹生成 `speed_samples=7` 个正速度档：

\[
v_{ij}=\frac{j}{N_v}v_i^{limit},
\qquad j=1,\ldots,N_v
\]

如果存在正速度可行对，只在正速度对中选择；若存在几何轨迹但所有速度上限
均为零，则输出零速，并在当前实测横向加速度允许的几何行中选择停车转角；
若连几何轨迹也不存在，则常规选择器保持上一转角并输出零速；随后仅在第
6.1 节的停止条件满足时，外层两段恢复才有机会用 `0.08 m/s` 的第一段替换该
不可行结果。

### 8.4 联合目标函数

假设候选命令速度在 `joint_horizon_s` 内保持恒定，其名义行驶弧长为：

\[
s_{ij}=\min(d_i^{free},v_{ij}T_J)
\]

方向提示是空间几何观测，不应随候选速度改变评价位置。对每条转角行固定采用：

\[
s_i^g=\min(d_i^{free},1.20\ \mathrm{m})
\]

并在离散轨迹上取不超过该弧长的最近姿态
\((x_i^g,y_i^g,\psi_i^g)\)。因此同一转角行的所有速度档共享同一个空间导向
点；该点只随曲率和自由距离变化，不再取在 \(v_{ij}T_J\) 处。

与用于碰撞检查的离散轨迹不同，短时执行端点直接在真实 \(s_{ij}\) 处按恒曲率
模型解析计算：

\[
\psi_{ij}^e=\kappa_i s_{ij}
\]

\[
(x_{ij}^e,y_{ij}^e)=
\begin{cases}
\left(
\dfrac{\sin\psi_{ij}^e}{\kappa_i},
\dfrac{1-\cos\psi_{ij}^e}{\kappa_i}
\right), & |\kappa_i|>0\\[8pt]
(s_{ij},0), & \kappa_i=0
\end{cases}
\]

令 \(c=c_{corridor}\)，车辆前向单位向量为 \(e_x=(1,0)\)，提示射线方向为
\(u_h=(\cos\theta_h,\sin\theta_h)\)。局部出口投影方向采用置信度融合：

\[
u(c)=\frac{(1-c)e_x+cu_h}{\|(1-c)e_x+cu_h\|}
\]

所以低置信度时评价车辆坐标系前向净位移，高置信度时评价沿走廊提示方向的
净位移。潜在路径进度和短时净进度分别为：

\[
P_i=\min(1,d_i^{free}/H)
\]

\[
E_{ij}=\operatorname{clip}
\left(
\frac{u(c)^T(x_{ij}^e,y_{ij}^e)}{v_{cap}T_J},0,1
\right)
\]

固定空间导向点上的方向一致性为：

\[
A_i=\frac{1+\cos(\psi_i^g-\theta_h)}{2}
\]

居中项 \(Q_i\) 比较 \(y_i^g\) 与提示射线
\(\tan(\theta_h)\max(x_i^g,0.20)\)，误差以 `0.80 m` 归一化并截断。另定义
执行后剩余距离、预测横摆扫角代价和归一化横向加速度利用率：

\[
R_{ij}=\operatorname{clip}\left(
\frac{d_i^{free}-s_{ij}}{0.80},0,1\right)
\]

\[
Y_{ij}=\operatorname{clip}
\left(\frac{|\psi_{ij}^e|}{1.20},0,1\right)
\]

\[
L_{ij}=\operatorname{clip}
\left(\frac{v_{ij}^2|\kappa_i|}{a_{y,max}},0,1\right)
\]

横向加速度软代价只在方向提示确实要求转弯时逐步启用：

\[
G(\theta_h)=\operatorname{clip}
\left(\frac{|\theta_h|-0.20}{0.60},0,1\right)
\]

当前联合总分为：

\[
J_{ij}=
0.7P_i+2.0E_{ij}+1.2A_i+0.8C_i
+0.8R_{ij}+0.6c_{corridor}Q_i
-0.35D_i-0.15K_i-0.20Y_{ij}-0.60G(\theta_h)L_{ij}
\]

其中：

- \(A_i\)：固定空间导向点的候选航向与方向提示的余弦一致性；
- \(C_i\)：碰撞前安全前缀上，两碰撞圆中心与所有障碍端点之间的最小边界
  净空归一化；若该行在预测距离内已经有已知碰撞终点，则评分中的
  \(C_i=0\)，避免奖励一条被截短轨迹的短前缀净空；
- \(R_{ij}\)：执行该速度档后仍保留的已知自由距离；
- \(Q_i\)：固定空间导向点与提示射线的接近程度；
- \(D_i\)：相对上一转角的归一化变化；
- \(K_i\)：归一化绝对曲率；
- \(Y_{ij}\)：当前速度档在预测段内的横摆扫角，当前权重为 `0.20`；
- \(L_{ij}\)：当前速度和曲率对横向加速度硬上限的归一化利用率，其由
  \(G(\theta_h)\) 调制后的当前权重为 `0.60`。权重消融中，`0.60` 在 9 个
  `example` 回合均未触发稳定环绕判据，同时仍保留了选择内部速度档的能力。

选择：

\[
(\delta^*,v^*)=\arg\max_{(i,j)\in\mathcal A}J_{ij}
\]

这里的 \(\mathcal A\) 同时包含几何、硬 TTC、视距、横向加速度、模式和命令
变化约束，所以速度与转向来自同一个候选对。\(Y_{ij}\) 和
\(G(\theta_h)L_{ij}\) 都是硬约束内的软排序项，不会替代或放宽第 8.2 节的
横向加速度与 TTC 硬门槛。该集合是命令格点，不是车辆物理状态的可达集。

旧评分在 \(s=v_{ij}T_J\) 处比较航向，因而包含
\(\kappa_i v_{ij}T_J\approx\theta_h\) 的代数共振。在已观测失败条件下，最大
左转曲率约为 `1.691 1/m`、反应模式速度为 `0.80 m/s`、\(T_J=1\ \mathrm{s}\)，
一秒横摆约为 `1.353 rad`，几乎正好等于裁剪后的 `1.35 rad` 提示；即使车辆
持续绕圈，该速度—转角对仍会反复得到最高方向分。固定 `1.20 m` 空间导向点
使方向项与候选速度解耦，解析端点投影又只奖励局部出口方向上的净位移而非
绕圈累计弧长，横摆扫角项进一步压低大角度回转，因此消除了这一特定的
\(vT=\theta_h\) 圆环共振。

速度维也没有退化成“每条转角行总取最高速度”：\(E_{ij}\) 随解析端点变化，
\(Y_{ij}\) 随预测横摆变化，\(L_{ij}\) 还随速度平方变化。提示要求明显转弯时，搜索
可以用较低速度换取横向动态余量；近直行提示下 \(G(\theta_h)\) 接近零，则不
会无条件惩罚正常直行速度。由于各项存在截断，个别速度档仍可能同分，这一
设计不构成速度选择唯一性的证明。

实现见
[curvature_lattice.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/curvature_lattice.py)。

这些权重是人工设计的无量纲效用，不代表全局最优或由数据辨识得到。

## 9. 与 CVM / DWA 的关系

部署后的 Slash-MARC 已满足“在受约束的转角—速度空间中联合搜索并统一评分”
这一表述，思想上来自 Curvature-Velocity Method 和 Dynamic Window Approach。

但它仍不是完整 DWA admissibility：

- 当前已有 \(v\tau+v^2/(2a_b)\) 标量制动距离硬 cap，但没有把完整减速过程
  作为连续车体 swept trajectory 再次碰撞检查；
- `braking_deceleration` 和 `control_delay_s` 是待实车最差工况标定的部署
  假设，不是已证明的底盘响应界；
- 没有经过执行器模型验证的完整紧急制动尾迹；
- 两段恢复只证明当前扫描下存在一条短拼接出口，没有证明下一周期仍存在可行
  停车控制；
- 没有连续时间可达集或递归可行性证明。

因此可以称为“受 CVM/DWA 启发的 Ackermann 联合曲率—速度格点”，不能称为
“具有形式化可停车保证的完整 DWA”。

## 10. ROS 健康门控与失效闭锁

规划器在以下情况输出零速：

- 扫描结构非法；
- 非法束比例超限；
- 有限命中比例不足；
- 车辆速度或规划周期不是有限值；
- 不存在几何可行轨迹；
- 所有联合候选违反速度硬约束。

ROS 节点使用 `time.monotonic()` 检查 scan、odom 和 post-watchdog applied
feedback 的到达年龄，生产配置均为 0.25 s；启动或重新 arm 前需要 5 帧新鲜
scan/odom，并且 applied-feedback 门必须已经取得本规划器所有权。arm 后前 1 s
使用谨慎模式，连续故障 1 s 后锁存并取消 arm。

实现见
[mapless_reactive_node.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive_node.py)。

“发布 `speed=0`”只表示软件命令停车，不等于车辆已经物理停止。

## 11. 原子 mux 包络和 watchdog

mux 将 Ackermann 命令、来源、优先级、mux UUID、序列号、来源接收时刻和来源
截止期放在同一个 DDS 样本中，避免安全消费者跨话题重新配对命令与所有权。

watchdog 验证数值、UUID、mux `selection_sequence` 单调性和截止期，并采用：

\[
D_{effective}=\min
(D_{source},t_{watchdog\ receive}+T_{stop}-m_{schedule})
\]

到期后保留最后转角、持续发布零速度。实现见：

- [AckermannMuxEnvelope.msg](src/slash_hardware/f1tenth_system/ackermann_mux_msgs/msg/AckermannMuxEnvelope.msg)
- [ackermann_mux.cpp](src/slash_hardware/f1tenth_system/ackermann_mux/src/ackermann_mux.cpp)
- [command_watchdog_node.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/command_watchdog_node.py)

规划器同时可靠订阅 `/safety/applied_envelope`，以 watchdog UUID、同一发布者
严格递增的 `apply_sequence` 和跨发布者严格递增的
`apply_publish_steady_ns` 拒绝重复、倒序及旧 watchdog 延迟反馈。以下任一事件
都会封锁联合搜索、把内部速度状态归零，并按实际应用转角重置转角窗口：

- `watchdog_stop=true`；
- 实际来源不是配置的 `mapless_reactive` 与 `/drive` 组合；
- watchdog UUID 改变；
- applied envelope 非有限、结构非法或超时。

外部 teleop 覆盖期间，规划器只持续给自身 mux 输入缓存零速，不会继续在一个
未实际执行的内部速度状态上爬升。覆盖结束后，只有收到“本规划器来源、非
watchdog stop、实际应用速度为零”的原子包络才解除封锁；随后重新进入 1 s
谨慎期，下一帧正速度仍受 (a_{slew}\Delta t) 限制。正常运行时，延迟到达的
自身 applied 包只刷新心跳和诊断，不回写联合搜索状态，避免回滚已经算出的
更新命令。状态机实现见
[applied_feedback.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/applied_feedback.py)。

该机制基于普通 Linux、DDS 和 ROS 2，不是硬实时系统。applied envelope 表示
watchdog 已发布给底盘接口，而不是 VESC 的物理执行确认，因此仍无法覆盖
Jetson 整机冻结、断电、总线故障或 VESC 未执行命令的情况。

## 12. 可由代码直接推出的有限性质

### 性质 1：扫描距离单调不扩张

空间滤波和 disparity 扩展只会保持或减小归一化后的束距离；开口迟滞在释放前
保留旧的较近值。因此这些阶段不会主动扩大当前认证自由距离。

该性质不包含上游点云漏检、束间障碍、透明物体和运动畸变。

### 性质 2：离散姿态矩形被两圆覆盖

两个碰撞圆的并集覆盖配置矩形，所以在某个采样姿态上，位于矩形内部的已知
障碍端点也会位于至少一个圆内。该性质不自动扩展到连续扫掠或未观测障碍。

### 性质 3：同一规划器连续输出满足命令边界

\[
\delta_{min}\le\delta_k\le\delta_{max}
\]

\[
|\delta_k-\delta_{k-1}|\le\dot\delta_{max}\Delta t
\]

\[
0\le v_k\le v_{cap}
\]

命令加速满足：

\[
v_k-v_{k-1}\le a_{slew}\Delta t
\]

减速不受该斜率约束，可立即下发较低速度或归零。该性质约束命令值，不代表
车辆能瞬时完成减速；也不覆盖 teleop/planner 来源切换后的全局
`/ackermann_cmd` 变化率。节点自身发布零速、disarm 和重新 arm 时会同步内部
最后下发转角和速度状态。

### 性质 4：来源切换后先应用零速再重获规划权

在 applied feedback 正常工作的范围内，一旦观测到 teleop 覆盖或 watchdog
停车，规划器的 mux 缓存会被持续刷新为零速。规划器只在 post-watchdog 已经
应用其零速命令后才恢复搜索。因此恢复后的第一条已确认 planner 来源命令为
零速，下一规划周期的正速度上升重新受命令斜率限制。

该性质依赖 mux、watchdog 和 applied-feedback 通信仍在运行，不是底盘物理
速度已经为零的证明。

### 性质 5：单个有效命令具有不可延长的既有截止期

watchdog 接受的命令，其计划归零时刻不晚于来源截止期和 watchdog 本地截止期
二者的较小值；实际发布仍可能受操作系统调度影响而迟到，迟到量会被记录但
尚未证明有界。

## 13. 当前不能声称的结论

当前版本不能声称：

1. 标量延迟—制动距离 cap 等价于连续轨迹的严格可停车或递归可行保证；
2. 具有连续时间、连续空间的无碰撞证明；
3. 使用精确矩形 swept volume；
4. 走廊置信度是标定概率；
5. 能识别或预测动态障碍、完成可靠超车；
6. 对侧滑、摩擦变化和执行延迟有鲁棒保证；
7. 具有全局完备性、全局最优性、全局无环保证，或不会陷入局部死锁与其他
   稳定环绕吸引子；
8. watchdog 能覆盖 Jetson、DDS、总线和 VESC 的所有失效；
9. 完全无需车辆与传感器基础标定；
10. 已通过大规模仿真和实车统计证明绝对安全。

更准确的定位是：

> Slash-MARC 是一个对扫描自由距离采取单调保守处理、在单步可下发转角窗口
> 和受上升斜率约束的速度命令格点中联合优化局部效用、使用离散两圆车体
> 包络和含控制延迟的标量制动 cap、只在完整高置信度直道证据持续成立时机会
> 式释放高速上限、在恒曲率无解且近乎停止时用短两段曲率见证恢复，并具备
> 输入健康门控和独立命令截止期监督的无图局部反应式规划器。当前部署方向
> 先验复用了并明确归因于用户 Battle 算法；Slash 的新增部分是受约束联合
> 选择、安全包络、机会式高速域、两段恢复和运行时安全链，而不是该方向
> 启发式本身。

## 14. 生产参数和实现映射

生产 launch 暴露的参数由
[mapless_reactive.yaml](src/slash_navigation/roboracer_china_2025/config/mapless_reactive.yaml)
覆盖；扫描释放、走廊、gap 和联合评分的部分算法常数仍定义在源码中。

| 模块 | 主要生产值 | 源码 |
|---|---|---|
| 扫描 | `no_return_cap=2.5` | `scan_model.py` |
| Disparity | `inflation_radius=0.12`、`jump=0.25` | `disparity.py` |
| 方向先验 | `battle_opening`、提示变化 `6.0 rad/s` | `battle_opening.py` / `planner.py` |
| 转向格点 | 29 点、`[-0.35,0.40] rad` | `curvature_lattice.py` |
| 转角命令窗口 | `1.8 rad/s` | `curvature_lattice.py` |
| 速度格点 | 7 点、联合时间 `1.0 s` | `curvature_lattice.py` |
| 速度上限 | 高速/正常/反应/谨慎 `2.00 / 1.20 / 0.80 / 0.60 m/s` | `curvature_lattice.py` |
| 高速许可 | `confidence>=0.60`、`heading<=0.35 rad`、`curvature<=0.35 m^-1`、连续 3 帧 | `curvature_lattice.py` |
| 视距/TTC | `margin=0.22 m`、`0.80 / 0.55 s`、硬距离 `0.55 m` | `curvature_lattice.py` |
| 制动 cap | `delay=0.20 s`、`deceleration=1.50 m/s²` | `curvature_lattice.py` |
| 两段恢复 | `5 x 9`、切换 `0.20 m`、时域 `1.20 m` | `curvature_lattice.py` |
| 足迹 | `[-0.18,0.38] x +/-0.18 m` | `curvature_lattice.py` |
| 输入健康 | scan/odom `0.25 s` | `mapless_reactive_node.py` |
| 应用反馈 | timeout `0.25 s`、本源零速握手 | `applied_feedback.py` |
| 命令监督 | stop timeout `0.30 s` | `command_watchdog_node.py` |

规划器诊断同时发布选中速度、该转角行的速度上限、联合分数和
`fast_cap_active`，便于后续 rosbag 回放、基线比较和消融实验。

## 15. 理论来源

1. Sezer, V., Gokasan, M. “A Novel Obstacle Avoidance Algorithm:
   Follow the Gap Method.” 2012.  
   <https://doi.org/10.1016/j.robot.2012.05.021>
2. Otterness, N. “The Disparity Extender Algorithm.” 2019.  
   <https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html>
3. Simmons, R. “The Curvature-Velocity Method for Local Obstacle
   Avoidance.” 1996.  
   <https://publications.ri.cmu.edu/the-curvature-velocity-method-for-local-obstacle-avoidance/>
4. Fox, D., Burgard, W., Thrun, S. “The Dynamic Window Approach to
   Collision Avoidance.” 1997.  
   <https://doi.org/10.1109/100.580977>
5. Evans, B. et al. “High-performance Racing on Unmapped Tracks using
   Local Maps.” 2024.  
   <https://arxiv.org/abs/2401.17732>

## 16. 验证入口

包内算法、Battle 等价提示、两段轨迹、安全提速和安全链单元测试，以及固定
闭环回归（本轮组合命令运行结果 `58 passed`）：

```bash
PYTHONPATH=.:src/slash_navigation/roboracer_china_2025 \
/usr/bin/python3 -m pytest -q \
  src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py \
  simulation/test_joint_orbit_regression.py \
  simulation/test_benchmark_progress.py
```

ROS 包构建与 ament copyright/flake8/pep257/pytest 结果为 `54 passed`：

```bash
colcon build --packages-select roboracer_china_2025 --symlink-install
colcon test --packages-select roboracer_china_2025
colcon test-result --verbose
```

固定回归使用 F1TENTH Gym `example` 地图和 14 s 时域。两个原始失败用例分别
固定为 `segment_0/seed=29` 与 `segment_1/seed=29`；另加入在权重消融中能揭示
过强横向软代价残余环绕的 `segment_0/seed=11`。测试除要求无碰撞、无运行错误
和完成整个时域外，还检查末 5 s 不是“行驶距离不少于 3 m、累计转角不少于
\(1.5\pi\)、弦长/路程不高于 0.30、进度/路程不高于 0.25”的稳定圆环，并要求
末段仍有不少于 `2.5 m` 行驶距离和 `1.0 m` 正向进度，避免以停车方式通过反
环绕断言。

修复前后使用相同 `1.20 m/s` 速度口径、20 s 时域、3 个赛段和 3 个 seed；表中
为 9 回合平均进度：

| 赛道 | 修复前 Joint | 当前 Joint | 顺序式 Slash-MARC | 当前 Joint 碰撞 |
|---|---:|---:|---:|---:|
| example | 8.598 m | 15.152 m | 11.641 m | 0 / 9 |
| Spielberg | 21.813 m | 21.548 m | 21.725 m | 0 / 9 |

在 `example` 上，修复后联合版本不再由两个已知环绕失效主导，平均进度同时
高于修复前联合版本和顺序式基线；在 `Spielberg` 上，其平均进度与顺序式基线
接近，且两个赛道均为 9/9 无碰撞。完整结果见
[example 报告](simulation/results/final_fixed_example_common_1p2_20s/REPORT.md) 和
[Spielberg 报告](simulation/results/final_fixed_spielberg_common_1p2_20s/REPORT.md)。

### 16.1 安全提速前的 MCO 基线

安全提速扩展前的 v4 快照使用当时生产 YAML、无命令行参数覆盖、
`1.20 m/s` 共同速度上限，在长度 `178.944 m` 的 MCO 上得到：

| Seed | 完圈 | 碰撞 | 圈时 | 平均实测速度 | 停车命令占比 | 规划 p95 |
|---:|:---:|:---:|---:|---:|---:|---:|
| 11 | 是 | 否 | 270.82 s | 0.712 m/s | 1.77% | 12.04 ms |
| 29 | 是 | 否 | 281.61 s | 0.677 m/s | 2.24% | 12.18 ms |
| 47 | 是 | 否 | 276.13 s | 0.690 m/s | 2.39% | 12.26 ms |

三次均为 `forward_wrap_count=1`、`reverse_wrap_count=0`，平均圈时 `276.19 s`；
两段恢复分别实际下发 5、6、3 次。结果见：

- [seed 11](simulation/results/final_formal_v4_mco_seed11_340s/REPORT.md)
- [seed 29](simulation/results/final_formal_v4_mco_seed29_340s/REPORT.md)
- [seed 47](simulation/results/final_formal_v4_mco_seed47_340s/REPORT.md)

修复冻结旧版结果接口的仿真适配后，三方有效对照为：

| 控制器 | 完圈 | 碰撞 | 平均圈时 | 平均进度 | 平均实速 | 规划 p95 |
|---|---:|---:|---:|---:|---:|---:|
| 原始 Battle | 0 / 3 | 3 / 3 | 无有效圈 | 64.803 m | 1.193 m/s | 8.971 ms |
| 旧顺序式 Slash-MARC | 1 / 3 | 0 / 3 | 285.750 s（仅完圈回合） | 140.186 m | 0.483 m/s | 9.710 ms |
| 提速前 Joint v4 | 3 / 3 | 0 / 3 | 276.187 s | 178.944 m | 0.693 m/s | 12.139 ms |

旧版在 seed 11/47 的 `340 s` 时限内未完圈；seed 29 上，Joint v4 比旧版快
`4.14 s`。第一次自动三方运行曾因旧 `PlanResult` 不含 `speed_limit` 和
`joint_score` 而把旧版误报为首帧错误；兼容层现在只为缺失诊断记录 `NaN`，
且已有固定测试。修正汇总和底层报告见
[MCO 修正对照](simulation/results/final_mco_corrected_comparison/REPORT.md)。

关键消融不能拆开解释为某一个参数单独有效：Battle 等价方向加旧恒曲率层会在
约 139--140 m 失去可行轨迹；`0.28 m` 两段切换能接近终点但在旧安全裕量下
末端碰撞；最终需要 `visibility_margin=0.22 m`、`hard_stop_distance=0.55 m`
和 `0.20 m` 两段切换共同形成 3/3 闭环。把 `reactive_speed_cap` 从 `0.80`
提高到 `1.00 m/s` 后，seed 11 虽仍完圈，但恢复次数增加，圈时反而由
`270.82 s` 变为 `283.6 s`，所以没有采用。

早期安全提速消融始终保留 `0.55 m` 硬距离和 `0.22 m` 视距余量。
`reactive_speed_cap=0.90`、`joint_horizon_s=0.8/0.9`、
`acceleration_slew=1.0/1.6` 均在 seed 11 变慢或不能完圈。
`acceleration_slew=1.3` 虽在三 seed 仍为 3/3 完圈，但平均圈时为
`278.06 s`，比生产值慢 `0.68%`；平均实速只提高 `0.86%`，同时停车比例、
路径长度和横向误差变差。因此生产配置继续使用 `acceleration_slew=0.80`。

原 Battle 在共同 `1.20 m/s` 上限下没有有效圈，而是在约 `52.3 s / 64.8 m`
碰撞；把其上限降到 `0.80` 和 `0.60 m/s` 的 seed 11 复核仍分别在约
`64.8 m` 和 `64.6 m` 碰撞。这说明当前对照中的改进首先是从 DNF 变为 3/3
有效完赛，不是单纯用更低速度掩盖碰撞。因为 Battle 没有有效圈，不能严谨地
声称 Slash 的 `276.19 s` “圈时快于 Battle”；若比较其碰撞前相同进度，Battle
仍更快。硕士论文应把结论写成“完赛率、碰撞率和有效圈性能更优”，而不是
伪造一个不存在的 Battle 圈时。

本轮三算法性能对照和三项固定闭环回归只运行 planner core。它们没有启动完整 ROS
图，也没有纳入 arm、mux、watchdog 和 applied-feedback 安全链。因此其中的
碰撞结果只能解释为对应仿真口径下的规划器结果，不能作为端到端运行时安全链
已经验证的证据。有限闭环回归也不能外推为全局无环、全场景性能提升或绝对
安全保证。

### 16.2 当前 Mapless-RH 安全提速版

在审计 Mapless-RH 后，当前生产版没有移植其直接高速发布、`3.20 m/s` 上限、
`5/7 m/s²` 仿真制动参数或关闭 shield 的运行结构，只吸收了动态速度包络思想。
Joint v4 新增延迟—制动硬 cap 和机会式高速资格行；普通行仍保持原来的
`1.20 / 0.80 / 0.60 m/s` 模式帽。

共同 `2.00 m/s` 执行上限、MCO seeds 11/29/47 的最终结果为：

| 控制器 | 完圈 | 碰撞 | 平均有效圈时 | 平均实速 | 规划 P95 |
|---|---:|---:|---:|---:|---:|
| 原始 Battle | 0 / 3 | 3 / 3 | 无有效圈 | 1.931 m/s（碰撞前） | 8.043 ms |
| 安全提速 Joint v4 | 3 / 3 | 0 / 3 | 202.710 s | 0.894 m/s | 10.396 ms |

安全提速 Joint v4 的单回合圈时为 `200.17 / 200.20 / 207.76 s`，相对提速前
三个同 seed 回合平均缩短 `26.60%`；平均横向误差从 `0.268 m` 降到
`0.170 m`。高速许可只在约 `14.7%～18.7%` 控制帧激活。

直接全局放宽正常/反应速度帽的初版虽在 seed 11 以 `191.07 s` 完圈，但
seed 29/47 都在 `340 s` 超时，其中 seed 47 形成反向循环，因此被固定为失败
回归而没有部署。最终结果、失败消融、公式和实车前置条件见
[Joint-v4-Mapless-RH-Safe-Speed.md](Joint-v4-Mapless-RH-Safe-Speed.md) 与
[最终 MCO 报告](simulation/results/jointv4_safe_fast_v2_mco_3seeds/REPORT.md)。

这些结果仍只运行 planner core。当前 `armed_on_start: false`、来源零速重获和
post-mux watchdog 保持不变，但本轮没有做完整 ROS 故障注入，也没有启动实车。
`braking_deceleration=1.50 m/s²` 和 `control_delay_s=0.20 s` 必须用实车最差
工况测量后确认；否则应降低制动减速度配置或增大延迟配置。
