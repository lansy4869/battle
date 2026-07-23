# Slash-MARC Joint v4：速度—转向联合搜索理论

> **文档状态：** 与当前生产源码和 `mapless_reactive.yaml` 对齐
> **整理日期：** 2026-07-23
> **讨论范围：** Joint v4 规划器核心；不把 ROS arm、mux、watchdog 和
> applied-feedback 的整条运行时安全链等同于本算法的轨迹规划理论

`Joint v4` 是当前实验实现标签，不是源码中已经发布并冻结的语义版本号。
论文复现前仍应把当前源码、生产 YAML、地图和测试脚本冻结到明确 commit/tag。

## 摘要

Joint v4 是 Slash-MARC 当前部署的局部无图规划核心。它在每个控制周期内，
从实际可下发的转角窗口和多档速度中构造二维候选
\((\delta_i,v_{ij})\)，对每个候选同时检查车体几何、可见距离、当前横向动态、
命令加速窗口和模式速度上限，然后用同一个目标函数选择转角与速度。

它与“先决定方向，再独立计算速度”的顺序式方法有本质区别：

\[
(\delta^*,v^*)=
\underset{(\delta_i,v_{ij})\in\mathcal A_k}{\arg\max}
J_k(\delta_i,v_{ij})
\]

其中 \(\mathcal A_k\) 是当前时刻的联合可行命令集合。速度会影响预测执行端点、
终端安全余量、横摆扫角和横向加速度利用率，因此不是转角选定后的附加限幅。

Joint v4 还包含三组针对已观测闭环失效或部署风险的设计修正：

1. 将方向评价从随速度变化的 \(vT\) 点改为固定空间导向点，并用解析净位移
   代替累计弧长，移除评分中已识别的
   \(\kappa vT\approx\theta_h\) 圆环强化机制；
2. 当恒曲率选择器返回不可行、没有正在执行零速转角恢复且车辆接近停止时，
   搜索短两段曲率路径，只下发第一段，把第二段作为当前扫描下的 `0.55 m`
   有限前缀几何见证；
3. 用含控制延迟的制动距离正根约束每条联合候选，并只在连续满足高置信度、
   完整预测前缀、低曲率和附加净空时机会式释放高速上限。

这套方法属于受 Curvature-Velocity Method 和 Dynamic Window Approach
启发的 Ackermann 命令格点。当前安全提速扩展为每条转角行加入了含控制延迟
的标量制动距离硬证书，但它仍不是具有连续制动尾迹、递归可行性证明的完整
DWA，也不是连续优化 MPC。

阅读时可按四组理解：

- 第 1～12 节：问题、运动学、约束、联合目标和环绕修复；
- 第 13～16 节：停车、恒曲率恢复、两段曲率恢复和滚动状态；
- 第 17～20 节：复杂度、有限性质、理论边界和相关方法；
- 第 21～26 节：生产参数、伪代码、实验边界、论文表述和来源。

---

## 1. 问题定义

### 1.1 每周期输入

在第 \(k\) 个规划周期，Joint v4 使用：

- 当前扫描形成的障碍端点集合
  \(\mathcal O_k=\{p_n=(x_n,y_n)\}\)；
- 软方向提示 \(\theta_{h,k}\)；
- 走廊置信度 \(c_k\in[0,1]\)；
- 实测纵向速度 \(v_{m,k}\)；
- 可选实测横摆率 \(\omega_{m,k}\)；
- 格点内部保存的上一命令状态
  \((\delta_{k-1},v_{k-1}^{cmd})\)；
- 控制周期 \(\Delta t_k\)；
- 启动谨慎状态、提示冲突事件等有限状态。

在 ROS 节点中，\(\Delta t_k\) 来自本机 `time.monotonic()` 的扫描到达间隔，
并裁剪到 `[0.001,0.25] s`。当前实现没有按消息 header 对 scan、odom 和 IMU
做时间同步；planner-core 仿真则直接传入固定 `dt`。

规划器输出：

\[
u_k=(\delta_k,v_k^{cmd})
\]

方向提示只参与候选生成和软评分，不能绕过后文的几何与速度硬约束。

### 1.2 优化目标

Joint v4 不是求全局最短路线，而是在当前局部观测和有限命令格点上平衡：

- 已知安全前缀长度；
- 短时净前进；
- 与方向提示的一致性；
- 已知自由距离的终端余量；
- 完整预测段净空；
- 转角连续性；
- 曲率、横摆扫角和横向动态使用量。

形式上：

\[
\begin{aligned}
(\delta_k,v_k^{cmd})
&=\arg\max J_{ij}\\
\text{s.t.}\quad
(\delta_i,v_{ij})&\in\mathcal A_k
\end{aligned}
\]

\(\mathcal A_k\) 是离散命令集合，不是车辆所有物理状态的连续可达集。

---

## 2. Joint v4 在完整流水线中的位置

```text
原始 LaserScan
  ├─ Battle direction：原始 ranges + scan angles -> 软航向 theta_h
  └─ ScanProcessor：归一化、三束滤波、开口迟滞
       ├─ 有限命中点 -> corridor confidence c
       └─ Disparity 后 ranges
            ├─ gap cue（生产仅保留分量诊断）
            └─ 8 束 min-pool + 外参 -> 障碍端点

theta_h + c + 障碍端点
  -> 当前可达转角窗口
  -> 恒曲率轨迹和两圆碰撞检查
  -> 每条轨迹的速度硬上限
  -> (转角, 速度) 联合格点评分
  -> 分支式停车 / 全局零速转角 / hold-creep / 两段前缀恢复
  -> Ackermann 命令
```

该图表示数据依赖，不是说所有分支对非法扫描都会执行。实际代码先完成
`ScanProcessor` 健康统计；扫描门控不通过时会在调用 Battle 方向链之前停车。

Joint v4 的核心边界是：

- 上游模块回答“局部上更希望朝哪个方向”；
- Joint v4 回答“当前实际可以下发哪一个转角—速度对”；
- 下游 ROS 安全链回答“这条命令是否仍有所有权、是否过期、是否应强制归零”。

把这三层区分开，才能避免把方向启发式、局部轨迹可行性和整车安全保证混为
一谈。

---

## 3. 坐标系与 Ackermann 运动模型

车辆局部坐标系定义为：

- \(x\) 轴向前；
- \(y\) 轴向左；
- 航向角 \(\psi\) 逆时针为正；
- 前轮等效转角为 \(\delta\)；
- 轴距为 \(L\)。

Joint v4 使用低侧偏运动学自行车模型：

\[
\dot x=v\cos\psi,\qquad
\dot y=v\sin\psi,\qquad
\dot\psi=v\kappa
\]

\[
\kappa=\frac{\tan\delta}{L}
\]

由于碰撞轨迹按弧长 \(s\) 参数化，恒曲率轨迹为：

\[
\psi(s)=\kappa s
\]

当 \(\kappa\ne0\)：

\[
x(s)=\frac{\sin(\kappa s)}{\kappa},
\qquad
y(s)=\frac{1-\cos(\kappa s)}{\kappa}
\]

当 \(\kappa=0\)：

\[
x(s)=s,\qquad y(s)=0,\qquad\psi(s)=0
\]

生产轴距 \(L=0.25\ \mathrm m\)，转角范围为
\([-0.35,0.40]\ \mathrm{rad}\)，对应曲率范围约为：

\[
\kappa\in[-1.460,1.691]\ \mathrm{m^{-1}}
\]

模型假设平面、低侧偏、标定正确，并假设一条候选预测段采用固定命令转角。
正常格点没有显式积分舵机从上一转角到目标转角的过渡过程，而是通过单周期
可达转角窗口限制目标命令。

---

## 4. 局部障碍集合

### 4.1 保守扫描语义

有限合法回波被裁剪到传感器范围；正无穷无回波被限制为
`no_return_cap=2.5 m`；NaN、负无穷和其他非法值被转换为近距离占用端点。
三束中值输出采用当前束与邻域中值的较小值，新出现的近障碍不会被邻束抹掉。

规划器还要求：

\[
f_{invalid}\le0.35,\qquad f_{hit}\ge0.02
\]

因此全非法扫描和全无回波扫描都会在进入联合搜索前输出零速。

开口延迟释放只延迟“突然变远”的束，新近障碍立即接受。随后 Disparity
扩展把深度突变的近侧距离覆盖到远侧若干束。因而这些空间处理满足：

\[
r_i^{out}\le r_i^{normalized}
\]

它不会主动扩大当前扫描声明的自由距离，但不代表能修复上游漏检、透明物体、
运动畸变或束间小障碍。

### 4.2 障碍端点

第 \(n\) 束经外参变换后的端点为：

\[
p_n=
\begin{bmatrix}
x_s+r_n\cos(\theta_n+\psi_s)\\
y_s+r_n\sin(\theta_n+\psi_s)
\end{bmatrix}
\]

为降低碰撞张量规模，相邻 8 束做最小距离池化，并保留该组最近束对应的角度。
之后只保留包裹角满足：

\[
|\operatorname{wrap}(\theta_n)|\le2.3562\ \mathrm{rad}
\]

的障碍端点。

这种表示是压缩激光端点集合，不是连续占据栅格，也不是完整点云表面的
Minkowski 和。

8 束组内选择最短距离在径向数值上是保守的，但同时丢弃了同组其他角度的
端点；某个被丢弃角度可能恰好更靠近一条弯曲候选。因此扫描滤波阶段的
\(r^{out}\le r^{normalized}\) 不能继续推出“压缩二维端点集合对完整扫描几何
保守”。后文的 \(d^{free}\) 只相对于压缩后保留的端点集成立。

---

## 5. 方向提示是软先验

Joint v4 接收两个不同含义的量：

\[
\theta_h:\text{期望局部方向},
\qquad
c:\text{走廊几何置信度}
\]

当前生产模式 `direction_mode=battle_opening` 使用从用户
`battle_fast2_node.py` 提取的 ROS-free 开口方向状态机。这里的“等价”限定为
同一 range/angle 输入下的方向链；没有继承 Battle 的速度律、ROS/Marker/日志
或 intensity 动态障碍分支。该模块输出的转角
\(\delta_B\) 先裁剪到 Slash 的转角范围，再转换为 Joint v4 的软航向：

\[
\theta_B=
\operatorname{clip}\left[
\arcsin\left(
\operatorname{clip}\left(
\frac{1.20\tan\bar\delta_B}{2L},-1,1
\right)
\right),-1.35,1.35
\right]
\]

其中：

\[
\bar\delta_B=
\operatorname{clip}
(\delta_B,\delta_{\min},\delta_{\max})
\]

若横摆率有效，上一帧提示先搬运到当前车体坐标系：

\[
\theta_{h,k-1}^{transported}
=
\operatorname{wrap}
(\theta_{h,k-1}-\omega_{m,k}\Delta t_k)
\]

提示变化率限制为：

\[
|\theta_{h,k}-\theta_{h,k-1}^{transported}|
\le6.0\Delta t_k
\]

即使生产航向来自 Battle，走廊拟合仍计算置信度 \(c\)。它不再通过
\(c=0.55\) 的二元门切换速度，而是先构造连续权重：

\[
\beta_c=
\operatorname{smoothstep}
\left(
\operatorname{clip}
\left(
\frac{c-0.45}{0.65-0.45},0,1
\right)
\right)
\]

正常状态下的基础性能帽为：

\[
v^{base}=0.80+0.40\beta_c
\]

再与谨慎状态和机会式高速行权重组合：

\[
v^{mode}=
\begin{cases}
v_{cautious},&\text{启动或降级状态}\\
v^{base}+w_i^{fast}(v_{cap}-v^{base}),
&\text{其他正常状态}
\end{cases}
\]

走廊置信度还用于第 11 节的净进度投影向量 \(u(c)\)，并直接乘到居中项
\(0.6cQ_i\) 上。因此生产结构准确地说是：

> Battle 提供软方向；走廊几何调制部分方向相关评分，并决定速度等级。

即使 \(c=0\)，Battle 提示仍用于生成提示转角，未乘 \(c\) 的方向一致性项
\(1.2A_i\) 也仍然生效。因此 \(c\) 不是对 Battle 方向的总开关。

`fused_corridor_gap` 的航向虽然每帧仍会计算，但在
`battle_opening` 模式中不会与 Battle 航向混合。`PlanResult` 保留
confidence、mode、`corridor_heading`、`gap_heading` 和 `single_boundary`
等分量诊断；融合后的最终 heading 本身会被 Battle heading 替换。

因此“方向来自 Battle”不等于“速度和安全也沿用 Battle”。Battle 的方向链是
被明确归因的复用组件，不是 Joint v4 的原创理论贡献。Joint v4 的贡献从
方向提示之后的受约束联合选择开始。

生产 `yaw_rate_preview_s=0`，而且 Battle 模式把 cue arbitration 标记为
`battle_opening`，所以实验性的 single-boundary yaw-preview 评分当前不会
生效。横摆率并非完全无效：它仍用于提示坐标搬运以及第 9.6 节的连续动态
残差帽和实测横向加速度帽。

---

## 6. 自适应轨迹预测距离

首先计算下一周期按命令上升斜率允许达到的速度：

\[
v_k^{reach}
=v_{k-1}^{cmd}+a_{slew}\Delta t_k
\]

几何轨迹的共同预测距离为：

\[
H_k=
\operatorname{clip}
\left(
0.8+0.9\max(|v_{m,k}|,v_k^{reach}),
1.2,3.2
\right)
\]

所有正常转角行在同一个 \(H_k\) 上计算几何，这避免不同速度候选使用不同
碰撞地图。速度维随后复用同一转角行的自由距离。

生产参数下：

- `path_step=0.04 m`；
- \(H_k\in[1.2,3.2]\ \mathrm m\)；
- 离散姿态数为
  \(\lceil H_k/0.04\rceil+1\)。

实现用 `linspace(0,H_k,N)` 均匀取样，所以实际相邻弧长不大于
`0.04 m`，不保证每一段恰好等于 `0.04 m`。

---

## 7. 当前可达转角集合

### 7.1 全局基础格点

全局基础集合包含：

\[
\mathcal D^{global}=
\operatorname{unique}\left(
\operatorname{clip}\left(
\operatorname{linspace}
(\delta_{\min},\delta_{\max},29)
\cup\{\delta_{k-1},0,\delta_h\},
\delta_{\min},\delta_{\max}
\right)
\right)
\]

其中提示转角由：

\[
\kappa_h=\frac{2\sin\theta_h}{1.20},
\qquad
\delta_h=\arctan(L\kappa_h)
\]

得到。

### 7.2 单周期可达窗口

生产转角命令变化率上限为
\(\dot\delta_{\max}=1.8\ \mathrm{rad/s}\)。当前窗口为：

\[
\delta_k^{lo}=
\max(\delta_{\min},
\delta_{k-1}-\dot\delta_{\max}\Delta t_k)
\]

\[
\delta_k^{hi}=
\min(\delta_{\max},
\delta_{k-1}+\dot\delta_{\max}\Delta t_k)
\]

最终候选为：

\[
\mathcal D_k=
\operatorname{unique}\left(
\operatorname{clip}
(\mathcal D^{global},\delta_k^{lo},\delta_k^{hi})
\cup\{\delta_k^{lo},\delta_k^{hi}\}
\right)
\]

全局唯一候选最多 32 个。因为 29 点基础格点已经包含全局两端，裁剪后必然
包含当前窗口两端，显式再次加入窗口端点不会提高上界；所以局部唯一候选也
最多 32 个，实际数量会因裁剪和去重而减少。

这里是“先构造可下发候选，再评分”，不是先选一个不可达转角后再裁剪。因此：

\[
\delta_{\min}\le\delta_k\le\delta_{\max}
\]

\[
|\delta_k-\delta_{k-1}|
\le\dot\delta_{\max}\Delta t_k
\]

对规划器连续输出成立。

---

## 8. 两圆车体包络与自由距离

### 8.1 由矩形推导两圆

配置车体矩形纵向范围为：

\[
x\in[x_r,x_f]=[-0.18,0.38]\ \mathrm m
\]

半宽为：

\[
w=0.18\ \mathrm m
\]

令车长 \(\ell=x_f-x_r=0.56\ \mathrm m\)，
\(q=\ell/4=0.14\ \mathrm m\)。两个圆心相对车辆参考点的纵向偏置：

\[
o_1=x_r+q=-0.04\ \mathrm m
\]

\[
o_2=x_f-q=0.24\ \mathrm m
\]

共同半径：

\[
R_c=\sqrt{q^2+w^2}
=\sqrt{0.14^2+0.18^2}
\approx0.228\ \mathrm m
\]

矩形前后两半中的任一点，相对对应圆心满足
\(|x-o_j|\le q, |y|\le w\)，所以两个圆的并集覆盖配置矩形。

### 8.2 轨迹上的圆心

第 \(j\) 个圆在弧长 \(s\) 的圆心为：

\[
c_j(s)=
\begin{bmatrix}x(s)\\y(s)\end{bmatrix}
+o_j
\begin{bmatrix}\cos\psi(s)\\\sin\psi(s)\end{bmatrix}
\]

若任一障碍端点满足：

\[
\|p_n-c_j(s_m)\|^2<R_c^2
\]

则离散姿态 \(s_m\) 判为碰撞。

### 8.3 自由距离和净空

若第一个碰撞采样点索引为 \(m_c\)，则：

\[
d_i^{free}=s_{\max(0,m_c-1)}
\]

即返回碰撞点之前最后一个离散姿态的弧长。若预测段内无碰撞，则：

\[
d_i^{free}=H_k
\]

轨迹净空只在这个已知安全前缀上计算：

\[
q_i^{clear}=
\max\left(
0,
\min_{\substack{s_m\le d_i^{free}\\n,j}}
\|p_n-c_j(s_m)\|-R_c
\right)
\]

若预测段没有任何障碍端点，代码把净空诊断值设为 `10 m`。若车辆初始离散
姿态已经碰撞，则 \(d_i^{free}=0\)，净空被截断为零。

这样不会把已知碰撞点之后的距离误算进净空。但它仍只是：

- `0.04 m` 弧长离散；
- 离散姿态上的两圆保守外包络；
- 压缩激光端点；
- 当前单帧局部观测；

下的碰撞检查，不是连续时间精确矩形 swept-volume 证明。

---

## 9. 每条转角轨迹的硬速度包络

对每个转角候选 \(\delta_i\)，定义曲率
\(\kappa_i=\tan\delta_i/L\)。

### 9.1 几何硬门槛

正常运动要求：

\[
d_i^{free}\ge d_{hard}=0.55\ \mathrm m
\]

不满足该条件的轨迹行不能进入正常联合运动集合。

### 9.2 可见距离上限

扣除视距余量：

\[
d_i^u=\max(0,d_i^{free}-m_{vis}),
\qquad m_{vis}=0.22\ \mathrm m
\]

速度评价时域为 \(T_J=1.0\ \mathrm s\)，软 TTC 为
\(T_{soft}=0.8\ \mathrm s\)。Joint v4 使用二者较大值：

\[
T_{vis}=\max(T_{soft},T_J)
\]

\[
v_i^{vis}=\frac{d_i^u}{T_{vis}}
\]

这使候选执行距离不会超过已认证的安全前缀：

\[
v_{ij}T_J+m_{vis}\le d_i^{free}
\]

代码在评分矩阵上再次检查该不等式，作为数值防御。

### 9.3 候选曲率的横向加速度上限

由：

\[
a_y=v^2|\kappa|
\]

得到：

\[
v_i^{lat}=
\sqrt{
\frac{a_{y,\max}}
{\max(|\kappa_i|,0.05)}
}
\]

其中：

\[
a_{y,\max}=1.50\ \mathrm{m/s^2}
\]

\(0.05\ \mathrm{m^{-1}}\) 是近直线曲率的数值下限；生产全局速度上限远低于
该下限在直线处给出的理论速度。

### 9.4 当前实测状态硬检查

Joint v4 不只检查候选命令，还检查车辆当前速度能否接受候选曲率。为了避免
加速时 odom 滞后使检查过于乐观，定义：

\[
v_k^{cur}=
\max\left(
|v_{m,k}|,\max(v_{k-1}^{cmd},0)
\right)
\]

然后要求：

\[
(v_k^{cur})^2|\kappa_i|
\le a_{y,\max}
\]

当 \(v_k^{cur}>0.20\ \mathrm{m/s}\) 时，还要求：

\[
\frac{d_i^u}{v_k^{cur}}
\ge T_{hard}=0.55\ \mathrm s
\]

这避免车辆尚未减速时切入一个当前横向动态或当前 TTC 已不可接受的转角行。

### 9.5 延迟—制动距离硬上限

设部署采用的端到端控制/制动建立延迟为 \(\tau\)，保守有效制动减速度为
\(a_b\)。当前行首先必须满足：

\[
v_k^{cur}\tau+
\frac{(v_k^{cur})^2}{2a_b}
\le d_i^u
\]

生产暂定值为：

\[
\tau=0.20\ \mathrm s,\qquad
a_b=1.50\ \mathrm{m/s^2}
\]

候选速度还必须满足：

\[
v\tau+\frac{v^2}{2a_b}\le d_i^u
\]

解二次不等式的正根：

\[
v_i^{brake}=
-a_b\tau+
\sqrt{(a_b\tau)^2+2a_bd_i^u}
\]

该根直接作为硬 cap，不会因为命令减速斜率而重新高于安全目标。若当前物理
速度估计已经不能满足第一条不等式，整条转角行置为零速。

这是基于静态障碍、恒定延迟、至少可达到 \(a_b\) 的有效减速度、正确速度估计
和当前离散扫描前缀的**标量制动证书**。若实车最差制动能力低于配置值，或尾
延迟高于配置值，证书前提不成立。

### 9.6 模式速度上限与机会式高速许可

\[
\beta_c=
\operatorname{smoothstep}
\left(
\operatorname{clip}\left(\frac{c_k-0.45}{0.20},0,1\right)
\right),
\qquad
v_k^{base}=0.80+0.40\beta_c
\]

其中高速资格行集合 \(\mathcal E_k\) 同时要求：

\[
\begin{aligned}
c_k&\ge0.60,\\
|\theta_{h,k}|&\le0.35\ \mathrm{rad},\\
d_i^{free}&\ge H_k-\frac{\Delta s}{2},\\
q_i^{clear}&\ge0.12\ \mathrm m,\\
|\kappa_i|&\le0.35\ \mathrm{m^{-1}},\\
\text{cautious}_k&=\mathrm{false}.
\end{aligned}
\]

只有连续 3 帧至少存在一个资格行，\(z_k^{fast}\) 才置一。生产配置
`latched_fast_permit=true`：正常运动期间，单帧置信度、提示角或动态预测距离
抖动不再撤销这个**软性能授权**；谨慎状态、规划器 reset/stop 或不存在正常
鲁棒轨迹时仍会撤销。它不是安全证书，不能保持任何最终速度硬帽。

授权后，对每条行计算固定空间导向距离
\(g_i=\min(d_i^{free},1.20)\) 和方向误差：

\[
e_i^{align}=
\left|
\operatorname{wrap}(\kappa_i g_i-\theta_{h,k})
\right|
\]

\[
w_i^{fast}=
\operatorname{smoothstep}
\left(
\operatorname{clip}
\left(
1-\frac{e_i^{align}}{2(0.35)},0,1
\right)
\right)
\]

模式性能帽为：

\[
v_i^{mode}=
\begin{cases}
0.60,&\text{启动谨慎期}\\
v_k^{base}+w_i^{fast}(2.00-v_k^{base}),
&z_k^{fast}=1\\
v_k^{base},&z_k^{fast}=0
\end{cases}
\]

因此对齐的高速弯行可以由连续横向物理帽决定速度，忽略方向提示的浅弯行则
不会获得完整 2.00 m/s 权限。高速授权不绕过几何、TTC、制动、横向动态或
加速窗口；这些硬约束仍逐帧立即生效。

若存在横摆率输入，候选行的模型残差为：

\[
e_{\omega,i}=
|\omega_{m,k}-v_{m,k}\kappa_i|
\]

旧实现以 \(e_{\omega,i}=0.80\) 为二元门，会让极小 IMU 波动触发
`1.20 -> 0.60 m/s` 跳变。生产实现改为：

\[
\beta_{\omega,i}=
\operatorname{smoothstep}
\left(
\operatorname{clip}
\left(
\frac{e_{\omega,i}-0.60}{1.00-0.60},0,1
\right)
\right)
\]

\[
v_i^{residual}
=2.00-\beta_{\omega,i}(2.00-0.60)
\]

并令模式帽不高于 \(v_i^{residual}\)。同时，实测横摆率给出独立的连续物理
横向速度根：

\[
v^{lat,measured}
=
\frac{a_{y,\max}}{\max(|\omega_{m,k}|,0.05)}
\]

最终横向帽取预测曲率根与实测横摆根的较小者。残差只是连续软一致性线索；
实测横向物理帽仍在当帧生效。

### 9.7 命令加速可达上限

正向命令速度上升满足：

\[
v_k^{acc}=
v_{k-1}^{cmd}
+a_{slew}\Delta t_k
\]

生产值：

\[
a_{slew}=0.80\ \mathrm{m/s^2}
\]

最终每行速度上限：

\[
v_i^{limit}=
\min\left(
v_{cap},
v_i^{vis},
v_i^{brake},
v_i^{lat},
v_i^{mode},
v_k^{acc}
\right)
\]

其中绝对 \(v_{cap}=2.00\ \mathrm{m/s}\)，但未获 fast 权重的正常行仍受
`0.80～1.20 m/s` 连续置信度性能帽约束，谨慎状态为 `0.60 m/s`。违反当前
TTC、延迟—制动距离或当前横向动态硬检查的行，其 \(v_i^{limit}\) 直接置零。

命令可以立即降低或归零，因此这里只能推出“正向命令加速率受限”，不能推出
物理车辆会立即跟随降速命令。制动证书依赖实车至少达到配置的保守有效减速度。

---

## 10. 速度格点与联合可行集合

生产每条转角行使用 \(N_v=7\) 个正速度档：

\[
v_{ij}=
\frac{j}{N_v}v_i^{limit},
\qquad j=1,\ldots,N_v
\]

由于 \(N_\delta\le32\)，正常层每周期最多形成
\(32\times7=224\) 个联合命令对。

零速度不作为正常运动评分列；若没有正速度可行对，则进入专门的停车或恢复
逻辑。

正常联合可行集合可以写为：

\[
\mathcal A_k=
\left\{
(\delta_i,v_{ij})\ \middle|\
\begin{aligned}
&\delta_i\in\mathcal D_k,\quad v_{ij}>0\\
&d_i^{free}\ge d_{hard}\\
&v_{ij}\le v_i^{limit}\\
&v_{ij}T_J+m_{vis}\le d_i^{free}\\
&|v_{m,k}|^2|\kappa_i|\le a_{y,\max}\\
&\text{当前硬 TTC 成立}
\end{aligned}
\right\}
\]

几何碰撞张量只按转角行计算一次，随后所有速度档复用该行
\(d_i^{free}\)、\(q_i^{clear}\) 和轨迹姿态。这是 Joint v4 能以较低计算成本
完成二维搜索的关键。

---

## 11. Joint v4 目标函数

### 11.1 两种不同的评价距离

对候选对 \((i,j)\)，一秒执行弧长为：

\[
s_{ij}=
\min(d_i^{free},v_{ij}T_J)
\]

方向提示属于空间几何观测，不应因为候选速度不同而改变评价位置。因此同一
转角行的固定空间导向距离为：

\[
s_i^g=\min(d_i^{free},1.20\ \mathrm m)
\]

在离散轨迹上选择不超过 \(s_i^g\) 的最近姿态：

\[
(x_i^g,y_i^g,\psi_i^g)
\]

同一转角行的 7 个速度档共享这个导向姿态。

### 11.2 解析执行端点

短时执行端点不使用离散索引，而在真实 \(s_{ij}\) 处解析计算：

\[
\psi_{ij}^e=\kappa_i s_{ij}
\]

\[
(x_{ij}^e,y_{ij}^e)=
\begin{cases}
\left(
\dfrac{\sin\psi_{ij}^e}{\kappa_i},
\dfrac{1-\cos\psi_{ij}^e}{\kappa_i}
\right),&|\kappa_i|\ge10^{-7}\\[8pt]
(s_{ij},0),&|\kappa_i|<10^{-7}
\end{cases}
\]

解析端点避免低速阶段因 `path_step` 量化而让多个速度档落在同一个离散姿态。

### 11.3 置信度调制的净进度方向

令车辆正前方单位向量为：

\[
e_x=(1,0)
\]

方向提示单位向量为：

\[
u_h=(\cos\theta_h,\sin\theta_h)
\]

Joint v4 采用：

\[
u(c)=
\frac{(1-c)e_x+cu_h}
{\|(1-c)e_x+cu_h\|}
\]

低置信度时优先评价车辆坐标系的前向净位移；高置信度时逐步转为沿走廊提示
方向的净位移。

### 11.4 评分分量

#### 1. 潜在安全前进长度

\[
P_i=\min\left(1,\frac{d_i^{free}}{H_k}\right)
\]

#### 2. 短时净进度

\[
E_{ij}=
\operatorname{clip}
\left(
\frac{u(c)^T(x_{ij}^e,y_{ij}^e)}
{v_{cap}T_J},
0,1
\right)
\]

这里奖励的是端点净位移，不是沿圆弧累计的路程。

#### 3. 固定空间点方向一致性

\[
A_i=
\frac{1+\cos(\psi_i^g-\theta_h)}{2}
\]

#### 4. 完整预测段净空

\[
C_i=
\begin{cases}
\operatorname{clip}
\left(\dfrac{q_i^{clear}}{0.80},0,1\right),
&d_i^{free}\ge H_k-\dfrac{\Delta s}{2}\\
0,&\text{预测段内已有已知碰撞终点}
\end{cases}
\]

该掩码避免奖励一条虽然短前缀净空较大、但在预测段内已经撞到已知障碍的
轨迹。

#### 5. 执行后的终端余量

\[
R_{ij}=
\operatorname{clip}
\left(
\frac{d_i^{free}-s_{ij}}{0.80},
0,1
\right)
\]

#### 6. 提示射线居中度

固定导向点的目标横向位置：

\[
y_i^{target}=
\tan(\theta_h)\max(x_i^g,0.20)
\]

\[
Q_i=
1-\min\left(
1,
\frac{|y_i^g-y_i^{target}|}{0.80}
\right)
\]

该项只按走廊置信度 \(c\) 加权。

#### 7. 转角变化代价

\[
D_i=
\frac{|\delta_i-\delta_{k-1}|}
{\delta_{\max}-\delta_{\min}}
\]

#### 8. 绝对曲率代价

\[
K_i=
\frac{|\kappa_i|}
{\max(|\kappa_{\min}|,|\kappa_{\max}|)}
\]

#### 9. 短时横摆扫角代价

\[
Y_{ij}=
\operatorname{clip}
\left(
\frac{|\psi_{ij}^e|}{1.20},
0,1
\right)
\]

#### 10. 横向加速度利用率

\[
L_{ij}=
\operatorname{clip}
\left(
\frac{v_{ij}^2|\kappa_i|}{a_{y,\max}},
0,1
\right)
\]

只有方向提示确实要求明显转弯时，才逐步启用该软代价：

\[
G(\theta_h)=
\operatorname{clip}
\left(
\frac{|\theta_h|-0.20}{0.60},
0,1
\right)
\]

### 11.5 生产目标函数

生产 `yaw_rate_preview_s=0`，可选动态横摆预览项关闭。当前评分为：

\[
\boxed{
\begin{aligned}
J_{ij}={}&
0.7P_i
+2.0E_{ij}
+1.2A_i
+0.8C_i\\
&+0.8R_{ij}
+0.6cQ_i
-0.35D_i
-0.15K_i\\
&-0.20Y_{ij}
-0.60G(\theta_h)L_{ij}
\end{aligned}}
\]

若启用实验性的事件门控横摆预览，代码还会增加一个“候选执行横摆与剩余提示
航向一致”的动态项；当前生产参数使其权重实际为零。

### 11.6 为什么速度维不是伪联合

若目标函数对同一转角行随速度单调增加，那么二维搜索会退化成“每行总选最大
速度”。Joint v4 中：

- \(E_{ij}\) 使用圆弧解析端点，转弯时不一定随弧长单调增加；
- \(R_{ij}\) 随执行距离增加而下降；
- \(Y_{ij}\) 随横摆扫角增加；
- \(L_{ij}\) 随速度平方增加；
- 可见距离不等式直接排除过快速度档。

因此较低速度档可以在同一曲率行或不同曲率行上获得更高总分。MCO 三 seed
正式 trace 的 8112 个运动周期中，以
`raw_speed < selected_row_speed_limit - 1e-6` 定义“选中内部速度档”，共有
562 个周期，即 `6.93%`。其余大多数周期选择所在行上限；这个统计说明速度维
确实可以改变最优列，但不应被解释为多数周期都主动降档。

---

## 12. 已观测环绕的强化机制与 v4 抑制

### 12.1 旧评分的速度—航向共振假说

旧联合评分曾在随速度变化的 \(s=vT\) 处比较候选航向：

\[
\psi(vT)=\kappa vT
\]

如果方向提示饱和在 \(\theta_h\)，则满足：

\[
\kappa vT\approx\theta_h
\]

的候选会得到很高方向一致性。生产最大左转曲率约为：

\[
\kappa_{\max}
=\frac{\tan(0.40)}{0.25}
\approx1.691\ \mathrm{m^{-1}}
\]

反应模式速度为 \(0.80\ \mathrm{m/s}\)，\(T=1\ \mathrm s\)，于是：

\[
\kappa_{\max}vT
\approx1.691\times0.80\times1
\approx1.353\ \mathrm{rad}
\]

它几乎等于方向提示裁剪值 \(1.35\ \mathrm{rad}\)。这会形成一个自洽反馈：

1. 大转角使一秒后航向“看起来匹配”饱和提示；
2. 评分继续选择同一大转角和速度；
3. 车辆绕圆运动，但累计弧长持续增长；
4. 局部扫描和饱和提示重复产生相似候选排序。

该代数关系与已观测稳定环绕一致，是一个明确的评分强化机制；现有有限回归
不能单独证明它是环绕产生的唯一因果来源。

### 12.2 v4 的四个抑制机制

Joint v4 同时采取：

1. **固定空间导向点：**
   \(A_i\) 和 \(Q_i\) 在 \(s_i^g=\min(d_i^{free},1.20)\) 处评价，同一转角行
   不再因速度不同改变方向评价位置。

2. **净位移替代累计弧长：**
   \(E_{ij}\) 使用解析端点在出口方向上的投影。绕圆可以累计很长弧长，但净
   位移不会无限增长。

3. **终端余量：**
   \(R_{ij}\) 惩罚一秒执行后耗尽已知自由前缀的候选。

4. **横摆和横向动态软代价：**
   \(Y_{ij}\) 与 \(G(\theta_h)L_{ij}\) 压低大扫角、高动态占用的速度—曲率对。

这些修改移除了评分中上述特定
\(\kappa vT\approx\theta_h\) 速度耦合，并在三个固定回归用例中没有再次出现
所定义的稳定圆环判据；它们不能证明系统不存在其他地图、提示状态或离散参数
导致的局部环绕。

---

## 13. 无正常解时的分层处理

Joint v4 不会把“无正速度候选”统一处理成任意转向爬行，而是区分多种情况。

### 13.1 有几何行但没有正速度对

若仍存在满足几何门槛的转角行，但所有行的速度上限为零，则输出零速，并用：

\[
J_i^{stop}=
\min\left(1,\frac{d_i^{free}}{H_k}\right)
+0.25\operatorname{clip}
\left(\frac{q_i^{clear}}{0.80},0,1\right)
-0.10D_i
-0.10|\kappa_i|
\]

选择停车时的转角。优先集合仍考虑当前实测横向动态是否允许该曲率。

### 13.2 当前窗口无稳健圆弧，但全局存在

单周期转角窗口可能因上一转角而过窄，使当前窗口内没有
\(d_i^{free}\ge0.55\) 的圆弧，但全转角范围存在安全方向。

在车辆和上一命令速度均不超过：

\[
v_{rec,threshold}=0.05\ \mathrm{m/s}
\]

时，规划器：

1. 在全局转角集合中寻找自由距离接近最大值的轨迹；
2. 用净空、转角变化和曲率进行轻量排序；
3. 只把转角向全局目标推进一个实际可达步长；
4. 输出零速度。

这利用了“静止时转向仍是可执行动作”，防止相同狭窄转角窗口永久重复。

### 13.3 Close-quarter creep

若全转角范围也不存在稳健恒曲率圆弧，且保持周期达到配置阈值，内部恒曲率
层可放宽到：

\[
d_i^{free}\ge
\max(m_{vis}+\Delta s,d_{creep})
\]

生产值为：

\[
\max(0.22+0.04,0.18)=0.26\ \mathrm m
\]

并把速度限制到：

\[
v\le0.10\ \mathrm{m/s}
\]

creep 仍使用同一 TTC、可见距离、当前横向动态、加速窗口和联合目标函数；
它只替换几何门槛并增加 `0.10 m/s` 速度帽。

这是停止附近的局部脱困机制，不是正常运动安全距离的替代。

---

## 14. 两段曲率恢复

### 14.1 为什么单一圆弧可能无解

正常格点假设整段预测轨迹采用一个固定曲率。窄 S 弯可能需要：

- 先用 \(\delta_1\) 绕过近侧边界；
- 再用相反或较小的 \(\delta_2\) 对准远侧出口。

有限采样库中的单圆弧可能都在远处碰撞，但一条短拼接轨迹仍可能具有可用
前缀。Joint v4 只在正常恒曲率选择返回不可行、没有正在执行零速全局转角
恢复、并且：

\[
|v_{m,k}|\le0.05\ \mathrm{m/s}
\]

时尝试两段恢复。

### 14.2 两段路径模型

设切换距离：

\[
s_{sw}=0.20\ \mathrm m
\]

恢复预测距离：

\[
H_2=1.20\ \mathrm m
\]

曲率：

\[
\kappa_1=\frac{\tan\delta_1}{L},
\qquad
\kappa_2=\frac{\tan\delta_2}{L}
\]

第一段：

\[
0\le s\le s_{sw}
\]

直接使用恒曲率解析轨迹
\((p_1(s),\psi_1(s))\)。

第二段令：

\[
\sigma=s-s_{sw}
\]

在第一段末端坐标系中生成局部圆弧
\((p_2^{local}(\sigma),\psi_2^{local}(\sigma))\)，再通过 SE(2) 拼接：

\[
p(s)=
p_1(s_{sw})
+R(\psi_1(s_{sw}))
p_2^{local}(\sigma)
\]

\[
\psi(s)=
\psi_1(s_{sw})
+\psi_2^{local}(\sigma)
\]

因此路径在切换点的位置和航向连续，但曲率允许不连续。

### 14.3 候选集合

第一段基础格点是在当前可达转角窗口中的 5 点：

\[
\mathcal D_1^{base}
=\operatorname{linspace}
(\delta_k^{lo},\delta_k^{hi},5)
\]

并加入上一转角和提示转角后裁剪、去重。

第二段基础格点是在全局转角范围中的 9 点：

\[
\mathcal D_2^{base}
=\operatorname{linspace}
(\delta_{\min},\delta_{\max},9)
\]

并加入零转角和提示转角后裁剪、去重。

所以 YAML 中的“`5 x 9`”是基础格点规模；加入锚点后，第一段最多 7 个、
第二段最多 11 个，实际最多评价 \(7\times11=77\) 对。

### 14.4 两段轨迹碰撞与评分

拼接路径继续使用相同的：

- `0.04 m` 路径离散；
- 两圆车体包络；
- 障碍端点集合；
- 安全前缀净空。

只保留：

\[
d_{12}^{free}\ge0.55\ \mathrm m
\]

的组合。

这里的 \(0.55\ \mathrm m\) 只要求存在该长度的安全前缀，并不要求整个
\(1.20\ \mathrm m\) 两段预测都无碰撞。

令拼接路径安全前缀末端为
\((x_{12},y_{12},\psi_{12})\)，则：

\[
A_{12}=
\frac{1+\cos(\psi_{12}-\theta_h)}{2}
\]

\[
P_{12}=
x_{12}\cos\theta_h+y_{12}\sin\theta_h
\]

两段评分为：

\[
\begin{aligned}
J_{12}={}&
2.0\operatorname{clip}
\left(\frac{d_{12}^{free}}{H_2},0,1\right)
+1.2A_{12}\\
&+0.8\operatorname{clip}
\left(\frac{P_{12}}{H_2},0,1\right)
+0.4\operatorname{clip}
\left(\frac{q_{12}^{clear}}{0.80},0,1\right)\\
&-0.10
\frac{|\delta_1-\delta_{k-1}|}
{\delta_{\max}-\delta_{\min}}
-0.05
\frac{|\delta_2-\delta_1|}
{\delta_{\max}-\delta_{\min}}
\end{aligned}
\]

### 14.5 只执行第一段

恢复速度为：

\[
v_{rec}=
\min(v_{creep},a_{slew}\Delta t_k)
\]

在名义 \(\Delta t=0.10\ \mathrm s\) 下：

\[
v_{rec}=\min(0.10,0.80\times0.10)
=0.08\ \mathrm{m/s}
\]

下发前再次检查：

\[
v_{rec}T_J+m_{vis}
\le d_{12}^{free}
\]

最终只输出：

\[
(\delta_1,v_{rec})
\]

\(\delta_2\) 不会被排队开环执行。下一帧重新扫描、重新生成两段组合并重新选择，
所以它只是当前观测下的 `0.55 m` 有限前缀几何见证。

虚拟第二段 \(\delta_2\) 没有单独施加舵机 slew、TTC 或横向加速度硬门；这些
通用速度硬门实际上也没有对 \(\delta_1\) 重新调用。compound 明确检查的是：

- \(\delta_1\) 位于当前单周期转角可达窗口；
- 拼接轨迹 \(d_{12}^{free}\ge0.55\ \mathrm m\)；
- \(v_{rec}\le0.10\ \mathrm{m/s}\)；
- \(v_{rec}T_J+m_{vis}\le d_{12}^{free}\)。

低恢复速度使生产最大曲率下的名义横向加速度很小，但这不是代码重新执行了
通用横向动态硬门。因此第二段只能称为有限前缀几何见证，不能称为已经认证
可执行的未来控制或完整出口。

在 \(0.08\ \mathrm{m/s}\) 下走完 \(0.20\ \mathrm m\) 需要约
\(2.5\ \mathrm s\)，而配置转角全跨度
\((0.40-(-0.35))/1.8\approx0.42\ \mathrm s\)。这使参数上留有转角变化时间，
但代码没有把真实舵机瞬态、迟滞和跟踪误差积分进两段动力学模型。

---

## 15. 实际调用顺序

每个周期的核心顺序可以概括为：

```text
1. 生成当前可达转角集合
2. 评价所有恒曲率行
3. 若存在稳健几何行：
     计算各行速度上限
     构造速度档并联合评分
     有正速度对 -> 输出最优联合对
     无正速度对 -> 输出停车转角和零速
4. 若当前窗口无稳健行：
     检查全局恒曲率行
     存在全局出口且已接近停止 -> 零速转角恢复
     存在全局出口但尚未停止 -> 零速失败；不进入 creep
     全局也无出口且尚未停止 -> 零速失败
     全局也无出口且接近停止 -> 按周期 hold / close-quarter creep
5. 恒曲率层返回后：
     若结果可行 -> 直接返回
     若正在零速转角恢复 -> 直接返回
     若实测速度 > 0.05 m/s -> 保持失败并停车
     否则搜索两段曲率恢复
6. 两段见证存在且满足视距 -> 输出 delta_1 和低速
   否则 -> 零速
```

两段恢复在恒曲率选择器外层，这一点很重要：

- 它不会覆盖一个正常可行联合对；
- 它不会覆盖正在执行的零速全局转角恢复；
- 它不会在明显残余速度下突然改变方向；
- 它可以在恒曲率 hold 返回不可行时提供更有表达能力的 S 形出口。

特别地，几何行存在但速度全为零时，停车分支返回
`feasible=True, speed=0`，所以外层不会再尝试 compound。另一方面，在全局
也没有稳健圆弧的前四个 hold 周期中，恒曲率层返回不可行；若车辆已经接近
停止，compound 可以立即成功，因此实际顺序不能简化成固定的
“等待 5 帧 creep 后才尝试 compound”。

---

## 16. 滚动时域与命令状态

Joint v4 每个扫描周期都重新求解，不缓存一条多秒轨迹。内部状态至少包括：

- 上一命令转角；
- 上一命令速度；
- 上一局部方向提示；
- 无稳健圆弧持续周期；
- creep 状态；
- 方向冲突事件状态；
- Battle 提示器自身有限状态。

规划器的转角窗口和加速窗口依赖内部“上一条命令”。正常本源运行时，
applied-feedback 包只刷新心跳、来源和诊断，不会每周期把 applied 值回写给
格点；此时系统假设本规划器发布的命令就是其内部状态。

只有来源被覆盖、watchdog 阻塞或重新取得来源时，节点才按 applied envelope
中的转角重置格点，并把内部速度置零；确认本规划器的零速命令已重新取得来源
后才恢复联合搜索。该 envelope 表示 watchdog 已发布的命令，不是 VESC 或车辆
物理执行确认。

因此理论上的连续输出约束依赖内部命令状态与实际命令没有未观测偏差。
planner-core 仿真会直接同步仿真器应用的命令，但没有验证完整 DDS、mux、
watchdog 和底盘执行链。

---

## 17. 计算复杂度

记：

- \(N_\delta\)：当前唯一转角候选数；
- \(N_v=7\)：每行速度档数；
- \(N_o\)：压缩后的障碍端点数；
- \(N_s=\lceil H_k/\Delta s\rceil+1\)：正常轨迹姿态数；
- \(N_1,N_2\)：两段恢复的实际唯一第一、第二转角数；
- \(N_{s,2}=\lceil H_2/\Delta s\rceil+1\)。

正常层首先生成轨迹姿态，再执行两圆—障碍距离检查，主复杂度：

\[
\mathcal O\left(
N_\delta N_s(1+N_o)
\right)
\]

速度格点评分复杂度：

\[
\mathcal O(N_\delta N_v)
\]

因为 \(N_v\) 不重复碰撞计算，二维搜索增加的主要成本远低于几何张量。

按当前实现：

\[
N_\delta\le32,\qquad
N_s\le81
\]

全局恢复转角库最多 32 行；两段恢复最多 77 对，且
\(N_{s,2}=31\)。

两段恢复只在正常层不可行且车辆接近停止时启用，其最坏碰撞成本为：

\[
\mathcal O\left(
N_1N_2N_{s,2}(1+N_o)
\right)
\]

一个依次付出局部恒曲率库、全局恢复库和 compound 库的最坏失败周期可写为：

\[
\mathcal O\left(
(N_{local}+N_{global})N_s(1+N_o)
+N_1N_2N_{s,2}(1+N_o)
+N_{local}N_v
\right)
\]

安全提速版 MCO 最终三 seed 的聚合规划 p95 约为 `10.40 ms`。该数字是指定
Jetson/仿真环境中的实测结果，不是所有平台的复杂度上界或硬实时保证。

---

## 18. 可由实现推出的有限性质

### 性质 0：有限格点上最大值存在

正常层最多评价有限条转角行和有限个速度档，没有迭代数值优化收敛循环。
生产动态横摆预览关闭时，对任一未被硬约束掩码的可行候选，各基础评分项
均有界：

\[
-1.30\le J_{ij}\le6.10
\]

因此只要联合可行集合非空，有限集合上一定存在最大值。代码用扁平数组
`argmax`；精确同分时按升序转角、再按升序速度档选择第一个候选。这给出
确定性 tie-break，但不代表连续控制问题的解唯一。

非运动行和违反 pair visibility 的矩阵元素会被置为 \(-\infty\)，所以
上述区间不是整个原始评分矩阵的数值范围。

有限步数组计算也不等于具有经过证明的 WCET；操作系统调度、数组库和输入
规模仍影响真实执行时间。

### 性质 1：连续规划器输出满足转角边界

\[
\delta_{\min}\le\delta_k\le\delta_{\max}
\]

\[
|\delta_k-\delta_{k-1}|
\le\dot\delta_{\max}\Delta t_k
\]

原因是评分集合本身已经被裁剪到当前可达窗口。

### 性质 2：正向命令速度上升受限

\[
0\le v_k^{cmd}\le v_{cap}
\]

\[
v_k^{cmd}-v_{k-1}^{cmd}
\le a_{slew}\Delta t_k
\]

该性质约束命令，不约束物理车辆的加速度或制动响应。

### 性质 3：正常正速度对具有可见前缀覆盖

\[
v_{ij}T_J+m_{vis}
\le d_i^{free}
\]

这保证候选评分的一秒执行弧长没有超过该离散轨迹当前认证的已知安全前缀。
这里“正常”不代表所有正速度命令都满足
\(d^{free}\ge0.55\ \mathrm m\)：close-quarter creep 的明确例外门槛为
`0.26 m`。creep 和 compound 仍重新检查上述可见前缀不等式。

### 性质 4：候选命令和当前状态均受横向动态门控

正常与 creep 候选速度满足基于 \(a_{y,\max}\) 的曲率速度上限；保守当前速度
还需满足：

\[
(v_k^{cur})^2|\kappa_i|\le a_{y,\max}
\]

但该结论基于无侧滑运动学曲率和正确速度测量，不是轮胎摩擦椭圆保证。
compound 没有重新调用通用横向动态门，但生产恢复速度不超过
`0.10 m/s`，配置最大曲率下的名义
\(v^2|\kappa|\le0.0169\ \mathrm{m/s^2}\)，远低于生产上限。

### 性质 5：正常候选满足假设条件下的标量延迟—制动上限

对于没有被硬掩码排除的正常正速度候选：

\[
v_{ij}\tau+\frac{v_{ij}^2}{2a_b}
\le d_i^u
\]

而候选行还要求：

\[
v_k^{cur}\tau+\frac{(v_k^{cur})^2}{2a_b}
\le d_i^u
\]

这只是在配置的延迟和减速度假设成立时，对当前离散恒曲率前缀给出的标量停车
距离界。它不包含相邻轨迹样本之间的连续 swept volume，也不证明真实执行器
一定实现该减速度。

### 性质 6：两圆覆盖配置矩形

在每个离散姿态，两个闭圆的并集覆盖配置矩形。源码碰撞判据使用严格
\(<R_c^2\)，因此位于矩形内部的已知障碍端点会进入至少一个碰撞圆；恰好位于
圆周等距边界的点不由这个严格判据覆盖。该性质不自动扩展到相邻采样姿态之间
的连续扫掠。

### 性质 7：两段恢复在切换点位姿连续

SE(2) 拼接保证：

\[
\lim_{s\to s_{sw}^{-}}p(s)
=
\lim_{s\to s_{sw}^{+}}p(s)
\]

\[
\lim_{s\to s_{sw}^{-}}\psi(s)
=
\lim_{s\to s_{sw}^{+}}\psi(s)
\]

曲率本身允许在切换点跳变。

---

## 19. 当前不能声称的理论结论

Joint v4 不能声称：

1. 标量延迟—制动证书等价于连续轨迹的完整 DWA admissibility；
2. 每一条正速度候选都存在经过连续车体扫掠验证的完整紧急制动尾迹；
3. 具有递归可行性；
4. 具有连续时间、连续空间的无碰撞证明；
5. 使用精确矩形 swept volume；
6. 对轮胎侧滑、摩擦变化、舵机延迟和执行误差具有鲁棒稳定性证明；
7. 不会产生任何其他稳定环绕、局部死锁或左右分支错误；
8. 对动态障碍、超车或多车交互有效；
9. 具有全局完备性或全局最优性；
10. MCO 三个 seed 的成功可以外推成所有地图和实车绝对安全。
11. applied-feedback 是逐周期底盘物理执行反馈，或足以观测舵机/VESC 跟踪误差。

特别是 \(d_i^{free}\ge0.55\ \mathrm m\) 仍只是局部离散几何门槛。能否停车还
依赖扣除 `visibility_margin` 后的距离、当前速度、配置延迟和制动减速度。
只有这些前提都成立时，当前实现的标量制动不等式才有其限定意义。

---

## 20. 与相关方法的关系

### 20.1 Curvature-Velocity Method

Joint v4 与 CVM 的共同点是直接在曲率—速度空间评价局部可行运动。区别是
Joint v4：

- 面向 Ackermann 转角命令；
- 显式使用单周期转角可达窗口；
- 使用扫描端点两圆包络；
- 使用固定空间导向和反环绕评分；
- 增加停止附近的两段曲率有限前缀见证。

### 20.2 Dynamic Window Approach

Joint v4 具有 DWA 风格的动态命令窗口：

- 转角受上一命令和转角变化率限制；
- 速度上升受上一命令和加速斜率限制；
- 候选在短时轨迹上统一评价。

但它不是完整 DWA，因为：

- 虽有 \(v\tau+v^2/(2a_{brake})\) 标量距离上限，但没有把完整减速过程作为
  连续车体扫掠轨迹重新碰撞检查；
- 没有经过执行器模型验证的完整紧急制动尾迹；
- 窗口主要从上一命令状态出发，只限制正向速度上升和转角命令变化，没有从
  当前物理速度、角速度及完整加减速度边界构造 reachable set；
- admissible set 只建立在当前离散恒曲率前缀和配置的标量制动假设上；
- 减速命令可以立即下降，不代表车辆物理速度立即下降。

准确称谓是：

> 受 CVM/DWA 启发的 Ackermann 联合曲率—速度命令格点。

### 20.3 Model Predictive Control

Joint v4 每帧重规划、具有模型 rollout、有限预测距离、硬约束和目标函数，
可以视作高度受限的一步有限控制集滚动优化。有限控制集、move-blocking 或
确定性本身并不排除 MPC 分类。

但当前工作不把它作为传统多步 MPC 贡献，因为：

- 正常层只优化当前要保持的一组恒定 \((\delta,v)\)，没有显式多步控制序列；
- 使用运动学恒曲率模型，不传播舵机转场和完整车辆动力学；
- 没有终端可行集、递归可行性或闭环稳定性论证；
- 两段层的 \(\delta_2\) 只是有限前缀几何见证，不是已认证并计划执行的第二
  控制动作。

本文采用的称谓是“带短两段有限前缀几何见证的滚动局部格点规划”，不以
“MPC”命名来扩大理论保证。

---

## 21. 生产参数

| 参数 | 生产值 | 理论作用 |
|---|---:|---|
| `wheelbase` | `0.25 m` | 转角—曲率映射 |
| `steering_min/max` | `-0.35 / 0.40 rad` | 全局转角边界 |
| `steering_samples` | `29` | 正常基础转角格点 |
| `steering_slew` | `1.8 rad/s` | 当前可达转角窗口 |
| `speed_samples` | `7` | 每条转角行的速度档 |
| `joint_horizon_s` | `1.0 s` | 联合执行评价时域 |
| `speed_cap` | `2.00 m/s` | 机会式高速行可达到的绝对命令上限 |
| `nominal_speed_cap` | `1.20 m/s` | 非高速资格的正常行上限 |
| `reactive_speed_cap` | `0.80 m/s` | 低走廊置信度上限 |
| `cautious_speed_cap` | `0.60 m/s` | 启动/动态异常降级上限 |
| `confidence_blend_low/high` | `0.45 / 0.65` | 置信度性能帽连续混合区间 |
| `acceleration_slew` | `0.80 m/s²` | 正向命令速度上升窗口 |
| `hard_stop_distance` | `0.55 m` | 正常几何硬门槛 |
| `visibility_margin` | `0.22 m` | 已知自由距离保留量 |
| `soft_ttc` | `0.80 s` | 软视距时域下界 |
| `hard_ttc` | `0.55 s` | 当前实测速度硬 TTC |
| `lateral_acceleration` | `1.50 m/s²` | 曲率速度硬上限 |
| `control_delay_s` | `0.20 s` | 制动建立前的保守端到端延迟假设 |
| `braking_deceleration` | `1.50 m/s²` | 待实测确认的保守有效制动减速度 |
| `fast_min_confidence` | `0.60` | 高速许可的走廊置信度门槛 |
| `fast_max_heading` | `0.35 rad` | 高速许可的方向偏差上界 |
| `fast_max_curvature` | `0.35 m⁻¹` | 高速资格行曲率上界 |
| `fast_min_clearance` | `0.12 m` | 高速资格行附加离散净空 |
| `fast_enter_frames` | `3` | 高速许可进入持久帧数 |
| `latched_fast_permit` | `true` | 正常运动期锁存软性能授权 |
| `yaw_residual_soft/hard` | `0.60 / 1.00 rad/s` | 横摆残差连续降权区间 |
| `absolute_speed_grid` | `false` | 绝对速度格仅作失败消融 |
| `normalized_progress_weight` | `false` | 进度重标仅作失败消融 |
| `path_step` | `0.04 m` | 轨迹碰撞离散间距 |
| `footprint_rear/front` | `-0.18 / 0.38 m` | 车体纵向边界 |
| `footprint_half_width` | `0.18 m` | 车体半宽 |
| `compound_switch_distance` | `0.20 m` | 两段曲率切换位置 |
| `compound_horizon` | `1.20 m` | 两段恢复预测距离 |
| `compound_first_samples` | `5` | 第一段基础格点 |
| `compound_second_samples` | `9` | 第二段基础格点 |
| `creep_speed_cap` | `0.10 m/s` | 停止附近低速上限 |
| `recovery_speed_threshold` | `0.05 m/s` | 恢复层启用速度阈值 |

表中是 `PlannerConfig` 与生产 YAML 显式传入的部署值。不要把
`CurvatureLattice` 裸构造器中仍保留的历史默认
`hard_stop_distance=0.45`、`visibility_margin=0.10` 误写成 v4 生产参数。

参数消融表明，直接全局提高正常/低置信度速度帽会改变窄弯分支和恢复时序；
初版激进提速只在 seed 11 完圈，seed 29/47 均超时。因此当前生产配置只对
连续满足完整高速证据的行释放 `2.00 m/s`，并按 MCO seeds 11/29/47 的完整
圈结果选定，而不是选择某一个 seed 的最快值。`braking_deceleration` 和
`control_delay_s` 仍必须在实车上以最差工况重新标定。

---

## 22. 算法伪代码

```text
function JOINT_V4(scan, v_measured, yaw_rate, dt):
    processed = conservative_scan_process(scan)
    if processed is unhealthy:
        return STOP

    obstacles = disparity_expand_compress_transform(processed)
    theta_h, confidence = direction_prior(processed)

    reachable_speed = previous_speed + accel_slew * dt
    horizon = clip(0.8 + 0.9 * max(abs(v_measured),
                                   reachable_speed),
                   1.2, 3.2)

    steering_bank = reachable_steering_bank(previous_steering,
                                            theta_h, dt)
    rows = evaluate_constant_curvature_paths(
        steering_bank, horizon, obstacles)

    if any row.free_distance >= hard_stop_distance:
        conservative_current_speed = max(abs(v_measured),
                                         previous_command_speed)
        fast_rows = confidence / heading / full-horizon /
                    clearance / curvature gates
        enter fast mode only after 3 consecutive eligible frames
        latch only the soft performance authorization during normal motion
        compute a smooth fast weight from each row's heading alignment

        for each steering row:
            compute visibility, delayed-braking, lateral,
                    mode and acceleration limits
            blend confidence and yaw-residual soft caps continuously
            apply measured-yaw lateral speed root immediately
            reject current-state TTC/braking/lateral violations
            create 7 positive speed levels

        score all feasible (steering, speed) pairs
        if a positive pair exists:
            output argmax score
        else:
            output best stopped steering, speed = 0

    else:
        if a globally safe constant arc exists and vehicle is stopped:
            move steering one reachable step toward it
            output speed = 0
        otherwise:
            update hold / close-quarter creep state

    if constant selector returned infeasible
       and is not steering recovery
       and abs(v_measured) <= recovery threshold:
        evaluate two-stage curvature bank
        if a pair witness passes geometry and visibility:
            output first steering and low recovery speed

    return STOP
```

---

## 23. 实验对理论的支持范围

当前安全提速版的正式 MCO 口径为：

- 参考线长度 `178.944 m`；
- 物理步长 `0.01 s`（100 Hz），规划控制周期 `0.10 s`（10 Hz）；
- 完圈要求净进度至少达到参考线的 `90%`，并发生一次正向起点 wrap；
- Battle 和 Joint v4 具有共同 `2.00 m/s` **绝对执行上界**；
- Joint v4 的 `2.00 m/s` 通过已认证 fast 软授权和逐行方向对齐权重开放，
  其他正常行受 `0.80～1.20 m/s` 连续置信度帽约束，谨慎状态为 `0.60 m/s`；
- Battle 的 intensity 输入为空，仿真未启用其动态障碍分支；
- 只运行 planner core，没有启动 ROS arm、mux、watchdog 或实车底盘链。

安全提速版三个正式回合为：

| Seed | 结果 | 圈时 | 实测均速 | 行驶距离 | 平均横误 |
|---:|---|---:|---:|---:|---:|
| 11 | 完圈，无碰撞 | 200.17 s | 0.902 m/s | 180.595 m | 0.161 m |
| 29 | 完圈，无碰撞 | 200.20 s | 0.902 m/s | 180.532 m | 0.166 m |
| 47 | 完圈，无碰撞 | 207.76 s | 0.876 m/s | 181.876 m | 0.183 m |

相对同一地图、同一 seeds 的原 Joint v4：

| 指标 | 原 Joint v4 | 安全提速版 | 变化 |
|---|---:|---:|---:|
| 完圈 / 碰撞 | 3/3 / 0/3 | 3/3 / 0/3 | 保持 |
| 平均圈时 | 276.19 s | 202.71 s | -26.60% |
| 平均实速 | 0.693 m/s | 0.894 m/s | +28.94% |
| 平均横向误差 | 0.268 m | 0.170 m | -36.5% |
| 转向 TV | 0.115 rad/s | 0.086 rad/s | -25.0% |
| 停车占比 | 2.13% | 0.083% | -96.1% |
| 规划均值 / P95 | 9.99 / 12.14 ms | 9.30 / 10.40 ms | 未恶化 |

共同 `2.00 m/s` 上限下，原始 Battle 三个 seed 都在约 `72.07 m` 处碰撞，
碰撞前平均实速约 `1.931 m/s`，没有有效圈时。准确表述是安全提速 Joint v4
在这组测试中有有效完赛结果，且相对原 Joint v4 圈时更短；不能把 Battle 的
DNF 虚构成圈时，也不能声称 Joint v4 的碰撞前平均速度更高。

高速许可只在约 `14.7%～18.7%` 的控制帧激活，激活帧平均指令约
`1.49～1.53 m/s`，峰值 `2.00 m/s`。这说明改进来自有限直道机会，而不是
整圈取消正常安全帽。

一次更激进的全局提速候选被多 seed 回归否决：seed 11 以 `191.07 s` 完圈，
seed 29 在 `340 s` 时只到 `158.84 m`，seed 47 最终净进度为 `-0.66 m`。
该失败证据保存在
`simulation/results/jointv4_mapless_rh_safe_speed_mco_3seeds/`，不能用单 seed
最快结果替代最终版本。

固定短时回归仍包含 3 个用例，覆盖 2 个已观测环绕失效位置，要求无碰撞、
完成 14 s 时域、末段保持正向进度且不触发稳定圆环判据。连同最终三 seed
MCO 结果，这些实验支持当前固定用例和当前 MCO 起点上的闭环有效性。

它们不支持：

- “Joint v4 在所有地图上都不会环绕”；
- “延迟—制动公式已经保证实车绝对安全”；
- “applied-feedback 是舵角或轮速的物理执行反馈”；
- “单地图三 seed 结果具有统计显著性”。

正式结果见
`simulation/results/jointv4_safe_fast_v2_mco_3seeds/REPORT.md`。样本量只有
\(n=3\)，单地图、单一起点，没有置信区间。论文定稿前还应冻结完整源码树、
YAML、地图、仿真器版本和结果清单，并补做实车制动标定、完整 ROS 安全链
故障注入以及多地图/多起点实验。

---

## 24. 适合硕士论文的创新点表述

建议将 Joint v4 的理论创新表述为：

> 面向无图 Ackermann 车辆，构建一个在单周期可达转角窗口内进行速度—转向
> 联合选择的离散曲率格点。该方法复用每条转角轨迹的几何碰撞结果生成多档
> 速度候选，在可见前缀、含系统延迟的标量制动距离、当前横向动态、模式速度
> 和命令变化硬约束内，以固定空间导向、解析净位移、终端余量和候选横摆扫角
> 代价统一评分；在高置信度、完整预测前缀、低曲率和附加净空同时成立时，
> 通过三帧进入认证、正常运动期软授权锁存和逐行方向对齐连续权重临时扩展
> 高速性能域，同时保持视距、制动、TTC 与横向硬帽逐帧生效；针对有限恒曲率
> 采样库表达能力不足时的停止死锁，再引入只执行第一段的短两段曲率有限前缀
> 几何见证。

可以作为具体技术贡献拆成：

1. **受执行器窗口约束的 Ackermann 转角—速度联合格点；**
2. **针对已识别 \(vT\) 方向评价强化机制的固定空间导向与净位移评分；**
3. **联合候选内的延迟—制动硬 cap 与非对称持久机会式高速可行域；**
4. **恒曲率选择器不可行时、仅在停止附近启用的两段曲率前缀恢复；**
5. **联合候选、扫描自由距离、两圆车体包络，以及内部命令状态和来源切换时
   的零速重获/重置。**

第 5 点中的运行时来源重获尚未包含在本轮 MCO planner-core 性能实验内；若把
它作为论文独立贡献，需要另设 mux、watchdog、applied-feedback 和故障注入
实验，不能用 MCO 圈时替代端到端证据。

不应写成：

- Battle 开口方向算法是本文原创；
- 本方法提出了 DWA 或 CVM；
- 标量制动根公式本身是本文原创；
- 两段曲率恢复等价于 MPC；
- 已获得形式化无碰撞或递归可行性证明。

“创新”在论文中仍需通过充分文献检索、消融实验、多地图/多 seed 统计和实车
对照来支撑；本文档只给出当前实现的理论结构和准确边界。

---

## 25. 源码和验证映射

| 内容 | 文件 |
|---|---|
| Joint v4 主规划组合 | [planner.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/planner.py) |
| 联合格点、评分和恢复 | [curvature_lattice.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/curvature_lattice.py) |
| Battle 等价方向提示 | [battle_opening.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/battle_opening.py) |
| 扫描保守处理 | [scan_model.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/scan_model.py) |
| Disparity 扩展 | [disparity.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/disparity.py) |
| 走廊置信度和 gap 消融 | [corridor.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/corridor.py) |
| 生产参数 | [mapless_reactive.yaml](src/slash_navigation/roboracer_china_2025/config/mapless_reactive.yaml) |
| ROS 节点状态和参数接线 | [mapless_reactive_node.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive_node.py) |
| 来源重获状态机 | [applied_feedback.py](src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/applied_feedback.py) |
| 算法与 applied gate 等单元测试 | [test_mapless_reactive.py](src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py) |
| 固定环绕回归 | [test_joint_orbit_regression.py](simulation/test_joint_orbit_regression.py) |
| Mapless-RH 安全提速取舍与实车边界 | [Joint-v4-Mapless-RH-Safe-Speed.md](Joint-v4-Mapless-RH-Safe-Speed.md) |
| 最终安全提速 MCO 对照 | [REPORT.md](simulation/results/jointv4_safe_fast_v2_mco_3seeds/REPORT.md) |

---

## 26. 理论来源

1. Simmons, R. “The Curvature-Velocity Method for Local Obstacle
   Avoidance.” 1996.
   <https://publications.ri.cmu.edu/the-curvature-velocity-method-for-local-obstacle-avoidance/>
2. Fox, D., Burgard, W., Thrun, S. “The Dynamic Window Approach to
   Collision Avoidance.” 1997.
   <https://doi.org/10.1109/100.580977>
3. Sezer, V., Gokasan, M. “A Novel Obstacle Avoidance Algorithm:
   Follow the Gap Method.” 2012.
   <https://doi.org/10.1016/j.robot.2012.05.021>
4. Otterness, N. “The Disparity Extender Algorithm.” 2019.
   <https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html>
5. Evans, B. et al. “High-performance Racing on Unmapped Tracks using
   Local Maps.” 2024.
   <https://arxiv.org/abs/2401.17732>
6. Rawlings, J. B., Mayne, D. Q., Diehl, M. M. “Model Predictive
   Control: Theory, Computation, and Design.”
   <https://sites.engineering.ucsb.edu/~jbraw/mpc/>
