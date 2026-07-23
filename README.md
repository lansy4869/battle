# Slash-MARC 无图反应式赛车

当前工作区只部署 `mapless_reactive`。规划算法的环境/运动输入是实时
`/scan` 和 `/odom`；`/livox/imu` 可用时仅作为附加限速信息。运行安全链还
要求 mux/watchdog 的 `/safety/applied_envelope` 反馈，不需要地图、参考圈、
逐赛道调参或在线训练。

启动服务：

```bash
systemctl --user start mapless-reactive.service
```

服务默认未解锁并持续输出零速度。车辆放上赛道、确认前方净空后解锁：

```bash
./scripts/mapless_control.sh arm
```

停车并取消解锁：

```bash
./scripts/mapless_control.sh disarm
```

查看运行状态：

```bash
./scripts/mapless_control.sh status
```

人工接管使用手柄 LB（按钮 4）作为死手键：只有按住 LB 才会发布最高
优先级人工指令；松开后先完成 planner 零速应用握手，再以谨慎模式恢复
自动控制。规划器、mux 或命令流失联时，独立 watchdog 会持续向 VESC 链路
发送零速度。
VESC 串口如果断开，整个硬件与规划栈会停机并由 systemd
自动重建，避免单个驱动进程处于“已连串口但无 ROS 数据”的半恢复状态。

当前算法总览见 [Slash-MARC.md](Slash-MARC.md)，速度—转向联合搜索理论见
[Joint-v4-Theory.md](Joint-v4-Theory.md)，Mapless-RH 安全提速的取舍、公式、
MCO 结果和实车分级验证边界见
[Joint-v4-Mapless-RH-Safe-Speed.md](Joint-v4-Mapless-RH-Safe-Speed.md)。
历史设计过程保留在
[MAPLESS_REACTIVE_REDESIGN.md](MAPLESS_REACTIVE_REDESIGN.md)。
三算法闭环仿真、联合评分环绕根因、修复消融和固定回归见
[THREE_WAY_SIMULATION_REPORT.md](simulation/THREE_WAY_SIMULATION_REPORT.md)。该性能
对照只运行 planner core；完整 arm、mux、watchdog 和 applied-feedback 安全链
不在这组赛道性能数据内。
