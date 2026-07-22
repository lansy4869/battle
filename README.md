# Slash-MARC 无图反应式赛车

当前工作区只部署 `mapless_reactive`。系统只依赖实时
`/scan` 和 `/odom`；`/livox/imu` 可用时
仅作为附加限速信息，不需要地图、参考圈、赛道标定或在线训练。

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
优先级人工指令；松开后 0.2 秒自动控制恢复接管。规划器、mux 或命令流
失联时，独立 watchdog 会持续向 VESC 链路发送零速度。
VESC 串口如果断开，整个硬件与规划栈会停机并由 systemd
自动重建，避免单个驱动进程处于“已连串口但无 ROS 数据”的半恢复状态。

算法与依据见 [MAPLESS_REACTIVE_REDESIGN.md](MAPLESS_REACTIVE_REDESIGN.md)。
