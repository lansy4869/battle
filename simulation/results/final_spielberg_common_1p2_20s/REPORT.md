# 三算法 F1TENTH Gym 对照结果

本报告由 `simulation/run_three_way_benchmark.py` 自动生成。主对照仅运行规划器核心；没有启动 ROS 图、底盘或硬件。

## 实验口径

- 地图：F1TENTH Gym `spielberg` 闭环赛道；物理步长 0.01 s，控制周期 0.10 s。
- 相同车辆：轴距 0.25 m、车宽 0.36 m、转角 [-0.35, 0.40] rad、转向速率 3.2 rad/s、最大加速度 2.5 m/s²。
- LiDAR：1080 束、4.7 rad 视场、前置 0.27 m；Gym 超量程哨兵统一转为 ROS `+Inf` 无回波。
- 主对照对 Battle 施加与 Slash 相同的 1.20 m/s 执行上限；原始指令仍单独记录。
- `battle_fast2` 直接执行冻结原文件回调；空强度数组表示 Gym 不建模反射强度。
- `Slash-MARC` 从固定提交 `e02768c147b6` 加载部署前的顺序“先选转向、后定速度”版本。
- `Slash-MARC-Joint` 使用当前工作区二维 `(steering, speed)` 联合搜索版本。
- ROS arm/freshness/watchdog 运行时安全链不属于本次赛道规划性能测试。

## 聚合结果

| 控制器 | 回合 | 碰撞率 | 完成时域率 | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 转向 TV rad/s | 规划均值 ms | 规划 P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | 9 | 0.0% | 100.0% | 23.974 | 1.182 | 0.139 | 0.729 | 0.053 | 7.842 | 8.072 |
| slash_marc | 9 | 0.0% | 100.0% | 21.725 | 1.082 | 0.102 | 0.831 | 0.029 | 7.807 | 8.554 |
| slash_marc_joint | 9 | 0.0% | 100.0% | 21.813 | 1.088 | 0.102 | 0.919 | 0.030 | 6.429 | 7.037 |

## 单回合结果

| 控制器 | 场景 | seed | 碰撞 | 时间 s | 进度 m | 行驶距离 m | 均速 m/s | 横向误差 m | 原始最高指令 m/s | 速度截断率 |
|---|---|---:|:---:|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | segment_0 | 11 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.100 | 2.700 | 100.0% |
| battle_fast2 | segment_0 | 29 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.099 | 2.700 | 100.0% |
| battle_fast2 | segment_0 | 47 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.099 | 2.700 | 100.0% |
| battle_fast2 | segment_1 | 11 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.103 | 2.700 | 100.0% |
| battle_fast2 | segment_1 | 29 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.103 | 2.700 | 100.0% |
| battle_fast2 | segment_1 | 47 | 否 | 20.000 | 23.853 | 23.693 | 1.182 | 0.103 | 2.700 | 100.0% |
| battle_fast2 | segment_2 | 11 | 否 | 20.000 | 24.216 | 23.693 | 1.182 | 0.214 | 2.250 | 100.0% |
| battle_fast2 | segment_2 | 29 | 否 | 20.000 | 24.216 | 23.693 | 1.182 | 0.216 | 2.250 | 100.0% |
| battle_fast2 | segment_2 | 47 | 否 | 20.000 | 24.216 | 23.693 | 1.182 | 0.213 | 2.250 | 100.0% |
| slash_marc | segment_0 | 11 | 否 | 20.000 | 21.070 | 20.946 | 1.044 | 0.098 | 1.200 | 0.0% |
| slash_marc | segment_0 | 29 | 否 | 20.000 | 21.865 | 21.787 | 1.086 | 0.099 | 1.200 | 0.0% |
| slash_marc | segment_0 | 47 | 否 | 20.000 | 21.865 | 21.675 | 1.080 | 0.098 | 1.200 | 0.0% |
| slash_marc | segment_1 | 11 | 否 | 20.000 | 21.865 | 21.867 | 1.090 | 0.102 | 1.200 | 0.0% |
| slash_marc | segment_1 | 29 | 否 | 20.000 | 21.865 | 21.856 | 1.089 | 0.100 | 1.200 | 0.0% |
| slash_marc | segment_1 | 47 | 否 | 20.000 | 21.865 | 22.061 | 1.100 | 0.103 | 1.200 | 0.0% |
| slash_marc | segment_2 | 11 | 否 | 20.000 | 21.443 | 21.484 | 1.071 | 0.105 | 1.200 | 0.0% |
| slash_marc | segment_2 | 29 | 否 | 20.000 | 21.842 | 21.786 | 1.086 | 0.106 | 1.200 | 0.0% |
| slash_marc | segment_2 | 47 | 否 | 20.000 | 21.842 | 21.938 | 1.094 | 0.111 | 1.200 | 0.0% |
| slash_marc_joint | segment_0 | 11 | 否 | 20.000 | 22.263 | 22.325 | 1.113 | 0.098 | 1.200 | 0.0% |
| slash_marc_joint | segment_0 | 29 | 否 | 20.000 | 20.672 | 20.730 | 1.033 | 0.098 | 1.200 | 0.0% |
| slash_marc_joint | segment_0 | 47 | 否 | 20.000 | 22.263 | 22.205 | 1.107 | 0.098 | 1.200 | 0.0% |
| slash_marc_joint | segment_1 | 11 | 否 | 20.000 | 21.865 | 21.687 | 1.081 | 0.103 | 1.200 | 0.0% |
| slash_marc_joint | segment_1 | 29 | 否 | 20.000 | 21.467 | 21.531 | 1.073 | 0.103 | 1.200 | 0.0% |
| slash_marc_joint | segment_1 | 47 | 否 | 20.000 | 21.865 | 21.950 | 1.094 | 0.102 | 1.200 | 0.0% |
| slash_marc_joint | segment_2 | 11 | 否 | 20.000 | 21.842 | 21.815 | 1.087 | 0.102 | 1.200 | 0.0% |
| slash_marc_joint | segment_2 | 29 | 否 | 20.000 | 21.842 | 21.998 | 1.098 | 0.105 | 1.200 | 0.0% |
| slash_marc_joint | segment_2 | 47 | 否 | 20.000 | 22.240 | 22.158 | 1.104 | 0.108 | 1.200 | 0.0% |

## 可复现标识

```json
{
  "battle_path": "/home/jetson/Downloads/battle_fast2_node.py",
  "battle_sha256": "0e348d4218b8ccf924a65a6fb35a98addd6ce5918926520c3a566fe1cbe0b69c",
  "battle_speed_cap_mps": 1.2,
  "control_dt_s": 0.1,
  "controllers": [
    "battle_fast2",
    "slash_marc",
    "slash_marc_joint"
  ],
  "duration_s": 20.0,
  "git_head": "e02768c147b65a3b9c74176b4a72e81f06dfdc7a",
  "git_status_short": "M MAPLESS_REACTIVE_REDESIGN.md\n M README.md\n M src/slash_navigation/roboracer_china_2025/config/mapless_reactive.yaml\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/__pycache__/mapless_reactive_node.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/curvature_lattice.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/planner.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/scan_model.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/curvature_lattice.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/planner.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/scan_model.py\n D src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/speed_policy.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive_node.py\n M src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py\n?? Slash-MARC.md\n?? simulation/\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/applied_feedback.cpython-38.pyc\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/applied_feedback.py",
  "joint_worktree_files_sha256": "46903e82c5e31c44917941ecc4187ef882fe7ef070cd32d41f1112e0f06a3d70",
  "map_sha256": "5a4aa6ff77cd21964e3182f3bcc2400433d093dae423808722ad9362ab2c6e04",
  "map_yaml": "/home/jetson/Raceline-Optimization/maps/Spielberg_map.yaml",
  "physics_dt_s": 0.01,
  "planner_parameters": {
    "acceleration_slew": 0.8,
    "cautious_speed_cap": 0.6,
    "collision_fov": 2.3562,
    "disparity_jump": 0.25,
    "footprint_front": 0.38,
    "footprint_half_width": 0.18,
    "footprint_rear": -0.18,
    "hard_stop_distance": 0.45,
    "hard_ttc": 0.55,
    "inflation_radius": 0.12,
    "joint_horizon_s": 1.0,
    "lateral_acceleration": 1.2,
    "maximum_invalid_fraction": 0.35,
    "minimum_hit_fraction": 0.02,
    "no_return_cap": 2.5,
    "path_step": 0.04,
    "reactive_speed_cap": 0.8,
    "sensor_x": 0.27,
    "sensor_y": 0.0,
    "sensor_yaw": 0.0,
    "soft_ttc": 0.8,
    "speed_cap": 1.2,
    "speed_samples": 7,
    "steering_max": 0.4,
    "steering_min": -0.35,
    "steering_samples": 29,
    "steering_slew": 1.8,
    "visibility_margin": 0.1,
    "wheelbase": 0.25
  },
  "reference_path": "/home/jetson/SpaceRacing_win0711_hw/generated/spielberg/Spielberg_reftrack.csv",
  "reference_sha256": "eab0279235b71e4b0668926e811c7226a8caccd7fd6e16299d5edf5599eda006",
  "scenario_set": "segments",
  "seeds": [
    11,
    29,
    47
  ],
  "sequential_head_modules_sha256": "2a407c5322e682d398c4c18c9d26fd619ff1bc1292532dbdbc6354574dbac9ed",
  "sequential_revision": "e02768c147b65a3b9c74176b4a72e81f06dfdc7a",
  "track": "spielberg",
  "track_length_m": 343.32261693425465,
  "vehicle_parameters": {
    "C_Sf": 4.718,
    "C_Sr": 5.4562,
    "I": 0.04712,
    "a_max": 2.5,
    "h": 0.074,
    "length": 0.56,
    "lf": 0.12,
    "lr": 0.13,
    "m": 3.74,
    "mu": 1.0489,
    "s_max": 0.4,
    "s_min": -0.35,
    "sv_max": 3.2,
    "sv_min": -3.2,
    "v_max": 3.0,
    "v_min": -1.0,
    "v_switch": 7.319,
    "width": 0.36
  },
  "workspace": "/home/jetson/slash_ws"
}
```

详细逐回合数据见 `episodes.csv`，10 Hz 轨迹见 `traces.csv`，完整机器可读结果见 `results.json`。
