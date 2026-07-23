# 三算法 F1TENTH Gym 对照结果

本报告由 `simulation/run_three_way_benchmark.py` 自动生成。主对照仅运行规划器核心；没有启动 ROS 图、底盘或硬件。

## 实验口径

- 地图：F1TENTH Gym `mco` 闭环赛道；物理步长 0.01 s，控制周期 0.10 s。
- 相同车辆：轴距 0.25 m、车宽 0.36 m、转角 [-0.35, 0.40] rad、转向速率 3.2 rad/s、最大加速度 2.5 m/s²。
- LiDAR：1080 束、4.7 rad 视场、前置 0.27 m；Gym 超量程哨兵统一转为 ROS `+Inf` 无回波。
- 主对照对 Battle 施加与 Slash 相同的 2.00 m/s 执行上限；原始指令仍单独记录。
- `battle_fast2` 直接执行冻结原文件回调；空强度数组表示 Gym 不建模反射强度。
- `Slash-MARC` 从固定提交 `e02768c147b6` 加载部署前的顺序“先选转向、后定速度”版本。
- `Slash-MARC-Joint` 使用当前工作区二维 `(steering, speed)` 联合搜索版本。
- ROS arm/freshness/watchdog 运行时安全链不属于本次赛道规划性能测试。
- 完整圈要求参考线净进度至少达到 90%，并发生一次正向起点 wrap；Gym `done` 不作为终止依据。

## 聚合结果

| 控制器 | 回合 | 碰撞率 | 完整圈率 | 平均完赛时间 s | 平均进度 m | 平均实速 m/s | 平均横向误差 m | 最差前向量测 m | 转向 TV rad/s | 规划均值 ms | 规划 P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | 3 | 100.0% | 0.0% | N/A | 72.071 | 1.931 | 0.169 | 0.217 | 0.089 | 7.849 | 8.043 |
| slash_marc_joint | 3 | 0.0% | 100.0% | 202.710 | 178.944 | 0.894 | 0.170 | 0.326 | 0.086 | 9.295 | 10.396 |

## 单回合结果

| 控制器 | 场景 | seed | 碰撞 | 完整圈 | 终止原因 | 时间 s | 进度 m | 行驶距离 m | 均速 m/s | 横向误差 m | 原始最高指令 m/s | 速度截断率 |
|---|---|---:|:---:|:---:|---|---:|---:|---:|---:|---:|---:|---:|
| battle_fast2 | full_lap | 11 | 是 | 否 | collision | 35.280 | 72.071 | 68.222 | 1.931 | 0.170 | 2.700 | 41.1% |
| battle_fast2 | full_lap | 29 | 是 | 否 | collision | 35.290 | 72.071 | 68.223 | 1.931 | 0.167 | 2.700 | 40.5% |
| battle_fast2 | full_lap | 47 | 是 | 否 | collision | 35.250 | 72.071 | 68.173 | 1.932 | 0.171 | 2.700 | 41.1% |
| slash_marc_joint | full_lap | 11 | 否 | 是 | lap_complete | 200.170 | 178.944 | 180.595 | 0.902 | 0.161 | 2.000 | 0.0% |
| slash_marc_joint | full_lap | 29 | 否 | 是 | lap_complete | 200.200 | 178.944 | 180.532 | 0.902 | 0.166 | 2.000 | 0.0% |
| slash_marc_joint | full_lap | 47 | 否 | 是 | lap_complete | 207.760 | 178.944 | 181.876 | 0.876 | 0.183 | 2.000 | 0.0% |

## 可复现标识

```json
{
  "battle_path": "/home/jetson/Downloads/battle_fast2_node.py",
  "battle_sha256": "0e348d4218b8ccf924a65a6fb35a98addd6ce5918926520c3a566fe1cbe0b69c",
  "battle_speed_cap_mps": 2.0,
  "control_dt_s": 0.1,
  "controllers": [
    "battle_fast2",
    "slash_marc_joint"
  ],
  "duration_s": 340.0,
  "git_head": "e02768c147b65a3b9c74176b4a72e81f06dfdc7a",
  "git_status_short": "M MAPLESS_REACTIVE_REDESIGN.md\n M README.md\n M build/roboracer_china_2025/colcon_command_prefix_setup_py.sh\n M build/roboracer_china_2025/colcon_command_prefix_setup_py.sh.env\n M build/roboracer_china_2025/prefix_override/__pycache__/sitecustomize.cpython-38.pyc\n M build/roboracer_china_2025/roboracer_china_2025.egg-info/SOURCES.txt\n M log/latest\n M log/latest_build\n M src/slash_navigation/roboracer_china_2025/config/mapless_reactive.yaml\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/corridor.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/curvature_lattice.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/planner.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/scan_model.cpython-38.pyc\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/corridor.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/curvature_lattice.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/planner.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/scan_model.py\n D src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/speed_policy.py\n M src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive_node.py\n M src/slash_navigation/roboracer_china_2025/test/__pycache__/test_mapless_reactive.cpython-38-PYTEST.pyc\n M src/slash_navigation/roboracer_china_2025/test/test_mapless_reactive.py\n?? Joint-v4-Theory.md\n?? Slash-MARC.md\n?? build/roboracer_china_2025/colcon_test.rc\n?? build/roboracer_china_2025/pytest.xml\n?? log/build_2026-07-23_12-19-24/\n?? log/latest_test\n?? log/latest_test-result\n?? log/test-result_2026-07-23_12-19-44/\n?? log/test-result_2026-07-23_12-20-18/\n?? log/test-result_2026-07-23_12-37-00/\n?? log/test_2026-07-23_12-19-38/\n?? log/test_2026-07-23_12-20-12/\n?? log/test_2026-07-23_12-36-48/\n?? simulation/\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/applied_feedback.cpython-38.pyc\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/__pycache__/battle_opening.cpython-38.pyc\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/applied_feedback.py\n?? src/slash_navigation/roboracer_china_2025/roboracer_china_2025/mapless_reactive/battle_opening.py\n?? src/slash_navigation/roboracer_china_2025/test/__pycache__/test_mapless_reactive.cpython-27-PYTEST.pyc",
  "joint_parameter_overrides": {},
  "joint_planner_parameters": {
    "acceleration_slew": 0.8,
    "braking_deceleration": 1.5,
    "cautious_speed_cap": 0.6,
    "clearance_score_weight": 0.8,
    "collision_fov": 2.3562,
    "compound_first_samples": 5,
    "compound_horizon": 1.2,
    "compound_recovery_enabled": true,
    "compound_second_samples": 9,
    "compound_switch_distance": 0.2,
    "control_delay_s": 0.2,
    "corridor_minimum_blend": 0.0,
    "corridor_support_threshold": 0.12,
    "creep_min_distance": 0.18,
    "creep_release_frames": 5,
    "creep_speed_cap": 0.1,
    "cue_conflict_threshold": 0.25,
    "cue_maneuver_clear_frames": 5,
    "cue_maneuver_damping_end": 2.0,
    "cue_maneuver_damping_start": 0.8,
    "direction_mode": "battle_opening",
    "disparity_jump": 0.25,
    "fast_enter_frames": 3,
    "fast_max_curvature": 0.35,
    "fast_max_heading": 0.35,
    "fast_min_clearance": 0.12,
    "fast_min_confidence": 0.6,
    "footprint_front": 0.38,
    "footprint_half_width": 0.18,
    "footprint_rear": -0.18,
    "gap_heading_fov": 2.0944,
    "hard_stop_distance": 0.55,
    "hard_ttc": 0.55,
    "heading_slew_rate": 6.0,
    "inflation_radius": 0.12,
    "joint_horizon_s": 1.0,
    "lateral_acceleration": 1.5,
    "maximum_invalid_fraction": 0.35,
    "minimum_hit_fraction": 0.02,
    "no_return_cap": 2.5,
    "nominal_corridor_half_width": 0.9,
    "nominal_speed_cap": 1.2,
    "path_step": 0.04,
    "reactive_speed_cap": 0.8,
    "recovery_speed_threshold": 0.05,
    "sensor_x": 0.27,
    "sensor_y": 0.0,
    "sensor_yaw": 0.0,
    "single_boundary_confidence": 0.25,
    "single_boundary_corridor_weight": 0.7,
    "soft_ttc": 0.8,
    "speed_cap": 2.0,
    "speed_samples": 7,
    "steering_max": 0.4,
    "steering_min": -0.35,
    "steering_samples": 29,
    "steering_slew": 1.8,
    "visibility_margin": 0.22,
    "wheelbase": 0.25,
    "yaw_damping_weight": 1.2,
    "yaw_rate_preview_s": 0.0
  },
  "joint_worktree_files_sha256": "6b8ca332fcb8b717e97fa5a1bb6c14c204418b64c8666a3a9d5f552b8cc0e6b5",
  "map_sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f",
  "map_yaml": "/home/jetson/f1tenth_drl/maps/mco.yaml",
  "physics_dt_s": 0.01,
  "planner_parameters": {
    "acceleration_slew": 0.8,
    "braking_deceleration": 1.5,
    "cautious_speed_cap": 0.6,
    "clearance_score_weight": 0.8,
    "collision_fov": 2.3562,
    "compound_first_samples": 5,
    "compound_horizon": 1.2,
    "compound_recovery_enabled": true,
    "compound_second_samples": 9,
    "compound_switch_distance": 0.2,
    "control_delay_s": 0.2,
    "corridor_minimum_blend": 0.0,
    "corridor_support_threshold": 0.12,
    "creep_min_distance": 0.18,
    "creep_release_frames": 5,
    "creep_speed_cap": 0.1,
    "cue_conflict_threshold": 0.25,
    "cue_maneuver_clear_frames": 5,
    "cue_maneuver_damping_end": 2.0,
    "cue_maneuver_damping_start": 0.8,
    "direction_mode": "battle_opening",
    "disparity_jump": 0.25,
    "fast_enter_frames": 3,
    "fast_max_curvature": 0.35,
    "fast_max_heading": 0.35,
    "fast_min_clearance": 0.12,
    "fast_min_confidence": 0.6,
    "footprint_front": 0.38,
    "footprint_half_width": 0.18,
    "footprint_rear": -0.18,
    "gap_heading_fov": 2.0944,
    "hard_stop_distance": 0.55,
    "hard_ttc": 0.55,
    "heading_slew_rate": 6.0,
    "inflation_radius": 0.12,
    "joint_horizon_s": 1.0,
    "lateral_acceleration": 1.5,
    "maximum_invalid_fraction": 0.35,
    "minimum_hit_fraction": 0.02,
    "no_return_cap": 2.5,
    "nominal_corridor_half_width": 0.9,
    "nominal_speed_cap": 1.2,
    "path_step": 0.04,
    "reactive_speed_cap": 0.8,
    "recovery_speed_threshold": 0.05,
    "sensor_x": 0.27,
    "sensor_y": 0.0,
    "sensor_yaw": 0.0,
    "single_boundary_confidence": 0.25,
    "single_boundary_corridor_weight": 0.7,
    "soft_ttc": 0.8,
    "speed_cap": 2.0,
    "speed_samples": 7,
    "steering_max": 0.4,
    "steering_min": -0.35,
    "steering_samples": 29,
    "steering_slew": 1.8,
    "visibility_margin": 0.22,
    "wheelbase": 0.25,
    "yaw_damping_weight": 1.2,
    "yaw_rate_preview_s": 0.0
  },
  "reference_format": "xy_csv",
  "reference_path": "/home/jetson/f1tenth_drl/maps/mco_centerline.csv",
  "reference_sha256": "f9b2c50ec15ea09d253a726a67c3c7203be7c8228dee5e837a75d15c071cf1da",
  "scenario_set": "lap",
  "scenario_start_poses": {
    "full_lap": [
      0.0,
      0.0,
      0.24497866312686414
    ]
  },
  "seeds": [
    11,
    29,
    47
  ],
  "sequential_head_modules_sha256": "2a407c5322e682d398c4c18c9d26fd619ff1bc1292532dbdbc6354574dbac9ed",
  "sequential_revision": "e02768c147b65a3b9c74176b4a72e81f06dfdc7a",
  "stop_on_lap": true,
  "track": "mco",
  "track_length_m": 178.94373663219153,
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
