# Verdict: FAIL

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 8253, "committed_trajectories": 459, "ground_truth": 6051, "odometry": 6052, "planner_debug": 472, "planner_profiling": 472, "scans": 6052, "status": 6052}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v5_single_thread/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "6bd1a5f8849c73375b1fc588ce04b9a79cd9f9405333bd24dd59528c4e17111d"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v5_single_thread/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "95513d59306ed294291c28ce066c44a10be6c9b7c0556302cfca05bc84366f64"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5731a8f2a55bd6bb759a5712d00bc77c5e3ac4fda316b8b81d29b581abced51d"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 61680328031, "end_time_ns": 1784147279862762088, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v5_single_thread/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "fd85568c1842ea320bd3debe5307a6c162c35379e82a5b496fe668623c1aae1c", "size_bytes": 3380}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v5_single_thread/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "bbf95836bd33f0d7a99a898947880990d922ae8f2cb7f9fc6a17a6c418b3f3af", "size_bytes": 41009152}], "message_count": 33863, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v5_single_thread/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784147218182434057}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| adaptive_consistency_valid_rate | unavailable | PASS | optional unavailable |
| adaptive_evaluation_rate | unavailable | PASS | optional unavailable |
| adaptive_switch_rate | unavailable | PASS | optional unavailable |
| adaptive_trigger_rate | unavailable | PASS | optional unavailable |
| adaptive_trigger_to_switch_success_rate | unavailable | PASS | optional unavailable |
| candidate_feasible_rate | 0.9279661016949152 | PASS | within threshold |
| commit_handoff_discontinuity_p95_m | 0.047832984477281515 | PASS | within threshold |
| committed_coverage | 0.972457627118644 | PASS | within threshold |
| deadline_miss_rate | 0.0211864406779661 | FAIL | requires < 0.01 |
| emergency_brake_rate | 0.02754237288135593 | FAIL | requires <= 0.02 |
| fallback_rate | 0.02754237288135593 | PASS | within threshold |
| lateral_error_rms_m | 0.011828989113897397 | PASS | within threshold |
| minimum_clearance_m | 0.6050072389826626 | PASS | within threshold |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.004275461435317993 | PASS | within threshold |
| mpc_success_rate | 0.9893842887473461 | PASS | within threshold |
| odom_age_slope_s_per_s | -0.00015823657199961339 | PASS | within threshold |
| scan_age_slope_s_per_s | -0.00015747652361607453 | PASS | within threshold |
| tracking_error_valid_rate | 0.9978813559322034 | PASS | within threshold |

Failed gates: `deadline_miss_rate`, `emergency_brake_rate`
