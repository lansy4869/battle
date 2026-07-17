# Verdict: FAIL

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 4150, "committed_trajectories": 2387, "ground_truth": 33040, "odometry": 33040, "planner_debug": 2442, "planner_profiling": 2442, "scans": 33040, "status": 33040}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_lap_v38_sparse_commit_evidence/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "0942088f52d2450e4feedfbd05186933359501cf13b7c2df9f0d6b5525cb6fa0"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_lap_v38_sparse_commit_evidence/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "9512a6e9e206e121d6b7b8a7fae936e27e1518acd06420539485e38d9190196a"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5731a8f2a55bd6bb759a5712d00bc77c5e3ac4fda316b8b81d29b581abced51d"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 332272406706, "end_time_ns": 1784199900282765244, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_lap_v38_sparse_commit_evidence/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "bc83ea18e606bf038df7e040b7cedd600999a70c288a2587adc825faa1fded8d", "size_bytes": 3389}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_lap_v38_sparse_commit_evidence/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "e8be368dec8fd76873ec5bcea1d4bcd7c0965bd53a0c052f48711a291e3bf58f", "size_bytes": 219672576}], "message_count": 143581, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_lap_v38_sparse_commit_evidence/rhp_mco_adaptive_lap/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784199568010358538}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| adaptive_consistency_valid_rate | 0.8537383177570094 | PASS | within threshold |
| adaptive_evaluation_rate | 0.8912952936276551 | PASS | within threshold |
| adaptive_switch_rate | 0.02040816326530612 | PASS | within threshold |
| adaptive_trigger_rate | 0.022897196261682243 | PASS | within threshold |
| adaptive_trigger_to_switch_success_rate | 1.0 | PASS | within threshold |
| candidate_feasible_rate | 0.9279466888796335 | PASS | within threshold |
| commit_handoff_discontinuity_p95_m | 0.04793124273419381 | PASS | within threshold |
| committed_coverage | 0.9774774774774775 | PASS | within threshold |
| deadline_miss_rate | 0.06347256347256347 | FAIL | requires < 0.01 |
| emergency_brake_rate | 0.09623259623259624 | FAIL | requires <= 0.02 |
| fallback_rate | 0.09623259623259624 | FAIL | requires <= 0.05 |
| lateral_error_rms_m | 0.0139988148022464 | PASS | within threshold |
| minimum_clearance_m | 0.4681830764210011 | PASS | within threshold |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.0035396842956542957 | PASS | within threshold |
| mpc_success_rate | 1.0 | PASS | within threshold |
| odom_age_slope_s_per_s | -4.537351476111902e-08 | PASS | within threshold |
| scan_age_slope_s_per_s | -1.766854341657915e-06 | PASS | within threshold |
| tracking_error_valid_rate | 0.9774774774774775 | PASS | within threshold |

Failed gates: `deadline_miss_rate`, `emergency_brake_rate`, `fallback_rate`
