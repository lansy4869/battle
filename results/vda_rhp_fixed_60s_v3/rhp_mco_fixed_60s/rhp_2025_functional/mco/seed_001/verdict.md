# Verdict: FAIL

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 8458, "committed_trajectories": 463, "ground_truth": 6122, "odometry": 6124, "planner_debug": 470, "planner_profiling": 470, "scans": 6124, "status": 6124}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v3/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "0ff569008ac59b66264872b7de20ac3fdec543303459739e532c830a04426d5c"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v3/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "d82e55dbcde9435b24075a976ffc21998aaf58473f406cdd10db068823e7a563"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5b9215bd638de7d5c93ad3be5a840cf84f3325bbf887d443cfe3067962df23f1"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 61600238159, "end_time_ns": 1784145225281659811, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v3/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "c85d711e89392ee48d4762613cc0c9781e4e1877f69f9d9fb32eb2a7562c1926", "size_bytes": 3380}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v3/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "8c0651419c2f2d42b51bcdb74187a8306fddaaed8cd3286fd4cec82a404f4c36", "size_bytes": 41488384}], "message_count": 34355, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_fixed_60s_v3/rhp_mco_fixed_60s/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784145163681421652}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| candidate_feasible_rate | 0.9446808510638298 | PASS | within threshold |
| commit_handoff_discontinuity_p95_m | 0.05483467653393744 | PASS | within threshold |
| committed_coverage | 0.9851063829787234 | PASS | within threshold |
| deadline_miss_rate | 0.010638297872340425 | FAIL | requires < 0.01 |
| emergency_brake_rate | 0.014893617021276596 | PASS | within threshold |
| fallback_rate | 0.014893617021276596 | PASS | within threshold |
| lateral_error_rms_m | 0.012103486991332662 | PASS | within threshold |
| minimum_clearance_m | 0.6162149734506968 | PASS | within threshold |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.0031493859767913815 | PASS | within threshold |
| mpc_success_rate | 0.997867803837953 | PASS | within threshold |
| odom_age_slope_s_per_s | -0.00011234799912519312 | PASS | within threshold |
| scan_age_slope_s_per_s | -0.00011375712912731071 | PASS | within threshold |
| tracking_error_valid_rate | 0.997872340425532 | PASS | within threshold |

Failed gates: `deadline_miss_rate`
