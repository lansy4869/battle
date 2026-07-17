# Verdict: PASS

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 464, "committed_trajectories": 441, "ground_truth": 3101, "odometry": 3101, "planner_debug": 443, "planner_profiling": 443, "scans": 3101, "status": 3101}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v52_physical_certificate_early_exit/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "fab940e4c6208b1d27ad6744bcc8ef7befb37478a6a4e05ba93a4229a693d801"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v52_physical_certificate_early_exit/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "10ef5417c52f9b9940c2cd0f43dd13cfae492fa8114f152ffd34053584d7f268"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5731a8f2a55bd6bb759a5712d00bc77c5e3ac4fda316b8b81d29b581abced51d"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 61986956017, "end_time_ns": 1784220771871408703, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v52_physical_certificate_early_exit/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "0d3fec38ecc6b5e18d693f776386eb8ee1fa8139030717b02d21844ca2cacd8e", "size_bytes": 3379}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v52_physical_certificate_early_exit/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "c5a8f69b71ca06f3872e0642e1685009bfb0accbcce1d9936f359a9a383f64d5", "size_bytes": 21155840}], "message_count": 14195, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v52_physical_certificate_early_exit/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784220709884452686}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| adaptive_consistency_valid_rate | 0.9851851851851852 | PASS | within threshold |
| adaptive_evaluation_rate | 0.9142212189616253 | PASS | within threshold |
| adaptive_switch_rate | 0.006772009029345372 | PASS | within threshold |
| adaptive_trigger_rate | 0.007407407407407408 | PASS | within threshold |
| adaptive_trigger_to_switch_success_rate | 1.0 | PASS | within threshold |
| candidate_feasible_rate | 0.9932279909706546 | PASS | within threshold |
| commit_handoff_discontinuity_p95_m | 0.053663138300180435 | PASS | within threshold |
| committed_coverage | 0.9954853273137697 | PASS | within threshold |
| deadline_miss_rate | 0.0 | PASS | within threshold |
| emergency_brake_rate | 0.009029345372460496 | PASS | within threshold |
| fallback_rate | 0.009029345372460496 | PASS | within threshold |
| lateral_error_rms_m | 0.015855157555439318 | PASS | within threshold |
| minimum_clearance_m | 0.5991681160245893 | PASS | within threshold |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.003174057960510254 | PASS | within threshold |
| mpc_success_rate | 1.0 | PASS | within threshold |
| odom_age_slope_s_per_s | 4.7033467265213076e-05 | PASS | within threshold |
| scan_age_slope_s_per_s | 4.7033467265213076e-05 | PASS | within threshold |
| tracking_error_valid_rate | 0.9954853273137697 | PASS | within threshold |
