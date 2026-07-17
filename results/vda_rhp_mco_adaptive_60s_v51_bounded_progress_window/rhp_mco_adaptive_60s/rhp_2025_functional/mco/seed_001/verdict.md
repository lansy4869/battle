# Verdict: PASS

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 450, "committed_trajectories": 442, "ground_truth": 3091, "odometry": 3091, "planner_debug": 442, "planner_profiling": 442, "scans": 3091, "status": 3091}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v51_bounded_progress_window/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "fab940e4c6208b1d27ad6744bcc8ef7befb37478a6a4e05ba93a4229a693d801"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v51_bounded_progress_window/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "8f599126f74c575950bc327d0f89b99f88ece8111957f33631c306f7b3ac64d9"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5731a8f2a55bd6bb759a5712d00bc77c5e3ac4fda316b8b81d29b581abced51d"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 61787736065, "end_time_ns": 1784218951621747787, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v51_bounded_progress_window/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "68222a5810a260b8f0e1402475c695a4168efd158ae83804bc305ca6773c8730", "size_bytes": 3379}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v51_bounded_progress_window/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "51f96a8e69cf2fbf20a3cdae37ab49ce08c2821bf2373180db9d0aa79597058d", "size_bytes": 21139456}], "message_count": 14140, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_adaptive_60s_v51_bounded_progress_window/rhp_mco_adaptive_60s/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784218889834011722}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| adaptive_consistency_valid_rate | 0.8709677419354839 | PASS | within threshold |
| adaptive_evaluation_rate | 0.9117647058823529 | PASS | within threshold |
| adaptive_switch_rate | 0.0022624434389140274 | PASS | within threshold |
| adaptive_trigger_rate | 0.0024813895781637717 | PASS | within threshold |
| adaptive_trigger_to_switch_success_rate | 1.0 | PASS | within threshold |
| candidate_feasible_rate | 0.9886877828054299 | PASS | within threshold |
| commit_handoff_discontinuity_p95_m | 0.04823230151087043 | PASS | within threshold |
| committed_coverage | 1.0 | PASS | within threshold |
| deadline_miss_rate | 0.004524886877828055 | PASS | within threshold |
| emergency_brake_rate | 0.00904977375565611 | PASS | within threshold |
| fallback_rate | 0.00904977375565611 | PASS | within threshold |
| lateral_error_rms_m | 0.016127028401490846 | PASS | within threshold |
| minimum_clearance_m | 0.5791107788329323 | PASS | within threshold |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.0033696817994117736 | PASS | within threshold |
| mpc_success_rate | 1.0 | PASS | within threshold |
| odom_age_slope_s_per_s | 2.859516031067836e-05 | PASS | within threshold |
| scan_age_slope_s_per_s | 2.4667329048489112e-05 | PASS | within threshold |
| tracking_error_valid_rate | 1.0 | PASS | within threshold |
