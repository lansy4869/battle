# Verdict: FAIL

Method: `rhp_2025_functional`

Run outcome: `completed` (`duration_reached`)

Vehicle contract: `{"binding": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}, "contract": {"dynamics": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_lateral_acceleration_mps2": 6.0}, "f110_dynamics": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319}, "geometry": {"laser_x_offset_m": 0.12, "lf_m": 0.125, "lidar_dist_m": 0.12, "lr_m": 0.125, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29, "wheelbase_m": 0.25}, "metadata": {"source": "existing_f1tenth_and_validated_mincurv_configuration", "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"}, "safety": {"collision_check_ds_m": 0.1, "minimum_footprint_clearance_m": 0.43}, "steering": {"maximum_angle_rad": 0.42, "maximum_curvature_rate_inv_m2": 3.0, "maximum_rate_radps": 1.4}}, "runtime_surfaces": {"base_to_laser_x_m": 0.12, "bridge_legacy_geometry": {"laser_x_offset": 0.12, "vehicle_length": 0.5, "vehicle_lf": 0.125, "vehicle_lr": 0.125, "vehicle_wheelbase": 0.25, "vehicle_width": 0.29}, "derived_limits": {"conservative_brake_deceleration_mps2": 5.0, "hardware_speed_limit_mps": 5.0, "maximum_acceleration_mps2": 3.0, "maximum_curvature_inv_m": 1.7862901851383803, "maximum_steering_rate_radps": 1.4}, "evaluator_geometry": {"laser_x_offset_m": 0.12, "vehicle_length_m": 0.5, "vehicle_width_m": 0.29}, "gym_params": {"C_Sf": 4.718, "C_Sr": 5.4562, "I": 0.04712, "a_max": 9.51, "h": 0.074, "length": 0.5, "lf": 0.125, "lr": 0.125, "m": 3.74, "mu": 1.0489, "s_max": 0.4189, "s_min": -0.4189, "sv_max": 3.2, "sv_min": -3.2, "v_max": 20.0, "v_min": -5.0, "v_switch": 7.319, "width": 0.29}, "planner_geometry": {"authorized_values": {"laser_x_offset_m": 0.12, "length_m": 0.5, "lf_m": 0.125, "lr_m": 0.125, "wheelbase_m": 0.25, "width_m": 0.29}, "status": "not_applicable"}, "scan_origin_x_m": 0.12}, "schema_version": 2}`

Native sample counts: `{"commands": 28211, "committed_trajectories": 714, "ground_truth": 16586, "odometry": 16586, "planner_debug": 2371, "planner_profiling": 2371, "scans": 16586, "status": 16586}`

Input bindings: `{"map_image": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.png", "sha256": "fa9b67b23fb2ba4a91dec1224245d82679c3552cb2677b95bdaa4e5f046dcd1f"}, "map_yaml": {"path": "/home/jetson/simple_f1tenth_drl/maps/mco.yaml", "sha256": "fe57c0602e787dd6dbf23155427dbd3e6d9cc2dce75186eeedfe9fe7765e9901"}, "prepared_case_inputs": {"manifest.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_fixed_lap_v43_certified_recovery_arc/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/manifest.yaml", "sha256": "46c65d505042ff02e64ee67e75c67ee01db91f8b0ef69de10250969d9979436e"}, "params.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_fixed_lap_v43_certified_recovery_arc/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/params.yaml", "sha256": "ac992a46cde5a098cad368c89fb1f7c0de099102d0e697af0e257693a9864b8d"}}, "runtime": {"bag_topics.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/bag_topics.yaml", "sha256": "732ee6da6238663b11526f40c8a0691bc1852781a76308349811b5a9200dc748"}, "gates.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/gates.yaml", "sha256": "5731a8f2a55bd6bb759a5712d00bc77c5e3ac4fda316b8b81d29b581abced51d"}, "rosbag_qos.yaml": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_sim/vda_rhp_benchmark/config/rosbag_qos.yaml", "sha256": "4d2b343bacbe9ac2622809c1ec8bfacafa9cf836199439eeff5ee14802352543"}}, "vehicle_contract": {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml", "sha256": "ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7"}}`

Bag binding: `{"duration_ns": 331684203162, "end_time_ns": 1784210273798221892, "files": [{"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_fixed_lap_v43_certified_recovery_arc/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/bag/recording/metadata.yaml", "sha256": "311239c3ebc14e11c293a4448846c8f6c225c30bd1b4c4161a2e5b303a9ab971", "size_bytes": 3389}, {"path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_fixed_lap_v43_certified_recovery_arc/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/bag/recording/recording_0.db3", "sha256": "91b0f43ae0b4938f54f5917d49c95c1ac4f8a23e3cda0e5de3a5c1ebc812c94f", "size_bytes": 112775168}], "message_count": 100011, "path": "/home/jetson/slash_ws/.worktrees/vda-rhp-foundation/results/vda_rhp_mco_fixed_lap_v43_certified_recovery_arc/rhp_mco_fixed_lap/rhp_2025_functional/mco/seed_001/bag/recording", "start_time_ns": 1784209942114018730}`

| Gate | Value | Result | Reason |
| --- | ---: | :---: | --- |
| adaptive_consistency_valid_rate | unavailable | PASS | optional unavailable |
| adaptive_evaluation_rate | unavailable | PASS | optional unavailable |
| adaptive_switch_rate | unavailable | PASS | optional unavailable |
| adaptive_trigger_rate | unavailable | PASS | optional unavailable |
| adaptive_trigger_to_switch_success_rate | unavailable | PASS | optional unavailable |
| candidate_feasible_rate | 0.28270042194092826 | FAIL | requires >= 0.9 |
| commit_handoff_discontinuity_p95_m | 0.05697479788213968 | PASS | within threshold |
| committed_coverage | 0.3011387600168705 | FAIL | requires >= 0.95 |
| deadline_miss_rate | 0.00042176296921130323 | PASS | within threshold |
| emergency_brake_rate | 0.705187684521299 | FAIL | requires <= 0.02 |
| fallback_rate | 0.705187684521299 | FAIL | requires <= 0.05 |
| lateral_error_rms_m | 0.016281016116603327 | PASS | within threshold |
| minimum_clearance_m | 0.4131462270252495 | FAIL | requires >= 0.43 |
| mpc_internal_deadline_miss_rate | 0.0 | PASS | within threshold |
| mpc_solve_p95_s | 0.0033014230489730838 | PASS | within threshold |
| mpc_success_rate | 0.9831932773109243 | PASS | within threshold |
| odom_age_slope_s_per_s | -0.00015590984272773783 | PASS | within threshold |
| scan_age_slope_s_per_s | -0.00015590984272773783 | PASS | within threshold |
| tracking_error_valid_rate | 0.3011387600168705 | FAIL | requires >= 0.95 |

Failed gates: `candidate_feasible_rate`, `committed_coverage`, `emergency_brake_rate`, `fallback_rate`, `minimum_clearance_m`, `tracking_error_valid_rate`
