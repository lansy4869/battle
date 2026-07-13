import ast
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _parse(relative_path):
    return ast.parse((PACKAGE_ROOT / relative_path).read_text(encoding="utf-8"))


def test_node_defaults_to_pure_reachability_without_original_fallback():
    tree = _parse("roboracer_china_2025/battle_fast2_node.py")

    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "declare_parameter":
            continue
        if len(node.args) < 2:
            continue
        if not isinstance(node.args[0], ast.Constant):
            continue
        if node.args[0].value == "reachability_fallback_to_original":
            assert isinstance(node.args[1], ast.Constant)
            assert node.args[1].value is False
            return

    raise AssertionError("reachability_fallback_to_original parameter was not declared")


def test_launch_defaults_to_pure_reachability_without_original_fallback():
    tree = _parse("launch/battle_fast2.launch.py")

    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "DeclareLaunchArgument":
            continue
        if not node.args or not isinstance(node.args[0], ast.Constant):
            continue
        if node.args[0].value != "reachability_fallback_to_original":
            continue
        default_value = next(
            (keyword.value for keyword in node.keywords if keyword.arg == "default_value"),
            None,
        )
        assert isinstance(default_value, ast.Constant)
        assert default_value.value == "false"
        return

    raise AssertionError("reachability_fallback_to_original launch argument was not declared")


def test_battle_fast2_publishes_reachability_shield_diagnostics():
    source = (PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py").read_text(
        encoding="utf-8"
    )

    assert "from std_msgs.msg import Float32" in source
    assert "front_clearance_topic" in source
    assert "risk_min_margin_topic" in source
    assert "reactive_speed_limit_topic" in source
    assert "front_clearance_pub" in source
    assert "risk_min_margin_pub" in source
    assert "reactive_speed_limit_pub" in source
    assert "publish_reachability_diagnostics" in source


def test_package_declares_std_msgs_dependency():
    package_xml = (PACKAGE_ROOT / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>std_msgs</exec_depend>" in package_xml


def test_stage_a_advisor_switches_default_disabled_in_node_and_launch():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")
    launch_source = (PACKAGE_ROOT / "launch/battle_fast2.launch.py").read_text(
        encoding="utf-8"
    )
    required = (
        "global_raceline_advisor_enabled",
        "minimum_time_speed_advisor_enabled",
        "mpc_advisor_enabled",
        "advisor_candidate_scoring_enabled",
    )

    for name in required:
        assert f"declare_parameter('{name}', False)" in node_source
        assert f"DeclareLaunchArgument('{name}', default_value='false')" in launch_source


def test_global_raceline_advisor_entrypoint_and_launch_args_exist():
    setup_source = (PACKAGE_ROOT / "setup.py").read_text(encoding="utf-8")
    sim_launch = (
        PACKAGE_ROOT.parents[1]
        / "slash_sim/f1tenth_gym_ros_bridge/launch/spielberg_battle_rviz.launch.py"
    ).read_text(encoding="utf-8")

    assert "global_raceline_advisor_node" in setup_source
    assert "global_raceline_advisor_node" in sim_launch
    assert "global_trajectory_csv" in sim_launch
    assert "advisor_odom_topic" in sim_launch


def test_global_raceline_path_uses_transient_local_reliable_qos():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/global_raceline_advisor_node.py"
    ).read_text(encoding="utf-8")

    assert "DurabilityPolicy.TRANSIENT_LOCAL" in node_source
    assert "ReliabilityPolicy.RELIABLE" in node_source


def test_global_advisor_switch_does_not_enable_direct_global_override():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")
    assert "or self.global_raceline_advisor_enabled" not in node_source


def test_candidate_lock_stamp_updates_only_on_candidate_change():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")

    assert "candidate_changed =" in node_source
    assert "if candidate_changed:" in node_source
    assert "self.selected_candidate_stamp_ns = now_ns" in node_source


def test_spielberg_validation_launch_defaults_to_5mps_base_scale():
    sim_launch = (
        PACKAGE_ROOT.parents[1]
        / "slash_sim/f1tenth_gym_ros_bridge/launch/spielberg_battle_rviz.launch.py"
    ).read_text(encoding="utf-8")

    assert 'DeclareLaunchArgument("base_speed_scale", default_value="5.0")' in sim_launch


def test_adaptive_speed_defaults_disabled_and_parameters_are_wired_to_both_launches():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")
    package_launch = (PACKAGE_ROOT / "launch/battle_fast2.launch.py").read_text(encoding="utf-8")
    sim_launch = (
        PACKAGE_ROOT.parents[1]
        / "slash_sim/f1tenth_gym_ros_bridge/launch/spielberg_battle_rviz.launch.py"
    ).read_text(encoding="utf-8")
    required = (
        "adaptive_speed_enabled",
        "hard_speed_limit",
        "nominal_straight_speed",
        "minimum_speed",
        "preview_base_distance",
        "preview_time",
        "preview_min_distance",
        "preview_max_distance",
        "lateral_accel_limit",
        "lateral_accel_hard_limit",
        "clearance_hard",
        "clearance_free",
        "clearance_speed_min",
        "safe_deceleration",
        "emergency_deceleration",
        "stopping_margin",
        "control_delay",
        "max_acceleration",
        "max_deceleration",
        "exit_acceleration",
        "dynamic_front_clearance_cone_enabled",
        "dynamic_front_clearance_base_half_angle_deg",
        "dynamic_front_clearance_min_half_angle_deg",
        "dynamic_front_clearance_max_half_angle_deg",
        "dynamic_front_clearance_k_delta_deg_per_rad",
        "dynamic_front_clearance_k_rate_deg_per_radps",
        "direction_clearance_envelope_enabled",
        "direction_clearance_envelope_window_s",
        "direction_clearance_corridor_gate_enabled",
        "direction_clearance_swept_path_gate_enabled",
        "direction_clearance_swept_path_full_scan_enabled",
    )

    assert "declare_parameter('adaptive_speed_enabled', False)" in node_source
    for name in required:
        assert name in node_source
        assert name in package_launch
        assert name in sim_launch


def test_adaptive_speed_uses_final_selected_steering_before_command_limit():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")

    schedule_at = node_source.index("apply_adaptive_speed_schedule(")
    command_limit_at = node_source.index("self.apply_command_speed_limit(drive_msg)", schedule_at)
    assert schedule_at < command_limit_at
    assert "rollout_candidate_trajectory(" in node_source
    assert "self.last_selected_candidate_type" in node_source
    assert "adaptive_speed_debug_pub" in node_source


def test_dynamic_direction_cone_uses_selected_target_and_appends_debug_fields():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")

    assert "dynamic_direction_half_angle" in node_source
    assert "self.last_adaptive_target_angle" in node_source
    assert "front_clearance_half_angle_deg=dynamic_half_angle_deg" in node_source
    assert "float(target_angle)" in node_source
    assert "float(previous_target_angle)" in node_source
    assert "float(target_angle_delta)" in node_source
    assert "float(target_angle_rate)" in node_source
    assert "float(dynamic_half_angle_deg)" in node_source
    assert "float(result.front_clearance)" in node_source


def test_short_direction_clearance_envelope_is_applied_before_speed_schedule():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")

    assert "DirectionClearanceEnvelope" in node_source
    envelope_at = node_source.index("self.direction_clearance_envelope.update(")
    schedule_at = node_source.index("self.adaptive_speed_scheduler.compute(", envelope_at)
    assert envelope_at < schedule_at
    assert "trajectory.front_clearance = conservative_direction_clearance" in node_source
    assert "float(raw_direction_clearance)" in node_source


def test_raceline_local_planner_defaults_disabled_and_is_wired_to_launches():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")
    package_launch = (PACKAGE_ROOT / "launch/battle_fast2.launch.py").read_text(
        encoding="utf-8"
    )
    sim_launch = (
        PACKAGE_ROOT.parents[1]
        / "slash_sim/f1tenth_gym_ros_bridge/launch/spielberg_battle_rviz.launch.py"
    ).read_text(encoding="utf-8")
    required = (
        "raceline_local_planner_enabled",
        "raceline_local_trajectory_csv",
        "raceline_candidate_lookaheads_csv",
        "raceline_candidate_offsets_csv",
        "raceline_min_footprint_clearance",
        "raceline_trajectory_ds",
        "raceline_max_steering_angle",
        "raceline_max_steering_rate",
        "raceline_max_lateral_accel",
        "raceline_commit_time",
        "raceline_switch_confirm_frames",
        "raceline_switch_min_interval",
        "raceline_switch_cost_improvement",
        "raceline_fallback_enabled",
        "raceline_controller_lookahead_base",
        "raceline_controller_lookahead_gain",
        "raceline_steering_rate_limit",
        "raceline_steering_jerk_limit",
    )

    assert "declare_parameter('raceline_local_planner_enabled', False)" in node_source
    assert "DeclareLaunchArgument('raceline_local_planner_enabled', default_value='false')" in package_launch
    assert 'DeclareLaunchArgument("raceline_local_planner_enabled", default_value="false")' in sim_launch
    for name in required:
        assert name in node_source
        assert name in package_launch
        assert name in sim_launch

    expected_csv = "/workspace/slash_ws/generated/spielberg/Spielberg_mincurv_raceline.csv"
    assert expected_csv in node_source
    assert expected_csv in package_launch
    assert expected_csv in sim_launch


def test_raceline_local_planner_topics_and_map_inputs_are_declared():
    source = (PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py").read_text(
        encoding="utf-8"
    )
    required_topics = (
        "/battle_fast2/local_trajectory_candidates",
        "/battle_fast2/rejected_local_trajectories",
        "/battle_fast2/selected_local_trajectory",
        "/battle_fast2/committed_trajectory",
        "/battle_fast2/trajectory_footprints",
        "/battle_fast2/trajectory_min_clearance",
        "/battle_fast2/raceline_tracking_debug",
        "/battle_fast2/local_planner_debug",
        "/battle_fast2/controller_lookahead",
    )

    assert "OccupancyGrid" in source
    assert "MapDistanceField" in source
    assert "raceline_map_callback" in source
    for topic in required_topics:
        assert topic in source


def test_raceline_local_planner_overrides_steering_before_speed_and_shield_layers():
    source = (PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py").read_text(
        encoding="utf-8"
    )
    planner_at = source.index("self.apply_raceline_local_planner(")
    adaptive_at = source.index("self.apply_adaptive_speed_schedule(", planner_at)
    command_limit_at = source.index("self.apply_command_speed_limit(", adaptive_at)
    shield_at = source.index("self.apply_predictive_shield(", command_limit_at)

    assert planner_at < adaptive_at < command_limit_at < shield_at
    method_at = source.index("def apply_raceline_local_planner(")
    method_end = source.index("\n    def ", method_at + 5)
    method_source = source[method_at:method_end]
    assert "if not self.raceline_local_planner_enabled:" in method_source
    assert "return drive_msg" in method_source


def test_candidate_debug_appends_individual_safe_gap_and_angle_delta_rejections():
    node_source = (
        PACKAGE_ROOT / "roboracer_china_2025/battle_fast2_node.py"
    ).read_text(encoding="utf-8")

    assert "self.last_rejected_safe_gap" in node_source
    assert "self.last_rejected_angle_delta" in node_source
    assert "rejected_safe_gap" in node_source
    assert "rejected_angle_delta" in node_source
