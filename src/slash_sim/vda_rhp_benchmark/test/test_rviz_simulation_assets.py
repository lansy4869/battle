"""Dedicated MCO RViz runner stays isolated from evidence-bearing cases."""

from pathlib import Path
import subprocess

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PACKAGE_ROOT.parents[2]
RUNNER = WORKSPACE_ROOT / "scripts/run_vda_rhp_mco_rviz.sh"
MAPLESS_RUNNER = WORKSPACE_ROOT / "scripts/run_mapless_rh_mco_rviz.sh"
RVIZ_CONFIG = (
    WORKSPACE_ROOT
    / "src/slash_sim/f1tenth_gym_ros_bridge/rviz/vda_rhp_mco.rviz"
)


def test_rviz_runner_is_syntactically_valid_and_private():
    text = RUNNER.read_text(encoding="utf-8")

    assert RUNNER.stat().st_mode & 0o111
    completed = subprocess.run(
        ["bash", "-n", str(RUNNER)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 0, completed.stderr
    assert "{fixed|adaptive}" in text
    assert "ROS_LOCALHOST_ONLY=1" in text
    assert "/drive_vda_shadow -> /drive_sim" in text
    assert "output_topic:=/drive_vda_shadow" in text
    assert "--output-topic /drive_sim" in text
    assert "VDA_RHP_EVENTS_PATH" in text
    assert "--ros-args -p use_sim_time:=false" in text
    assert "publish_path:=true" in text
    assert "publish_markers:=true" in text
    assert "publish_map:=true" in text
    assert "path_publish_stride:=10" in text
    assert "path_max_poses:=800" in text
    assert "static_transform_publisher" in text
    assert "not timing or thesis benchmark evidence" in text
    assert "drive_topic:=/drive " not in text
    assert "output_topic:=/drive " not in text
    assert "--output-topic /drive\n" not in text
    assert not any(forbidden in text for forbidden in ("pkill", "killall", "rm -rf"))


def test_rviz_config_shows_map_vehicle_scan_and_both_paths():
    config = yaml.safe_load(RVIZ_CONFIG.read_text(encoding="utf-8"))
    manager = config["Visualization Manager"]
    displays = manager["Displays"]
    displays_by_name = {display["Name"]: display for display in displays}
    topics = {
        display["Topic"]["Value"]
        for display in displays
        if isinstance(display.get("Topic"), dict)
    }

    assert manager["Global Options"]["Fixed Frame"] == "map"
    assert manager["Views"]["Current"]["Target Frame"] == "base_link"
    assert displays_by_name["Driven Path"]["Buffer Length"] == 1
    assert {
        "/map",
        "/scan",
        "/f1tenth_gym/car_marker",
        "/f1tenth_gym/centerline_marker",
        "/f1tenth_gym/path",
        "/vda_rhp/committed_trajectory",
        "/vda_rhp/battle_fast2/arrow",
        "/vda_rhp/mapless_rh_highspeed/arrow",
    } <= topics


def test_mapless_rh_rviz_runner_exposes_frozen_baseline_and_final_hybrid():
    text = MAPLESS_RUNNER.read_text(encoding="utf-8")
    completed = subprocess.run(
        ["bash", "-n", str(MAPLESS_RUNNER)],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 0, completed.stderr
    assert MAPLESS_RUNNER.stat().st_mode & 0o111
    assert "{baseline|hybrid}" in text
    assert "vda_rhp_battle_fast2_baseline" in text
    assert "mapless_rh_highspeed" in text
    assert "adaptive_passthrough_ceiling_enabled:=true" in text
    assert "adaptive_recovery_scan_stride:=2" in text
    assert "reachability_steer_samples:=15" in text
    assert "command_steering_limit:=0.4189" in text
    assert "/drive_vda_shadow -> /drive_sim" in text
    assert "--output-topic /drive_sim" in text
    assert "publish_path:=true" in text
    assert "publish_markers:=true" in text
    assert "publish_map:=true" in text
    assert "Visualization only; this run is not benchmark evidence." in text
    assert not any(forbidden in text for forbidden in ("pkill", "killall", "rm -rf"))
