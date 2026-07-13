import math
import runpy
import xml.etree.ElementTree as ET
from pathlib import Path

import setuptools
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NAVIGATION_ROOT = PACKAGE_ROOT.parent
CORE_PACKAGE_XML = NAVIGATION_ROOT / "vda_rhp_core" / "package.xml"
PLANNER_PACKAGE_XML = PACKAGE_ROOT / "package.xml"
VEHICLE_CONFIG = PACKAGE_ROOT / "config" / "vehicle.yaml"

EXPECTED_DEPENDENCIES = {
    "ackermann_msgs",
    "nav_msgs",
    "rclpy",
    "sensor_msgs",
    "vda_rhp_core",
    "vda_rhp_msgs",
}

EXPECTED_VEHICLE_CONFIG = {
    "geometry": {
        "wheelbase_m": 0.25,
        "vehicle_length_m": 0.50,
        "vehicle_width_m": 0.29,
        "laser_x_offset_m": 0.12,
    },
    "safety": {
        "minimum_footprint_clearance_m": 0.43,
        "collision_check_ds_m": 0.10,
    },
    "steering": {
        "maximum_angle_rad": 0.42,
        "maximum_rate_radps": 1.40,
        "maximum_curvature_rate_inv_m2": 3.0,
    },
    "dynamics": {
        "maximum_acceleration_mps2": 3.0,
        "conservative_brake_deceleration_mps2": 5.0,
        "maximum_lateral_acceleration_mps2": 6.0,
        "hardware_speed_limit_mps": 5.0,
    },
    "metadata": {
        "source": "existing_f1tenth_and_validated_mincurv_configuration",
        "validation_status": "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE",
    },
}


def _dependency_names(package_xml):
    root = ET.parse(str(package_xml)).getroot()
    dependency_tags = (
        "depend",
        "build_depend",
        "build_export_depend",
        "exec_depend",
    )
    return {
        element.text.strip()
        for tag in dependency_tags
        for element in root.findall(tag)
        if element.text
    }


def _load_setup_arguments(monkeypatch):
    captured = {}

    def capture_setup(**kwargs):
        captured.update(kwargs)

    monkeypatch.setattr(setuptools, "setup", capture_setup)
    monkeypatch.chdir(PACKAGE_ROOT)
    runpy.run_path(str(PACKAGE_ROOT / "setup.py"), run_name="__main__")
    return captured


def test_planner_depends_on_ros_interfaces_and_core_only_in_forward_direction():
    assert _dependency_names(PLANNER_PACKAGE_XML) == EXPECTED_DEPENDENCIES
    assert "vda_rhp_planner" not in _dependency_names(CORE_PACKAGE_XML)


def test_planner_manifest_declares_all_test_dependencies():
    root = ET.parse(str(PLANNER_PACKAGE_XML)).getroot()
    test_dependencies = tuple(
        (element.text or "").strip() for element in root.findall("test_depend")
    )

    assert test_dependencies == ("python3-pytest", "python3-yaml")


def test_phase_one_adapter_installs_vehicle_config_without_executables(monkeypatch):
    setup_arguments = _load_setup_arguments(monkeypatch)
    entry_points = setup_arguments.get("entry_points", {})

    assert setup_arguments.get("scripts", []) == []
    assert entry_points.get("console_scripts", []) == []
    assert entry_points.get("gui_scripts", []) == []

    vehicle_config_installations = tuple(
        (Path(destination).as_posix(), Path(filename).as_posix())
        for destination, filenames in setup_arguments["data_files"]
        for filename in filenames
        if Path(filename).as_posix() == "config/vehicle.yaml"
    )
    assert vehicle_config_installations == (
        ("share/vda_rhp_planner/config", "config/vehicle.yaml"),
    )


def test_vehicle_contract_has_exact_positive_simulation_provisional_values():
    with VEHICLE_CONFIG.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    assert config == EXPECTED_VEHICLE_CONFIG
    assert config["safety"]["minimum_footprint_clearance_m"] == 0.43
    assert config["metadata"]["validation_status"] == (
        "SIMULATION_ONLY_PROVISIONAL_FOR_HARDWARE"
    )

    for group_name in ("geometry", "safety", "steering", "dynamics"):
        for key, value in config[group_name].items():
            assert isinstance(value, (int, float)), key
            assert math.isfinite(value), key
            assert value > 0.0, key


def test_maximum_curvature_is_derived_from_steering_angle_and_wheelbase():
    with VEHICLE_CONFIG.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    steering = config["steering"]
    assert "maximum_curvature_inv_m" not in steering
    maximum_curvature_inv_m = (
        math.tan(steering["maximum_angle_rad"])
        / config["geometry"]["wheelbase_m"]
    )
    assert math.isfinite(maximum_curvature_inv_m)
    assert maximum_curvature_inv_m > 0.0
