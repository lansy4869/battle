from dataclasses import FrozenInstanceError
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from catkin_pkg.package import parse_package

from vda_rhp_core.vehicle_contract import (
    VehicleContract as CoreVehicleContract,
)
from f1tenth_gym_ros_bridge.simulation_state import (
    ScanContract,
    VehicleContract,
    create_f110_environment,
    full_scan_view,
    make_vehicle_contract,
    racing_scan_view,
    scan_contract_from_environment,
)


EXPECTED_GYM_PARAMS = {
    "mu": 1.0489,
    "C_Sf": 4.718,
    "C_Sr": 5.4562,
    "lf": 0.125,
    "lr": 0.125,
    "h": 0.074,
    "m": 3.74,
    "I": 0.04712,
    "s_min": -0.4189,
    "s_max": 0.4189,
    "sv_min": -3.2,
    "sv_max": 3.2,
    "v_switch": 7.319,
    "a_max": 9.51,
    "v_min": -5.0,
    "v_max": 20.0,
    "length": 0.50,
    "width": 0.29,
}


def required_contract():
    return make_vehicle_contract(
        length_m=0.50,
        width_m=0.29,
        wheelbase_m=0.25,
        lf_m=0.125,
        lr_m=0.125,
        lidar_dist_m=0.12,
    )


def test_bridge_manifest_is_a_valid_ament_python_package():
    package = Path(__file__).resolve().parents[1]

    manifest = parse_package(str(package / "package.xml"))

    assert manifest.name == "f1tenth_gym_ros_bridge"
    assert manifest.get_build_type() == "ament_python"


def fake_scan_environment(
    *,
    beam_count=5,
    fov_rad=4.0,
    angle_increment_rad=1.0,
    max_range_m=30.0,
    agent_beam_count=None,
    agent_fov_rad=None,
    simulator_ego_index=0,
):
    scanner = SimpleNamespace(
        num_beams=beam_count,
        fov=fov_rad,
        angle_increment=angle_increment_rad,
        max_range=max_range_m,
    )
    agent = SimpleNamespace(
        num_beams=(
            beam_count if agent_beam_count is None else agent_beam_count
        ),
        fov=fov_rad if agent_fov_rad is None else agent_fov_rad,
        scan_simulator=scanner,
    )
    simulator = SimpleNamespace(
        agents=[agent, agent],
        ego_idx=simulator_ego_index,
    )
    unwrapped = SimpleNamespace(sim=simulator, ego_idx=0)
    return SimpleNamespace(unwrapped=unwrapped)


def test_bridge_reexports_the_canonical_core_vehicle_contract():
    assert VehicleContract is CoreVehicleContract


def test_contract_preserves_every_gym_dynamic_default():
    contract = required_contract()

    assert contract.gym_params() == EXPECTED_GYM_PARAMS
    assert contract.lidar_dist_m == 0.12
    assert contract.wheelbase_m == 0.25


def test_environment_factory_receives_explicit_params_and_lidar_distance():
    calls = []

    def capture_make(environment_id, **kwargs):
        calls.append((environment_id, kwargs))
        return object()

    created = create_f110_environment(
        capture_make,
        map_base="/tracks/Spielberg_map",
        map_ext=".png",
        num_agents=1,
        timestep=0.01,
        vehicle_contract=required_contract(),
    )

    assert created is not None
    assert calls == [
        (
            "f110-v0",
            {
                "map": "/tracks/Spielberg_map",
                "map_ext": ".png",
                "num_agents": 1,
                "timestep": 0.01,
                "params": EXPECTED_GYM_PARAMS,
                "lidar_dist": 0.12,
            },
        )
    ]
    assert calls[0][1]["params"]["length"] != 0.58
    assert calls[0][1]["params"]["width"] != 0.31
    wheelbase = calls[0][1]["params"]["lf"] + calls[0][1]["params"]["lr"]
    assert wheelbase != 0.3302
    assert calls[0][1]["lidar_dist"] != 0.0


def test_scan_contract_reads_and_cross_validates_the_unwrapped_ego_agent():
    contract = scan_contract_from_environment(fake_scan_environment())

    assert contract == ScanContract(
        beam_count=5,
        fov_rad=4.0,
        angle_increment_rad=1.0,
        max_range_m=30.0,
    )
    with pytest.raises(FrozenInstanceError):
        contract.fov_rad = 6.28


@pytest.mark.parametrize(
    "changes, message",
    [
        ({"agent_beam_count": 4}, "beam_count"),
        ({"agent_fov_rad": 3.0}, "fov"),
        ({"angle_increment_rad": 0.9}, "increment"),
        ({"max_range_m": 0.0}, "max_range"),
        ({"simulator_ego_index": 1}, "ego"),
    ],
)
def test_scan_contract_fails_closed_on_environment_disagreement(changes, message):
    with pytest.raises(ValueError, match=message):
        scan_contract_from_environment(fake_scan_environment(**changes))


def test_full_scan_view_uses_real_fov_increment_and_range_limit():
    contract = ScanContract(
        beam_count=5,
        fov_rad=4.0,
        angle_increment_rad=1.0,
        max_range_m=30.0,
    )

    view = full_scan_view(contract, [0.0, 10.0, 20.0, 30.0, 40.0])

    assert view.ranges == (0.0, 10.0, 20.0, 30.0, 40.0)
    assert view.angle_min_rad == -2.0
    assert view.angle_increment_rad == 1.0
    assert view.angle_max_rad == 2.0
    assert view.max_range_m == 30.0


def test_full_scan_view_rejects_range_count_mismatch():
    contract = ScanContract(5, 4.0, 1.0, 30.0)

    with pytest.raises(ValueError, match="range.*beam_count"):
        full_scan_view(contract, [1.0, 2.0, 3.0, 4.0])


def test_racing_scan_view_resamples_only_inside_the_real_fov():
    contract = ScanContract(5, 4.0, 1.0, 30.0)

    view = racing_scan_view(
        contract,
        [0.0, 10.0, 20.0, 30.0, 40.0],
        half_angle_rad=1.0,
        racing_beams=3,
    )

    assert view.ranges == (10.0, 20.0, 30.0)
    assert view.angle_min_rad == -1.0
    assert view.angle_increment_rad == 1.0
    assert view.angle_max_rad == 1.0
    assert view.max_range_m == 30.0


@pytest.mark.parametrize(
    "half_angle_rad, racing_beams, message",
    [
        (2.01, 3, "half_angle"),
        (float("nan"), 3, "half_angle"),
        (1.0, 1, "racing_beams"),
    ],
)
def test_racing_scan_view_rejects_invalid_window(
    half_angle_rad, racing_beams, message
):
    contract = ScanContract(5, 4.0, 1.0, 30.0)

    with pytest.raises(ValueError, match=message):
        racing_scan_view(
            contract,
            [0.0, 10.0, 20.0, 30.0, 40.0],
            half_angle_rad=half_angle_rad,
            racing_beams=racing_beams,
        )


def test_contract_is_immutable_and_returned_gym_params_cannot_mutate_it():
    contract = required_contract()

    with pytest.raises(FrozenInstanceError):
        contract.length_m = 0.58

    parameters = contract.gym_params()
    parameters["length"] = 0.58
    assert contract.gym_params()["length"] == 0.50


@pytest.mark.parametrize(
    "changes, message",
    [
        ({"length_m": 0.58}, "length_m"),
        ({"width_m": 0.31}, "width_m"),
        ({"wheelbase_m": 0.3302}, "wheelbase_m"),
        ({"lf_m": 0.15875}, "lf_m"),
        ({"lr_m": 0.17145}, "lr_m"),
        ({"lidar_dist_m": 0.0}, "lidar_dist_m"),
        ({"wheelbase_m": 0.25, "lf_m": 0.10, "lr_m": 0.10}, "lf_m"),
        ({"width_m": float("nan")}, "width_m"),
    ],
)
def test_contract_fails_closed_on_geometry_drift(changes, message):
    values = {
        "length_m": 0.50,
        "width_m": 0.29,
        "wheelbase_m": 0.25,
        "lf_m": 0.125,
        "lr_m": 0.125,
        "lidar_dist_m": 0.12,
    }
    values.update(changes)

    with pytest.raises(ValueError, match=message):
        make_vehicle_contract(**values)


def test_vehicle_contract_cannot_be_constructed_without_validation():
    with pytest.raises(ValueError, match="length_m"):
        VehicleContract(
            length_m=0.58,
            width_m=0.29,
            wheelbase_m=0.25,
            lf_m=0.125,
            lr_m=0.125,
            lidar_dist_m=0.12,
        )


def test_bridge_wires_physics_tf_and_marker_to_the_same_contract():
    package = Path(__file__).resolve().parents[1]
    source = (
        package / "f1tenth_gym_ros_bridge/gym_bridge_node.py"
    ).read_text(encoding="utf-8")

    assert "self.vehicle_contract = make_vehicle_contract(" in source
    assert "self.env = create_f110_environment(" in source
    assert "self.env = gym.make(" not in source
    assert "x=self.vehicle_contract.lidar_dist_m" in source
    assert "marker.scale.x = self.vehicle_contract.length_m" in source
    assert "marker.scale.y = self.vehicle_contract.width_m" in source


def test_spielberg_launch_passes_all_geometry_to_bridge_and_planner():
    package = Path(__file__).resolve().parents[1]
    source = (
        package / "launch/spielberg_battle_rviz.launch.py"
    ).read_text(encoding="utf-8")

    assert '"vehicle_wheelbase:="' in source
    assert '"vehicle_lf:="' in source
    assert '"vehicle_lr:="' in source
    assert '"shield_wheelbase:="' in source
    assert '"shield_vehicle_length:="' in source
    assert '"shield_vehicle_width:="' in source
    assert '"shield_laser_x_offset:="' in source


def test_spielberg_manifest_explicitly_passes_the_resolved_vehicle_contract():
    slash_sim = Path(__file__).resolve().parents[2]
    path = slash_sim / "vda_rhp_benchmark/config/cases/spielberg_shadow.yaml"
    manifest = yaml.safe_load(path.read_text(encoding="utf-8"))

    assert manifest["vehicle_length"] == 0.50
    assert manifest["vehicle_width"] == 0.29
    assert manifest["vehicle_wheelbase"] == 0.25
    assert manifest["vehicle_lf"] == 0.125
    assert manifest["vehicle_lr"] == 0.125
    assert manifest["laser_x_offset"] == 0.12

    bridge = next(
        item for item in manifest["processes"] if item["name"] == "bridge"
    )
    argv = bridge["argv"]
    explicit_parameters = {
        argv[index + 1]
        for index, token in enumerate(argv[:-1])
        if token == "-p"
    }
    assert {
        "vehicle_length:=0.50",
        "vehicle_width:=0.29",
        "vehicle_wheelbase:=0.25",
        "vehicle_lf:=0.125",
        "vehicle_lr:=0.125",
        "laser_x_offset:=0.12",
    }.issubset(explicit_parameters)
