"""Registered low-speed lap manifests and their fail-closed wrapper."""

from pathlib import Path
import subprocess

import pytest
import yaml

from vda_rhp_benchmark.manifest import CaseManifest, ros_parameters


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PACKAGE_ROOT.parents[2]
CASES_ROOT = PACKAGE_ROOT / "config/cases"
WRAPPER = WORKSPACE_ROOT / "scripts/run_vda_rhp_lap_simulation.sh"
TOPICS = (
    "/scan",
    "/odom",
    "/drive_vda_shadow",
    "/f1tenth_gym/experiment_status",
    "/vda_benchmark/ground_truth/odom",
    "/vda_rhp/planner_debug",
    "/vda_rhp/planner_profiling",
    "/vda_rhp/committed_trajectory",
)
CASES = {
    "aut_rhp_fixed_lap.yaml": {
        "run_id": "rhp_aut_fixed_lap",
        "track": "aut",
        "mode": "fixed",
        "duration_s": 220.0,
        "domain": 144,
    },
    "aut_rhp_adaptive_lap.yaml": {
        "run_id": "rhp_aut_adaptive_lap",
        "track": "aut",
        "mode": "adaptive",
        "duration_s": 220.0,
        "domain": 145,
    },
    "mco_rhp_fixed_lap.yaml": {
        "run_id": "rhp_mco_fixed_lap",
        "track": "mco",
        "mode": "fixed",
        "duration_s": 330.0,
        "domain": 146,
    },
    "mco_rhp_adaptive_lap.yaml": {
        "run_id": "rhp_mco_adaptive_lap",
        "track": "mco",
        "mode": "adaptive",
        "duration_s": 330.0,
        "domain": 147,
    },
}


def _raw_manifest(name):
    return yaml.safe_load((CASES_ROOT / name).read_text(encoding="utf-8"))


def _metrics_validator_source():
    text = WRAPPER.read_text(encoding="utf-8")
    begin = "# VDA_RHP_LAP_METRICS_VALIDATOR_BEGIN\n"
    end = "# VDA_RHP_LAP_METRICS_VALIDATOR_END\n"
    return text.split(begin, 1)[1].split(end, 1)[0]


def _run_metrics_validator(path):
    return subprocess.run(
        ["python3", "-", str(path)],
        input=_metrics_validator_source(),
        check=False,
        capture_output=True,
        text=True,
    )


@pytest.mark.parametrize("name,expected", CASES.items())
def test_registered_lap_manifest_is_safe_and_parseable(name, expected):
    raw = _raw_manifest(name)
    manifest = CaseManifest.from_dict(raw)

    assert manifest.case_id == name[:-5]
    assert manifest.run_id == expected["run_id"]
    assert manifest.method == "rhp_2025_functional"
    assert manifest.track == expected["track"]
    assert manifest.duration_s == expected["duration_s"]
    assert manifest.ros_domain_id == expected["domain"]
    assert manifest.vehicle_ros_domain_id == 10
    assert manifest.ros_localhost_only is True
    assert manifest.bridge_drive_topic == "/drive_sim"
    assert manifest.planner_drive_topic == "/drive_vda_shadow"
    assert manifest.auto_reset_on_collision is False
    assert manifest.relay_enabled is True
    assert manifest.topics == TOPICS
    assert [process.role for process in manifest.processes] == [
        "simulator",
        "controller",
        "relay",
    ]

    map_root = Path("/home/jetson/simple_f1tenth_drl/maps")
    track = expected["track"]
    assert raw["map_base"] == str(map_root / track)
    assert raw["map_yaml"] == str(map_root / (track + ".yaml"))
    assert raw["map_image"] == str(map_root / (track + ".png"))
    assert raw["centerline_csv"] == str(
        map_root / (track + "_centerline.csv")
    )

    bridge, controller, relay = manifest.processes
    bridge_parameters = ros_parameters(bridge.argv)
    controller_parameters = ros_parameters(controller.argv)
    assert bridge_parameters["drive_topic"] == "/drive_sim"
    assert bridge_parameters["timestep"] == "0.02"
    assert bridge_parameters["auto_reset_on_collision"] == "false"
    assert bridge_parameters["map_base"] == raw["map_base"]
    assert bridge_parameters["centerline_csv"] == raw["centerline_csv"]
    assert controller_parameters["output_topic"] == "/drive_vda_shadow"
    assert controller_parameters["mode"] == expected["mode"]
    assert controller_parameters["maximum_speed_mps"] == "1.0"
    input_index = relay.argv.index("--input-topic")
    output_index = relay.argv.index("--output-topic")
    assert relay.argv[input_index + 1] == "/drive_vda_shadow"
    assert relay.argv[output_index + 1] == "/drive_sim"
    assert "/drive" not in manifest.topics
    assert all("/drive" != token for process in manifest.processes for token in process.argv)


def test_registered_lap_identities_and_domains_are_unique():
    manifests = [
        CaseManifest.from_dict(_raw_manifest(name)) for name in CASES
    ]
    assert len({manifest.case_id for manifest in manifests}) == len(CASES)
    assert len({manifest.run_id for manifest in manifests}) == len(CASES)
    assert len({manifest.ros_domain_id for manifest in manifests}) == len(CASES)


def test_lap_wrapper_has_fixed_private_authority_and_registered_matrix():
    text = WRAPPER.read_text(encoding="utf-8")
    assert WRAPPER.stat().st_mode & 0o111
    assert "{aut|mco} {fixed|adaptive}" in text
    for name, expected in CASES.items():
        assert name in text
        assert expected["run_id"] in text
        assert "domain={}".format(expected["domain"]) in text
    assert "--method rhp_2025_functional" in text
    assert "--vehicle-domain 10" in text
    assert "--ros-localhost-only 1" in text
    assert "/drive_vda_shadow -> /drive_sim" in text
    assert "Refusing to overwrite existing results root" in text
    assert "! -L \"$results_root\"" in text
    assert "run_vda_rhp_benchmark.sh" in text
    assert "exec bash" not in text
    assert "benchmark_status=$?" in text
    assert 'exit "$benchmark_status"' in text
    assert (
        '${results_root}/${run_id}/rhp_2025_functional/'
        '${track}/seed_001/metrics.json'
    ) in text
    assert "INVALID_LAP_RESULT_STATUS = 6" in text
    assert not any(
        forbidden in text for forbidden in ("pkill", "killall", "rm -rf")
    )


@pytest.mark.parametrize(
    "arguments",
    [(), ("aut",), ("bad", "fixed"), ("aut", "bad"), ("aut", "fixed", "x", "y")],
)
def test_lap_wrapper_rejects_invalid_arguments_before_ros_setup(arguments):
    completed = subprocess.run(
        [str(WRAPPER), *arguments],
        check=False,
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 2
    assert "Usage:" in completed.stderr


def test_lap_wrapper_refuses_existing_or_dangling_results_root(tmp_path):
    completed = subprocess.run(
        [str(WRAPPER), "aut", "fixed", str(tmp_path)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 4
    assert "Refusing to overwrite" in completed.stderr

    dangling = tmp_path / "dangling-results"
    dangling.symlink_to(tmp_path / "missing-target", target_is_directory=True)
    completed = subprocess.run(
        [str(WRAPPER), "mco", "adaptive", str(dangling)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 4
    assert "Refusing to overwrite" in completed.stderr


@pytest.mark.parametrize("lap_count", [1, 1.0, 2, 7.0])
def test_completed_lap_metrics_validator_accepts_integral_count(tmp_path, lap_count):
    metrics = tmp_path / "metrics.json"
    metrics.write_text(
        '{{"lap_count": {}}}'.format(lap_count), encoding="utf-8"
    )

    completed = _run_metrics_validator(metrics)

    assert completed.returncode == 0
    assert "Verified completed-lap evidence" in completed.stdout


@pytest.mark.parametrize(
    "payload",
    [
        "",
        "not-json",
        "[]",
        "{}",
        '{"lap_count": false}',
        '{"lap_count": "1"}',
        '{"lap_count": 0}',
        '{"lap_count": -1}',
        '{"lap_count": 0.5}',
        '{"lap_count": 1.5}',
        '{"lap_count": NaN}',
        '{"lap_count": Infinity}',
        '{"lap_count": 1, "lap_count": 2}',
    ],
)
def test_completed_lap_metrics_validator_rejects_untrusted_payload(
    tmp_path, payload
):
    metrics = tmp_path / "metrics.json"
    metrics.write_text(payload, encoding="utf-8")

    completed = _run_metrics_validator(metrics)

    assert completed.returncode == 6
    assert "Invalid completed-lap evidence" in completed.stderr


def test_completed_lap_metrics_validator_rejects_missing_or_symlink(tmp_path):
    missing = tmp_path / "missing.json"
    completed = _run_metrics_validator(missing)
    assert completed.returncode == 6
    assert "missing or is not a regular file" in completed.stderr

    target = tmp_path / "target.json"
    target.write_text('{"lap_count": 1}', encoding="utf-8")
    link = tmp_path / "metrics.json"
    link.symlink_to(target)
    completed = _run_metrics_validator(link)
    assert completed.returncode == 6
    assert "missing or is not a regular file" in completed.stderr
