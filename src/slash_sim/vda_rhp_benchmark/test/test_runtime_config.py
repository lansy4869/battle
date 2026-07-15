import hashlib
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError
import pytest

from vda_rhp_benchmark.runtime_config import (
    load_method_topic_profile,
    resolve_config_path,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_config_resolver_prefers_registered_ament_share(tmp_path):
    share = tmp_path / "install/share/vda_rhp_benchmark"
    config = share / "config/rosbag_qos.yaml"
    config.parent.mkdir(parents=True)
    config.write_text("/scan: {}\n", encoding="utf-8")

    resolved = resolve_config_path(
        "rosbag_qos.yaml",
        share_resolver=lambda package_name: str(share),
    )

    assert resolved == config.resolve()
    assert resolved.is_file()


def test_config_resolver_falls_back_to_source_only_when_package_is_unregistered():
    def package_not_found(package_name):
        raise PackageNotFoundError(package_name)

    resolved = resolve_config_path(
        "bag_topics.yaml",
        share_resolver=package_not_found,
    )

    assert resolved == (PACKAGE_ROOT / "config/bag_topics.yaml").resolve()
    assert resolved.is_file()


def test_registered_share_with_missing_config_fails_closed(tmp_path):
    share = tmp_path / "install/share/vda_rhp_benchmark"
    share.mkdir(parents=True)

    with pytest.raises(FileNotFoundError, match="rosbag_qos.yaml"):
        resolve_config_path(
            "rosbag_qos.yaml",
            share_resolver=lambda package_name: str(share),
        )


def test_config_resolver_rejects_relative_registered_share():
    with pytest.raises(ValueError, match="share.*absolute"):
        resolve_config_path(
            "rosbag_qos.yaml",
            share_resolver=lambda package_name: "relative/install/share",
        )


def test_config_resolver_propagates_unexpected_ament_errors():
    def broken_index(package_name):
        raise RuntimeError("ament index is unreadable")

    with pytest.raises(RuntimeError, match="ament index is unreadable"):
        resolve_config_path("rosbag_qos.yaml", share_resolver=broken_index)


@pytest.mark.parametrize(
    "name",
    [
        "/tmp/rosbag_qos.yaml",
        "../rosbag_qos.yaml",
        "config/rosbag_qos.yaml",
        "unknown.yaml",
        "",
        None,
    ],
)
def test_config_resolver_rejects_unsafe_or_unknown_names(name):
    with pytest.raises((TypeError, ValueError), match="config"):
        resolve_config_path(name, share_resolver=lambda package_name: "/unused")


def test_method_topic_profile_is_ordered_typed_and_fails_on_unknown_method():
    profile = load_method_topic_profile(
        "zero_command",
        share_resolver=lambda package_name: str(PACKAGE_ROOT),
    )

    assert tuple(profile.items()) == (
        ("/scan", "sensor_msgs/msg/LaserScan"),
        ("/odom", "nav_msgs/msg/Odometry"),
        ("/drive_vda_shadow", "ackermann_msgs/msg/AckermannDriveStamped"),
        (
            "/f1tenth_gym/experiment_status",
            "vda_rhp_msgs/msg/ExperimentStatus",
        ),
        ("/vda_benchmark/ground_truth/odom", "nav_msgs/msg/Odometry"),
    )
    with pytest.raises(ValueError, match="unknown.*method"):
        load_method_topic_profile(
            "not_registered",
            share_resolver=lambda package_name: str(PACKAGE_ROOT),
        )


@pytest.mark.parametrize("contents", ["null\n", "- not\n- a\n- mapping\n"])
def test_method_topic_profile_rejects_non_mapping_yaml(tmp_path, contents):
    share = tmp_path / "install/share/vda_rhp_benchmark"
    config = share / "config/bag_topics.yaml"
    config.parent.mkdir(parents=True)
    config.write_text(contents, encoding="utf-8")

    with pytest.raises(ValueError, match="bag topic config"):
        load_method_topic_profile(
            "zero_command",
            share_resolver=lambda package_name: str(share),
        )


def test_method_topic_profile_rejects_boolean_schema_version(tmp_path):
    share = tmp_path / "install/share/vda_rhp_benchmark"
    config = share / "config/bag_topics.yaml"
    config.parent.mkdir(parents=True)
    config.write_text(
        "version: true\nmethods:\n  zero_command:\n    /scan: sensor_msgs/msg/LaserScan\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="version 1"):
        load_method_topic_profile(
            "zero_command",
            share_resolver=lambda package_name: str(share),
        )


def test_method_topic_profile_rejects_relative_injected_config_path():
    with pytest.raises(ValueError, match="config path.*absolute"):
        load_method_topic_profile(
            "zero_command",
            config_path=Path("relative/bag_topics.yaml"),
        )


def test_method_topic_profile_is_parsed_from_the_expected_digest(tmp_path):
    config = tmp_path / "bag_topics.yaml"
    config.write_text(
        "version: 1\nmethods:\n  zero_command:\n"
        "    /scan: sensor_msgs/msg/LaserScan\n",
        encoding="utf-8",
    )
    expected = hashlib.sha256(config.read_bytes()).hexdigest()

    profile = load_method_topic_profile(
        "zero_command", config_path=config, expected_sha256=expected
    )
    assert tuple(profile) == ("/scan",)

    config.write_bytes(config.read_bytes() + b"\n# changed\n")
    with pytest.raises(ValueError, match="changed while binding"):
        load_method_topic_profile(
            "zero_command", config_path=config, expected_sha256=expected
        )
