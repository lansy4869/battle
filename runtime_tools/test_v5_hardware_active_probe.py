from v5_hardware_active_probe import recorded_topology_checks


def topology(extra_subscriber=None, extra_publisher=None):
    observer_subscriptions = []
    if extra_subscriber is not None:
        observer_subscriptions = [extra_subscriber]
    candidate_publishers = ["wall_following2"]
    if extra_publisher is not None:
        candidate_publishers.append(extra_publisher)
    return {
        "/drive_v5_shadow": {
            "publishers": candidate_publishers,
            "subscriptions": ["v5_hardware_guard"] + observer_subscriptions,
        },
        "/v5_hw/ackermann_cmd": {
            "publishers": ["v5_hardware_guard"],
            "subscriptions": [
                "ackermann_to_vesc_node",
            ]
            + observer_subscriptions,
        },
        "/v5_hw/commands/motor/speed": {
            "publishers": ["ackermann_to_vesc_node"],
            "subscriptions": ["vesc_driver"] + observer_subscriptions,
        },
    }


def test_recorded_topology_allows_named_readonly_recorder():
    checks = recorded_topology_checks(
        topology(extra_subscriber="_ros2cli_rosbag2"),
        {"_ros2cli_rosbag2"},
    )
    assert all(checks.values())


def test_recorded_topology_rejects_unknown_extra_subscriber():
    checks = recorded_topology_checks(
        topology(extra_subscriber="unknown_observer"),
        {"_ros2cli_rosbag2"},
    )
    assert not all(checks.values())


def test_recorded_topology_never_allows_extra_publisher():
    checks = recorded_topology_checks(
        topology(extra_publisher="_ros2cli_rosbag2"),
        {"_ros2cli_rosbag2"},
    )
    assert checks["candidate_topology"] is False
