#!/usr/bin/env python3
"""Bounded active evidence probe for a raised-wheel v5 speed gate."""

import argparse
import json
import time

import rclpy

from v5_hardware_prearm_probe import PrearmProbe


def recorded_topology_checks(topology, readonly_observer_nodes):
    allowed = set(str(name) for name in readonly_observer_nodes)

    def publishers(topic):
        return set(topology[topic]["publishers"])

    def subscriptions(topic):
        return set(topology[topic]["subscriptions"])

    def expected_subscriptions(topic, expected):
        actual = subscriptions(topic)
        required = set(expected)
        return required.issubset(actual) and actual - required <= allowed

    return {
        "candidate_topology": (
            publishers("/drive_v5_shadow") == {"wall_following2"}
            and expected_subscriptions(
                "/drive_v5_shadow",
                {"v5_hardware_guard"},
            )
        ),
        "guard_topology": (
            publishers("/v5_hw/ackermann_cmd") == {"v5_hardware_guard"}
            and expected_subscriptions(
                "/v5_hw/ackermann_cmd",
                {"ackermann_to_vesc_node"},
            )
        ),
        "motor_topology": (
            publishers("/v5_hw/commands/motor/speed")
            == {"ackermann_to_vesc_node"}
            and expected_subscriptions(
                "/v5_hw/commands/motor/speed",
                {"vesc_driver"},
            )
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--max-speed-mps", type=float, required=True)
    parser.add_argument("--max-erpm", type=float, required=True)
    parser.add_argument(
        "--readonly-observer-node",
        action="append",
        default=[],
        help="Exact extra subscriber node allowed during recorded runs.",
    )
    parsed = parser.parse_args()

    rclpy.init()
    node = PrearmProbe()
    deadline = time.monotonic() + max(1.0, parsed.duration)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

        base = node.report("full")
        counts = node.counts
        topology_checks = recorded_topology_checks(
            base["topology"],
            parsed.readonly_observer_node,
        )
        checks = {
            "all_required_streams_present": base["checks"][
                "all_required_streams_present"
            ],
            "all_values_finite": node.non_finite_count == 0,
            "deadman_continuously_pressed": (
                counts["joy"] > 0
                and node.deadman_pressed_count == counts["joy"]
            ),
            "guard_continuously_armed": (
                counts["guard_armed"] > 0
                and node.armed_true_count == counts["guard_armed"]
            ),
            "guard_authorized_only": node.status_values == {"authorized"},
            "guard_speed_active_and_bounded": (
                0.05 < node.max_abs_guard_speed
                <= float(parsed.max_speed_mps) + 1.0e-6
            ),
            "guard_steering_bounded": node.max_abs_guard_steering <= 0.220001,
            "motor_erpm_active_and_bounded": (
                10.0 < node.max_abs_motor_erpm_command
                <= float(parsed.max_erpm) + 1.0e-3
            ),
            "vesc_rotating_but_bounded": (
                10.0 < node.max_abs_vesc_speed_erpm
                <= 1.5 * float(parsed.max_erpm) + 100.0
            ),
            "vesc_no_fault": node.vesc_fault_codes == {0},
            "vesc_powered": node.vesc_voltage_min > 5.0,
            "servo_command_bounded": (
                0.15 <= node.servo_min <= node.servo_max <= 0.85
            ),
            "candidate_topology": topology_checks["candidate_topology"],
            "guard_topology": topology_checks["guard_topology"],
            "motor_topology": topology_checks["motor_topology"],
            "no_global_motor_bypass": base["checks"]["no_global_motor_bypass"],
        }
        report = dict(base)
        report.update(
            {
                "phase": "active",
                "verdict": "PASS" if all(checks.values()) else "FAIL",
                "checks": checks,
                "qualified_max_speed_mps": float(parsed.max_speed_mps),
                "qualified_max_erpm": float(parsed.max_erpm),
                "allowed_readonly_observer_nodes": sorted(
                    set(parsed.readonly_observer_node)
                ),
            }
        )
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0 if report["verdict"] == "PASS" else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
