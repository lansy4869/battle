from dataclasses import FrozenInstanceError
import json

import pytest

from vda_rhp_benchmark.graph_guard import validate_controller_graph


def safe_graph():
    return validate_controller_graph(
        {
            "planner": "controller",
            "safety": "controller",
            "relay": "relay",
            "monitor": "evaluator",
        },
        {
            "planner": {
                "subscriptions": [
                    "/scan",
                    "/odom",
                    "/parameter_events",
                    "/vda_rhp/planner/private_state",
                ],
                "publishers": ["/drive_vda_shadow"],
            },
            "safety": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": ["/vda_rhp/safety/status"],
            },
            "relay": {
                "subscriptions": ["/drive_vda_shadow"],
                "publishers": ["/drive_sim"],
            },
            "monitor": {
                "subscriptions": [
                    "/vda_benchmark/ground_truth/odom",
                    "/f1tenth_gym/experiment_status",
                ],
                "publishers": [],
            },
        },
    )


def test_graph_guard_inspects_every_controller_and_relay_edge():
    verdict = safe_graph()

    assert verdict.accepted
    assert verdict.violations == ()
    assert {node.node_name for node in verdict.inspected_nodes} == {
        "planner",
        "safety",
        "relay",
        "monitor",
    }
    assert ("monitor", "evaluator") in {
        (node.node_name, node.role) for node in verdict.inspected_nodes
    }
    assert {
        (edge.node_name, edge.role, edge.direction, edge.topic)
        for edge in verdict.inspected_edges
    } >= {
        ("planner", "controller", "subscription", "/scan"),
        ("safety", "controller", "subscription", "/odom"),
        ("relay", "relay", "subscription", "/drive_vda_shadow"),
        ("relay", "relay", "publisher", "/drive_sim"),
        (
            "monitor",
            "evaluator",
            "subscription",
            "/vda_benchmark/ground_truth/odom",
        ),
    }

    payload = verdict.to_dict()
    assert json.loads(json.dumps(payload))["accepted"] is True
    with pytest.raises(FrozenInstanceError):
        verdict.accepted = False


@pytest.mark.parametrize(
    "controller_publishers",
    [[], ["/drive_vda_shadow"]],
)
def test_shadow_command_has_exactly_one_global_controller_owner(
    controller_publishers,
):
    verdict = validate_controller_graph(
        {"planner": "controller", "monitor": "evaluator"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": controller_publishers,
            },
            "monitor": {
                "subscriptions": [],
                "publishers": ["/drive_vda_shadow"],
            },
        },
    )

    assert not verdict.accepted
    assert any(
        "/drive_vda_shadow" in violation
        and ("controller" in violation or "exactly one" in violation)
        for violation in verdict.violations
    )


def test_evaluator_outputs_cannot_feed_a_controller_input():
    verdict = validate_controller_graph(
        {"planner": "controller", "monitor": "evaluator"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom", "/vda_rhp/evaluator/score"],
                "publishers": ["/drive_vda_shadow"],
            },
            "monitor": {
                "subscriptions": ["/vda_benchmark/ground_truth/odom"],
                "publishers": ["/vda_rhp/evaluator/score"],
            },
        },
    )

    assert not verdict.accepted
    assert any(
        "evaluator" in violation
        and "controller" in violation
        and "/vda_rhp/evaluator/score" in violation
        for violation in verdict.violations
    )


def test_undeclared_supplied_node_cannot_hide_a_shadow_publisher():
    verdict = validate_controller_graph(
        {"planner": "controller"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": ["/drive_vda_shadow"],
            },
            "rogue": {
                "subscriptions": [],
                "publishers": ["/drive_vda_shadow"],
            },
        },
    )

    assert not verdict.accepted
    assert any(
        edge.node_name == "rogue"
        and edge.direction == "publisher"
        and edge.topic == "/drive_vda_shadow"
        for edge in verdict.inspected_edges
    )
    assert any("role" in violation and "rogue" in violation for violation in verdict.violations)


@pytest.mark.parametrize(
    "topic",
    [
        "/map",
        "/tf",
        "/tf_static",
        "/clock",
        "/drive",
        "/vda_benchmark/ground_truth/odom",
        "/track/centerline",
        "/track/raceline",
        "/f1tenth_gym/experiment_status",
        "/simulator/state",
        "/unknown",
    ],
)
def test_graph_guard_rejects_forbidden_and_unknown_controller_topics(topic):
    verdict = validate_controller_graph(
        {"planner": "controller"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom", topic],
                "publishers": ["/drive_vda_shadow"],
            }
        },
    )

    assert not verdict.accepted
    assert any(topic in violation for violation in verdict.violations)


@pytest.mark.parametrize(
    "topic",
    [
        "/vda_rhp/planner_debug",
        "/vda_rhp/planner_profiling",
        "/vda_rhp/committed_trajectory",
        "/vda_rhp/temporal_corridor",
    ],
)
def test_controller_rejects_output_only_evidence_topics(topic):
    verdict = validate_controller_graph(
        {"planner": "controller"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom", topic],
                "publishers": ["/drive_vda_shadow"],
            }
        },
    )

    assert not verdict.accepted
    assert any(topic in violation for violation in verdict.violations)


@pytest.mark.parametrize(
    "topic",
    [
        "/drive",
        "/drive_sim",
        "/vda_benchmark/ground_truth/odom",
        "/vda_rhp/ground_truth/debug",
        "/global/debug",
        "/unknown",
    ],
)
def test_controller_publishers_cannot_bypass_the_private_relay(topic):
    verdict = validate_controller_graph(
        {"planner": "controller"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": [topic],
            }
        },
    )

    assert not verdict.accepted
    assert any(topic in violation for violation in verdict.violations)


@pytest.mark.parametrize(
    "topic", ["/drive_vda_shadow", "/vda_rhp/planner/debug"]
)
def test_controller_publishers_stay_on_private_method_topics(topic):
    publishers = ["/drive_vda_shadow"]
    if topic != "/drive_vda_shadow":
        publishers.append(topic)
    verdict = validate_controller_graph(
        {"planner": "controller"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": publishers,
            }
        },
    )

    assert verdict.accepted


@pytest.mark.parametrize(
    "publishers",
    [
        {"planner": ["/vda_rhp/planner/debug"], "safety": []},
        {
            "planner": ["/drive_vda_shadow"],
            "safety": ["/drive_vda_shadow"],
        },
    ],
)
def test_exactly_one_controller_may_publish_the_shadow_command(publishers):
    verdict = validate_controller_graph(
        {"planner": "controller", "safety": "controller"},
        {
            name: {
                "subscriptions": ["/scan", "/odom"],
                "publishers": topics,
            }
            for name, topics in publishers.items()
        },
    )

    assert not verdict.accepted
    assert any(
        "exactly one" in violation and "/drive_vda_shadow" in violation
        for violation in verdict.violations
    )


@pytest.mark.parametrize(
    "node_infos",
    [
        {},
        {"planner": {"subscriptions": ["/scan"], "publishers": []}},
        {"relay": {"subscriptions": ["/drive_vda_shadow"], "publishers": []}},
    ],
)
def test_graph_guard_fails_closed_on_missing_owned_node_evidence(node_infos):
    verdict = validate_controller_graph(
        {"planner": "controller", "relay": "relay"}, node_infos
    )

    assert not verdict.accepted
    assert verdict.violations


@pytest.mark.parametrize(
    "subscriptions,publishers",
    [
        (["/scan"], ["/drive_sim"]),
        (["/drive_vda_shadow", "/parameter_events"], ["/drive_sim"]),
        (["/drive_vda_shadow"], []),
        (["/drive_vda_shadow"], ["/drive_sim", "/debug"]),
        (["/drive_vda_shadow"], ["/drive"]),
    ],
)
def test_relay_edges_must_match_the_private_command_contract(
    subscriptions, publishers
):
    verdict = validate_controller_graph(
        {"relay": "relay"},
        {
            "relay": {
                "subscriptions": subscriptions,
                "publishers": publishers,
            }
        },
    )

    assert not verdict.accepted
    assert any("relay" in violation for violation in verdict.violations)


def test_graph_guard_rejects_malformed_or_unknown_owned_role_evidence():
    with pytest.raises((TypeError, ValueError)):
        validate_controller_graph(
            {"planner": "controller"},
            {"planner": {"subscriptions": "/scan", "publishers": []}},
        )

    verdict = validate_controller_graph(
        {"planner": "controller", "mystery": "unknown"},
        {
            "planner": {
                "subscriptions": ["/scan", "/odom"],
                "publishers": ["/drive_vda_shadow"],
            },
            "mystery": {"subscriptions": ["/map"], "publishers": []},
        },
    )
    assert not verdict.accepted
    assert any("unknown process role" in item for item in verdict.violations)
