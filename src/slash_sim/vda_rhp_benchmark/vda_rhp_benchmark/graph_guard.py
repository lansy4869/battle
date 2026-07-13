"""Fail-closed validation of controller-owned ROS graph evidence."""

from dataclasses import dataclass
from typing import Any, Dict, Mapping, Sequence, Tuple


_OWNED_ROLES = frozenset({"controller", "relay"})
_KNOWN_ROLES = frozenset(
    {"simulator", "controller", "relay", "evaluator", "infrastructure"}
)
_CONTROLLER_SUBSCRIPTIONS = frozenset(
    {"/scan", "/odom", "/parameter_events"}
)
_FORBIDDEN_GLOBAL_SUBSCRIPTIONS = frozenset(
    {"/map", "/tf", "/tf_static", "/clock", "/drive"}
)
_FORBIDDEN_TOPIC_MARKERS = (
    "ground_truth",
    "centerline",
    "raceline",
    "experiment_status",
    "simulator/state",
    "simulator_state",
)
_RELAY_SUBSCRIPTIONS = ("/drive_vda_shadow",)
_RELAY_PUBLISHERS = ("/drive_sim",)


@dataclass(frozen=True)
class GraphEdge:
    """One observed publisher or subscription edge for an owned process."""

    node_name: str
    role: str
    direction: str
    topic: str

    def to_dict(self) -> Dict[str, str]:
        return {
            "node_name": self.node_name,
            "role": self.role,
            "direction": self.direction,
            "topic": self.topic,
        }


@dataclass(frozen=True)
class InspectedNode:
    """Normalized graph evidence inspected for an owned process."""

    node_name: str
    role: str
    subscriptions: Tuple[str, ...]
    publishers: Tuple[str, ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "node_name": self.node_name,
            "role": self.role,
            "subscriptions": list(self.subscriptions),
            "publishers": list(self.publishers),
        }


@dataclass(frozen=True)
class GraphVerdict:
    """Serializable result of validating all controller and relay edges."""

    accepted: bool
    violations: Tuple[str, ...]
    inspected_nodes: Tuple[InspectedNode, ...]
    inspected_edges: Tuple[GraphEdge, ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "accepted": self.accepted,
            "violations": list(self.violations),
            "inspected_nodes": [node.to_dict() for node in self.inspected_nodes],
            "inspected_edges": [edge.to_dict() for edge in self.inspected_edges],
        }


def _mapping(value: Any, field_name: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise TypeError("{} must be a mapping".format(field_name))
    return value


def _node_name(value: Any) -> str:
    if not isinstance(value, str) or not value or not value.startswith("/"):
        # Process identifiers are normally not ROS node names, so only reject
        # empty or non-string values. A leading slash remains valid evidence.
        if not isinstance(value, str) or not value:
            raise ValueError("process name must be a non-empty string")
    return value


def _topics(value: Any, field_name: str) -> Tuple[str, ...]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise TypeError("{} must be a sequence of topics".format(field_name))

    topics = []
    for topic in value:
        if (
            not isinstance(topic, str)
            or not topic.startswith("/")
            or topic == "/"
            or any(character.isspace() for character in topic)
        ):
            raise ValueError("{} contains an invalid absolute topic".format(field_name))
        topics.append(topic)
    if len(set(topics)) != len(topics):
        raise ValueError("{} contains duplicate topics".format(field_name))
    return tuple(sorted(topics))


def _forbidden_controller_topic(topic: str) -> bool:
    lowered = topic.lower()
    return topic in _FORBIDDEN_GLOBAL_SUBSCRIPTIONS or any(
        marker in lowered for marker in _FORBIDDEN_TOPIC_MARKERS
    )


def _controller_subscription_allowed(topic: str) -> bool:
    if _forbidden_controller_topic(topic):
        return False
    return topic in _CONTROLLER_SUBSCRIPTIONS or topic.startswith("/vda_rhp/")


def _controller_publisher_allowed(topic: str) -> bool:
    if _forbidden_controller_topic(topic):
        return False
    return topic == "/drive_vda_shadow" or topic.startswith("/vda_rhp/")


def validate_controller_graph(
    process_roles: Mapping[str, str],
    node_infos: Mapping[str, Mapping[str, Sequence[str]]],
) -> GraphVerdict:
    """Validate all owned controller/relay edges from a graph snapshot.

    Evaluator, simulator, and infrastructure nodes are intentionally outside
    the controller input boundary. Unknown roles are rejected so a process
    cannot evade inspection by inventing a role.
    """

    roles = _mapping(process_roles, "process_roles")
    infos = _mapping(node_infos, "node_infos")
    normalized_roles = []
    violations = []

    for raw_name, role in roles.items():
        name = _node_name(raw_name)
        if not isinstance(role, str):
            raise TypeError("process role for {} must be a string".format(name))
        normalized_roles.append((name, role))
        if role not in _KNOWN_ROLES:
            violations.append(
                "{} has unknown process role {!r}".format(name, role)
            )

    inspected_nodes = []
    inspected_edges = []
    for name, role in sorted(normalized_roles):
        if role not in _OWNED_ROLES:
            continue

        raw_info = infos.get(name)
        if raw_info is None:
            violations.append("{} {} is missing node evidence".format(role, name))
            subscriptions = ()
            publishers = ()
        else:
            info = _mapping(raw_info, "node_infos[{!r}]".format(name))
            missing_fields = [
                field
                for field in ("subscriptions", "publishers")
                if field not in info
            ]
            for field in missing_fields:
                violations.append(
                    "{} {} is missing {} evidence".format(role, name, field)
                )
            subscriptions = _topics(
                info.get("subscriptions", ()),
                "node_infos[{!r}].subscriptions".format(name),
            )
            publishers = _topics(
                info.get("publishers", ()),
                "node_infos[{!r}].publishers".format(name),
            )

        inspected_nodes.append(
            InspectedNode(
                node_name=name,
                role=role,
                subscriptions=subscriptions,
                publishers=publishers,
            )
        )
        inspected_edges.extend(
            GraphEdge(name, role, "subscription", topic)
            for topic in subscriptions
        )
        inspected_edges.extend(
            GraphEdge(name, role, "publisher", topic) for topic in publishers
        )

        if role == "controller":
            for topic in subscriptions:
                if not _controller_subscription_allowed(topic):
                    violations.append(
                        "controller {} has forbidden or unknown subscription {}".format(
                            name, topic
                        )
                    )
            for topic in publishers:
                if not _controller_publisher_allowed(topic):
                    violations.append(
                        "controller {} has forbidden or unknown publisher {}".format(
                            name, topic
                        )
                    )
        elif subscriptions != _RELAY_SUBSCRIPTIONS:
            violations.append(
                "relay {} subscriptions must be exactly {}".format(
                    name, _RELAY_SUBSCRIPTIONS[0]
                )
            )
        if role == "relay" and publishers != _RELAY_PUBLISHERS:
            violations.append(
                "relay {} publishers must be exactly {}".format(
                    name, _RELAY_PUBLISHERS[0]
                )
            )

    shadow_publishers = tuple(
        node.node_name
        for node in inspected_nodes
        if node.role == "controller"
        and "/drive_vda_shadow" in node.publishers
    )
    if len(shadow_publishers) != 1:
        owners = ", ".join(shadow_publishers) if shadow_publishers else "none"
        violations.append(
            "exactly one controller must publish /drive_vda_shadow; "
            "observed {} ({})".format(len(shadow_publishers), owners)
        )

    evidence_nodes = tuple(inspected_nodes)
    evidence_edges = tuple(inspected_edges)
    evidence_violations = tuple(violations)
    return GraphVerdict(
        accepted=not evidence_violations,
        violations=evidence_violations,
        inspected_nodes=evidence_nodes,
        inspected_edges=evidence_edges,
    )


__all__ = [
    "GraphEdge",
    "GraphVerdict",
    "InspectedNode",
    "validate_controller_graph",
]
