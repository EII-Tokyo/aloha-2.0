#!/usr/bin/env python3
"""Read-only ROS readiness gate for one-command ALOHA collection."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class ExpectedGraph:
    nodes: frozenset[str]
    joint_topics: frozenset[str]
    camera_topics: frozenset[str]

    @property
    def topics(self) -> frozenset[str]:
        return self.joint_topics | self.camera_topics


@dataclass(frozen=True)
class GraphStatus:
    state: str
    missing_nodes: tuple[str, ...]
    missing_topics: tuple[str, ...]


def _required_names(items, *, kind: str) -> tuple[str, ...]:
    names = tuple(item.get("name", "") for item in items)
    if not names or any(
        not isinstance(name, str) or not name.strip()
        for name in names
    ):
        raise ValueError(f"{kind} names must be non-empty strings")
    if len(set(names)) != len(names):
        raise ValueError(f"{kind} names must be unique")
    return names


def build_expected_graph(config: dict) -> ExpectedGraph:
    robot = config.get("robot", {})
    leader_names = _required_names(
        robot.get("leader_arms", []),
        kind="leader arm",
    )
    follower_names = _required_names(
        robot.get("follower_arms", []),
        kind="follower arm",
    )
    arm_names = leader_names + follower_names
    if len(set(arm_names)) != len(arm_names):
        raise ValueError("all arm names must be unique")

    cameras = robot.get("cameras", {})
    camera_names = _required_names(
        cameras.get("camera_instances", []),
        kind="camera",
    )
    template = cameras.get("common_parameters", {}).get(
        "color_image_topic_name",
        "{}/camera/color/image_raw",
    )
    if not isinstance(template, str) or template.count("{}") != 1:
        raise ValueError(
            "camera color_image_topic_name must contain one {}"
        )

    arm_nodes = {f"/{name}/xs_sdk" for name in arm_names}
    camera_nodes = {f"/{name}/camera" for name in camera_names}
    joint_topics = {
        f"/{name}/joint_states" for name in arm_names
    }
    camera_topics = {
        "/" + template.format(name).lstrip("/")
        for name in camera_names
    }
    return ExpectedGraph(
        nodes=frozenset(arm_nodes | camera_nodes),
        joint_topics=frozenset(joint_topics),
        camera_topics=frozenset(camera_topics),
    )


def classify_graph(
    expected: ExpectedGraph,
    actual_nodes: Iterable[str],
    actual_topics: Iterable[str],
) -> GraphStatus:
    node_set = set(actual_nodes)
    topic_set = set(actual_topics)
    missing_nodes = tuple(sorted(expected.nodes - node_set))
    missing_topics = tuple(sorted(expected.topics - topic_set))
    present_count = (
        len(expected.nodes & node_set)
        + len(expected.topics & topic_set)
    )
    if not missing_nodes and not missing_topics:
        state = "complete"
    elif present_count == 0:
        state = "empty"
    else:
        state = "partial"
    return GraphStatus(
        state=state,
        missing_nodes=missing_nodes,
        missing_topics=missing_topics,
    )


def valid_joint_message(message) -> bool:
    names = tuple(getattr(message, "name", ()))
    positions = tuple(getattr(message, "position", ()))
    return bool(names) and len(names) == len(positions)


def valid_image_message(message) -> bool:
    return (
        int(getattr(message, "width", 0)) > 0
        and int(getattr(message, "height", 0)) > 0
        and bool(getattr(message, "data", b""))
    )
