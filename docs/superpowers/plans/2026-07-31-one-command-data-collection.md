# One-Command ALOHA Data Collection Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Provide `./scripts/collect.sh` as a fail-closed host command that creates or reuses the validated ALOHA Docker/ROS runtime and enters the interactive recorder only after four arms, four cameras, and NVENC are ready.

**Architecture:** A Bash launcher owns host-side locking, Docker state inspection, bringup lifecycle, conflict detection, capability checks, and foreground recorder attachment. A separate Python helper owns read-only ROS graph and live-message readiness, with pure dependency-injected functions so device-free tests can cover timing and missing-resource behavior.

**Tech Stack:** GNU Bash 5.2, Docker 29, ROS 2 Humble `rclpy`, Python 3.10/3.12, `sensor_msgs`, PyYAML, pytest, Git, device-free Docker regression.

---

## File Map

- Create `scripts/check_collect_ready.py`: derive expected ROS resources from a robot config, classify graph state, wait for stable graph presence, and subscribe until every required topic is live.
- Create `scripts/collect.sh`: parse the operator CLI, lock, validate or create `aloha2-collect`, manage bringup, run readiness and NVENC gates, and attach the recorder.
- Create `tests/test_collect_ready.py`: device-free policy, timing, and configuration tests for the readiness helper.
- Create `tests/fakes/fake_docker.py`: deterministic Docker CLI replacement used only by launcher tests.
- Create `tests/test_collect_launcher.py`: device-free launcher state-machine and command-contract tests.
- Create `tests/test_collect_docs.py`: keep the recommended and fallback workflows documented.
- Modify `README.md`: make one-command collection the normal workflow and retain the manual procedure as fallback.
- Reference only `docs/superpowers/specs/2026-07-31-one-command-data-collection-design.md`: the approved behavior contract.

Do not modify `scripts/record_episodes_copy.py`, `launch/aloha_bringup.launch.py`,
`scripts/safe_stop_container.sh`, or any robot safety module.

## Test Environment

Machine 103 has Bash and Docker but no host `pytest` or `shellcheck`. Do not
install host packages. Run Python tests inside a device-free container without
`/dev`, `--privileged`, NVIDIA, or host networking:

```bash
docker run --rm \
  --name aloha-collect-device-free-tests \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider \
      tests/test_collect_ready.py \
      tests/test_collect_launcher.py \
      tests/test_collect_docs.py
  '
```

Each task narrows this command to the test files it has introduced. Keep the
feature worktree mounted read-only, disable Python bytecode and the pytest
cache, and never mount `/dev` or attach robot devices for RED/GREEN or
regression tests.

### Task 1: Build the pure readiness policy

**Files:**

- Create: `tests/test_collect_ready.py`
- Create: `scripts/check_collect_ready.py`

- [ ] **Step 1: Write configuration and graph-classification tests**

Create `tests/test_collect_ready.py` with:

```python
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "check_collect_ready.py"
)
SPEC = importlib.util.spec_from_file_location("check_collect_ready", SCRIPT)
ready = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = ready
SPEC.loader.exec_module(ready)


def stationary_config():
    return {
        "robot": {
            "leader_arms": [
                {"name": "leader_left"},
                {"name": "leader_right"},
            ],
            "follower_arms": [
                {"name": "follower_left"},
                {"name": "follower_right"},
            ],
            "cameras": {
                "common_parameters": {
                    "color_image_topic_name": (
                        "{}/camera/color/image_raw"
                    ),
                },
                "camera_instances": [
                    {"name": "camera_high"},
                    {"name": "camera_low"},
                    {"name": "camera_wrist_left"},
                    {"name": "camera_wrist_right"},
                ],
            },
        },
    }


def test_expected_graph_is_derived_from_robot_config():
    graph = ready.build_expected_graph(stationary_config())

    assert graph.nodes == frozenset(
        {
            "/leader_left/xs_sdk",
            "/leader_right/xs_sdk",
            "/follower_left/xs_sdk",
            "/follower_right/xs_sdk",
            "/camera_high/camera",
            "/camera_low/camera",
            "/camera_wrist_left/camera",
            "/camera_wrist_right/camera",
        }
    )
    assert graph.joint_topics == frozenset(
        {
            "/leader_left/joint_states",
            "/leader_right/joint_states",
            "/follower_left/joint_states",
            "/follower_right/joint_states",
        }
    )
    assert graph.camera_topics == frozenset(
        {
            "/camera_high/camera/color/image_raw",
            "/camera_low/camera/color/image_raw",
            "/camera_wrist_left/camera/color/image_raw",
            "/camera_wrist_right/camera/color/image_raw",
        }
    )


@pytest.mark.parametrize(
    "mutate,match",
    [
        (
            lambda config: config["robot"]["leader_arms"].append(
                {"name": "leader_left"}
            ),
            "unique",
        ),
        (
            lambda config: config["robot"].update(
                {"camera_instances": []}
            ),
            "camera",
        ),
    ],
)
def test_invalid_robot_config_is_rejected(mutate, match):
    config = stationary_config()
    if match == "camera":
        config["robot"]["cameras"]["camera_instances"] = []
    else:
        mutate(config)

    with pytest.raises(ValueError, match=match):
        ready.build_expected_graph(config)


def test_graph_classification_distinguishes_empty_partial_and_complete():
    expected = ready.build_expected_graph(stationary_config())

    empty = ready.classify_graph(expected, set(), set())
    assert empty.state == "empty"

    partial = ready.classify_graph(
        expected,
        {"/leader_left/xs_sdk"},
        {"/leader_left/joint_states"},
    )
    assert partial.state == "partial"
    assert "/leader_right/xs_sdk" in partial.missing_nodes

    complete = ready.classify_graph(
        expected,
        set(expected.nodes),
        set(expected.topics),
    )
    assert complete.state == "complete"
    assert complete.missing_nodes == ()
    assert complete.missing_topics == ()


def test_message_validation_rejects_empty_joint_and_image_payloads():
    assert ready.valid_joint_message(
        SimpleNamespace(name=["waist"], position=[0.1])
    )
    assert not ready.valid_joint_message(
        SimpleNamespace(name=[], position=[])
    )
    assert not ready.valid_joint_message(
        SimpleNamespace(name=["waist"], position=[])
    )
    assert ready.valid_image_message(
        SimpleNamespace(width=640, height=480, data=b"pixels")
    )
    assert not ready.valid_image_message(
        SimpleNamespace(width=0, height=480, data=b"pixels")
    )
    assert not ready.valid_image_message(
        SimpleNamespace(width=640, height=480, data=b"")
    )
```

- [ ] **Step 2: Run the new tests and verify RED**

Run:

```bash
docker run --rm \
  --name aloha-collect-ready-red \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests/test_collect_ready.py
  '
```

Expected: collection fails because `scripts/check_collect_ready.py` does not
exist.

- [ ] **Step 3: Implement the pure graph model**

Create `scripts/check_collect_ready.py` with:

```python
#!/usr/bin/env python3
"""Read-only ROS readiness gate for one-command ALOHA collection."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import time
from typing import Callable, Iterable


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
```

Keep ROS imports out of module scope so these policy tests run without a live
ROS context.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run the Step 2 command again.

Expected: `5 passed`.

- [ ] **Step 5: Commit the pure readiness policy**

```bash
git add scripts/check_collect_ready.py tests/test_collect_ready.py
git commit -m "feat: define collection readiness graph"
```

### Task 2: Add stable graph and live-message waiting

**Files:**

- Modify: `tests/test_collect_ready.py`
- Modify: `scripts/check_collect_ready.py`

- [ ] **Step 1: Add deterministic wait tests**

Append to `tests/test_collect_ready.py`:

```python
class FakeClock:
    def __init__(self):
        self.value = 0.0

    def monotonic(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


def test_graph_must_be_complete_on_two_consecutive_polls():
    expected = ready.build_expected_graph(stationary_config())
    clock = FakeClock()
    observations = iter(
        [
            (set(), set()),
            (set(expected.nodes), set(expected.topics)),
            ({"/leader_left/xs_sdk"}, set()),
            (set(expected.nodes), set(expected.topics)),
            (set(expected.nodes), set(expected.topics)),
        ]
    )
    reports = []

    remaining = ready.wait_for_stable_graph(
        expected,
        observe=lambda: next(observations),
        timeout=10.0,
        interval=1.0,
        stable_polls=2,
        monotonic=clock.monotonic,
        sleep=clock.sleep,
        report=reports.append,
    )

    assert remaining == pytest.approx(6.0)
    assert any("[WAIT]" in report for report in reports)
    assert reports[-1].startswith("[READY]")


def test_graph_wait_timeout_names_missing_resources():
    expected = ready.build_expected_graph(stationary_config())
    clock = FakeClock()

    with pytest.raises(TimeoutError, match="camera_high"):
        ready.wait_for_stable_graph(
            expected,
            observe=lambda: (
                set(expected.nodes) - {"/camera_high/camera"},
                set(expected.topics),
            ),
            timeout=2.0,
            interval=1.0,
            stable_polls=2,
            monotonic=clock.monotonic,
            sleep=clock.sleep,
            report=lambda _message: None,
        )


def test_message_wait_requires_every_topic():
    clock = FakeClock()
    required = {"/arm/joint_states", "/camera/color/image_raw"}
    callbacks = {}

    def subscribe(topic, callback):
        callbacks[topic] = callback
        return topic

    spins = 0

    def spin_once(_seconds):
        nonlocal spins
        spins += 1
        if spins == 1:
            callbacks["/arm/joint_states"]()
        elif spins == 2:
            callbacks["/camera/color/image_raw"]()
        clock.sleep(0.1)

    ready.wait_for_messages(
        required,
        subscribe=subscribe,
        spin_once=spin_once,
        timeout=1.0,
        monotonic=clock.monotonic,
        report=lambda _message: None,
    )

    assert spins == 2


def test_message_wait_timeout_names_silent_topic():
    clock = FakeClock()

    with pytest.raises(TimeoutError, match="camera"):
        ready.wait_for_messages(
            {"/camera"},
            subscribe=lambda _topic, _callback: object(),
            spin_once=lambda seconds: clock.sleep(seconds),
            timeout=0.2,
            monotonic=clock.monotonic,
            report=lambda _message: None,
        )
```

- [ ] **Step 2: Run the new wait tests and verify RED**

Run:

```bash
docker run --rm \
  --name aloha-collect-wait-red \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests/test_collect_ready.py
  '
```

Expected: four failures because the wait functions do not exist.

- [ ] **Step 3: Implement dependency-injected waiting**

Append before the CLI code in `scripts/check_collect_ready.py`:

```python
def _missing_text(status: GraphStatus) -> str:
    parts = []
    if status.missing_nodes:
        parts.append("nodes=" + ",".join(status.missing_nodes))
    if status.missing_topics:
        parts.append("topics=" + ",".join(status.missing_topics))
    return " ".join(parts)


def wait_for_stable_graph(
    expected: ExpectedGraph,
    *,
    observe: Callable[[], tuple[set[str], set[str]]],
    timeout: float,
    interval: float = 2.0,
    stable_polls: int = 2,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    report: Callable[[str], None] = print,
) -> float:
    if timeout <= 0 or interval <= 0 or stable_polls < 1:
        raise ValueError("wait timing values must be positive")
    deadline = monotonic() + timeout
    consecutive = 0
    last_status = classify_graph(expected, set(), set())
    while monotonic() < deadline:
        nodes, topics = observe()
        last_status = classify_graph(expected, nodes, topics)
        if last_status.state == "complete":
            consecutive += 1
            if consecutive >= stable_polls:
                report("[READY] ROS graph is stable")
                return max(0.0, deadline - monotonic())
        else:
            consecutive = 0
            report("[WAIT] " + _missing_text(last_status))
        sleep(min(interval, max(0.0, deadline - monotonic())))
    raise TimeoutError(
        "ROS graph readiness timed out: "
        + _missing_text(last_status)
    )


def wait_for_messages(
    required_topics: Iterable[str],
    *,
    subscribe: Callable[[str, Callable[[], None]], object],
    spin_once: Callable[[float], None],
    timeout: float,
    monotonic: Callable[[], float] = time.monotonic,
    report: Callable[[str], None] = print,
) -> None:
    required = set(required_topics)
    if not required or timeout <= 0:
        raise ValueError("message topics and timeout must be positive")
    seen: set[str] = set()
    subscriptions = []

    for topic in sorted(required):
        subscriptions.append(
            subscribe(topic, lambda topic=topic: seen.add(topic))
        )

    deadline = monotonic() + timeout
    last_missing = required
    while monotonic() < deadline:
        last_missing = required - seen
        if not last_missing:
            report("[READY] all required ROS topics are live")
            return
        report("[WAIT] live topics=" + ",".join(sorted(last_missing)))
        spin_once(min(0.1, max(0.0, deadline - monotonic())))
    raise TimeoutError(
        "ROS message readiness timed out: "
        + ",".join(sorted(last_missing))
    )
```

The retained `subscriptions` local prevents subscriptions from being garbage
collected during the wait.

- [ ] **Step 4: Add the ROS CLI adapter**

Append to `scripts/check_collect_ready.py`:

```python
def _full_node_name(name: str, namespace: str) -> str:
    prefix = "" if namespace == "/" else namespace.rstrip("/")
    return f"{prefix}/{name}"


def _load_config(path: Path) -> dict:
    import yaml

    with path.open(encoding="utf-8") as stream:
        loaded = yaml.safe_load(stream)
    if not isinstance(loaded, dict):
        raise ValueError(f"robot config must be a mapping: {path}")
    return loaded


def _run_ros(args) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState

    repo_root = Path(__file__).resolve().parents[1]
    config_path = (
        repo_root / "config" / "robot" / f"{args.robot}.yaml"
    )
    expected = build_expected_graph(_load_config(config_path))

    rclpy.init()
    node = Node("aloha_collect_readiness")
    try:
        def observe():
            nodes = {
                _full_node_name(name, namespace)
                for name, namespace
                in node.get_node_names_and_namespaces()
            }
            topics = {
                name for name, _types in node.get_topic_names_and_types()
            }
            return nodes, topics

        if args.classify_graph:
            deadline = time.monotonic() + args.timeout
            best = classify_graph(expected, set(), set())
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                nodes, topics = observe()
                current = classify_graph(expected, nodes, topics)
                if current.state == "complete":
                    best = current
                    break
                if current.state == "partial":
                    best = current
            print(best.state)
            return 0

        remaining = wait_for_stable_graph(
            expected,
            observe=observe,
            timeout=args.timeout,
        )

        def subscribe(topic, callback):
            message_type = (
                JointState
                if topic in expected.joint_topics
                else Image
            )
            validator = (
                valid_joint_message
                if topic in expected.joint_topics
                else valid_image_message
            )

            def accept_valid(message):
                if validator(message):
                    callback()

            return node.create_subscription(
                message_type,
                topic,
                accept_valid,
                qos_profile_sensor_data,
            )

        wait_for_messages(
            expected.topics,
            subscribe=subscribe,
            spin_once=lambda seconds: rclpy.spin_once(
                node,
                timeout_sec=seconds,
            ),
            timeout=remaining,
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Read-only ALOHA collection readiness gate.",
    )
    parser.add_argument("--robot", default="aloha_stationary")
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument(
        "--classify-graph",
        action="store_true",
        help="Print empty, partial, or complete without waiting.",
    )
    args = parser.parse_args(argv)
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    return args


def main(argv=None) -> int:
    try:
        return _run_ros(parse_args(argv))
    except (FileNotFoundError, TimeoutError, ValueError) as exc:
        print(f"[ERROR] {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
```

- [ ] **Step 5: Run all readiness tests and syntax checks**

Run:

```bash
python3 -m py_compile scripts/check_collect_ready.py
docker run --rm \
  --name aloha-collect-ready-green \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests/test_collect_ready.py
  '
```

Expected: host compile succeeds and `9 passed` in the device-free container.

- [ ] **Step 6: Commit live readiness**

```bash
git add scripts/check_collect_ready.py tests/test_collect_ready.py
git commit -m "feat: wait for collection data readiness"
```

### Task 3: Specify the complete launcher state machine in tests

**Files:**

- Create: `tests/fakes/fake_docker.py`
- Create: `tests/test_collect_launcher.py`
- Target under test: `scripts/collect.sh` (created in Task 4)

- [ ] **Step 1: Create the deterministic Docker replacement**

Create `tests/fakes/fake_docker.py`:

```python
#!/usr/bin/env python3
import os
from pathlib import Path
import shlex
import sys


args = sys.argv[1:]
log_path = Path(os.environ["FAKE_DOCKER_LOG"])
with log_path.open("a", encoding="utf-8") as stream:
    stream.write(shlex.join(args) + "\n")


def env(name, default=""):
    return os.environ.get(name, default)


if not args:
    raise SystemExit(2)

command = args[0]
joined = " ".join(args)

if command in {"info", "version"}:
    raise SystemExit(0)

if command == "image" and args[1:2] == ["inspect"]:
    raise SystemExit(0)

if command == "inspect":
    if env("FAKE_CONTAINER", "running") == "absent":
        raise SystemExit(1)
    if "--format" not in args:
        print("{}")
        raise SystemExit(0)
    template = args[args.index("--format") + 1]
    values = {
        "{{.State.Status}}": env("FAKE_CONTAINER", "running"),
        "{{.Config.Image}}": env(
            "FAKE_IMAGE",
            "lyl472324464/robot:aloha-2.0",
        ),
        "{{.HostConfig.Memory}}": env(
            "FAKE_MEMORY",
            "51539607552",
        ),
        "{{.HostConfig.NetworkMode}}": env(
            "FAKE_NETWORK",
            "host",
        ),
        "{{.HostConfig.Privileged}}": env(
            "FAKE_PRIVILEGED",
            "true",
        ),
        "{{.HostConfig.Runtime}}": env(
            "FAKE_RUNTIME",
            "nvidia",
        ),
    }
    if template in values:
        print(values[template])
    elif ".Config.Env" in template:
        print(
            "NVIDIA_VISIBLE_DEVICES="
            + env("FAKE_VISIBLE_DEVICES", "all")
        )
        print(
            "NVIDIA_DRIVER_CAPABILITIES="
            + env(
                "FAKE_DRIVER_CAPABILITIES",
                "compute,utility,video",
            )
        )
    elif ".Mounts" in template:
        repo = env("FAKE_REPO", "/home/eii/aloha-2.0")
        print(f"{repo}|/root/interbotix_ws/src/aloha")
        print(env("FAKE_DEV_SOURCE", "/dev") + "|/dev")
    raise SystemExit(0)

if command == "run":
    print("fake-container-id")
    raise SystemExit(0)

if command == "exec":
    if "record_episodes_copy.py" in joined and "pgrep" not in joined:
        raise SystemExit(int(env("FAKE_RECORDER_EXIT", "0")))
    if "pgrep" in joined and "ecord_episodes_copy.py" in joined:
        recorder = env("FAKE_RECORDER")
        if recorder:
            print(recorder)
            raise SystemExit(0)
        raise SystemExit(1)
    if "pgrep" in joined and "loha_bringup.launch.py" in joined:
        count = int(env("FAKE_BRINGUP_COUNT", "1"))
        for index in range(count):
            print(
                f"{100 + index} ros2 launch aloha "
                "aloha_bringup.launch.py robot:=aloha_stationary"
            )
        raise SystemExit(0 if count else 1)
    if "--classify-graph" in joined:
        print(env("FAKE_GRAPH", "complete"))
        raise SystemExit(0)
    if "check_collect_ready.py" in joined:
        raise SystemExit(int(env("FAKE_READY_EXIT", "0")))
    if "nvidia-smi" in joined or "h264_nvenc" in joined:
        raise SystemExit(int(env("FAKE_NVENC_EXIT", "0")))
    if "test -e" in joined:
        raise SystemExit(int(env("FAKE_PEDAL_EXIT", "0")))
    raise SystemExit(0)

raise SystemExit(2)
```

Make it executable:

```bash
chmod +x tests/fakes/fake_docker.py
```

- [ ] **Step 2: Write launcher behavior tests**

Create `tests/test_collect_launcher.py`:

```python
from pathlib import Path
import fcntl
import os
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "collect.sh"
FAKE_DOCKER = ROOT / "tests" / "fakes" / "fake_docker.py"


def run_launcher(tmp_path, *args, **overrides):
    tmp_path.mkdir(parents=True, exist_ok=True)
    log_path = tmp_path / "docker.log"
    env = os.environ.copy()
    env.update(
        {
            "COLLECT_DOCKER_BIN": str(FAKE_DOCKER),
            "COLLECT_TEST_ALLOW_NON_TTY": "1",
            "COLLECT_LOCK_PATH": str(tmp_path / "collect.lock"),
            "FAKE_DOCKER_LOG": str(log_path),
            "FAKE_REPO": str(ROOT),
        }
    )
    env.update({key: str(value) for key, value in overrides.items()})
    result = subprocess.run(
        ["bash", str(SCRIPT), *args],
        cwd=ROOT,
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    calls = (
        log_path.read_text(encoding="utf-8").splitlines()
        if log_path.exists()
        else []
    )
    return result, calls


def recorder_call(calls):
    return next(
        call
        for call in calls
        if "record_episodes_copy.py" in call and "pgrep" not in call
    )


def test_healthy_runtime_is_reused_with_confirmed_defaults(tmp_path):
    result, calls = run_launcher(tmp_path)

    assert result.returncode == 0, result.stderr
    assert not any(call.startswith("run ") for call in calls)
    call = recorder_call(calls)
    assert "--task_name aloha_stationary" in call
    assert "--robot aloha_stationary" in call
    assert "--start-trigger b" in call
    assert "--video-encoder nvenc" in call
    assert "--leader-hold-policy best-effort" in call
    assert "--pedal-debounce-seconds 1.0" in call


def test_absent_container_is_created_with_canonical_contract(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        FAKE_CONTAINER="absent",
    )

    assert result.returncode == 0, result.stderr
    run_call = next(call for call in calls if call.startswith("run "))
    for fragment in (
        "--name aloha2-collect",
        "--memory=48g",
        "--network=host",
        "--privileged",
        "--runtime=nvidia",
        "NVIDIA_VISIBLE_DEVICES=all",
        "NVIDIA_DRIVER_CAPABILITIES=compute,utility,video",
        "/dev:/dev",
        "lyl472324464/robot:aloha-2.0",
        "aloha_bringup.launch.py",
        "robot:=aloha_stationary",
    ):
        assert fragment in run_call


@pytest.mark.parametrize(
    "overrides,match",
    [
        ({"FAKE_CONTAINER": "exited"}, "not running"),
        ({"FAKE_IMAGE": "wrong/image:latest"}, "image"),
        ({"FAKE_RUNTIME": "runc"}, "runtime"),
        ({"FAKE_MEMORY": "0"}, "memory"),
        ({"FAKE_NETWORK": "bridge"}, "network"),
        ({"FAKE_PRIVILEGED": "false"}, "privileged"),
        ({"FAKE_REPO": "/wrong/repository"}, "mount"),
        ({"FAKE_DEV_SOURCE": "/wrong/dev"}, "/dev"),
        ({"FAKE_VISIBLE_DEVICES": "none"}, "visible_devices"),
        (
            {"FAKE_DRIVER_CAPABILITIES": "compute,utility"},
            "driver_capabilities",
        ),
    ],
)
def test_abnormal_or_incompatible_container_fails_closed(
    tmp_path,
    overrides,
    match,
):
    result, calls = run_launcher(tmp_path, **overrides)

    assert result.returncode != 0
    assert match in (result.stdout + result.stderr).lower()
    assert not any(call.startswith("run ") for call in calls)
    assert not any(" rm " in f" {call} " for call in calls)
    assert not any(" kill " in f" {call} " for call in calls)


def test_existing_recorder_blocks_all_start_actions(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        FAKE_RECORDER=(
            "412 python3 record_episodes_copy.py "
            "--task_name aloha_stationary"
        ),
    )

    assert result.returncode != 0
    assert "412" in result.stdout + result.stderr
    assert not any("check_collect_ready.py" in call for call in calls)
    assert not any(
        "record_episodes_copy.py" in call and "pgrep" not in call
        for call in calls
    )


def test_empty_graph_without_bringup_starts_one_bringup(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        FAKE_BRINGUP_COUNT="0",
        FAKE_GRAPH="empty",
    )

    assert result.returncode == 0, result.stderr
    assert any(
        call.startswith("exec -d ")
        and "aloha_bringup.launch.py" in call
        for call in calls
    )


@pytest.mark.parametrize("graph_state", ["partial", "complete"])
def test_nonempty_graph_without_owner_fails_closed(
    tmp_path,
    graph_state,
):
    result, calls = run_launcher(
        tmp_path,
        FAKE_BRINGUP_COUNT="0",
        FAKE_GRAPH=graph_state,
    )

    assert result.returncode != 0
    assert graph_state in (result.stdout + result.stderr).lower()
    assert not any(call.startswith("exec -d ") for call in calls)


def test_multiple_bringups_fail_closed(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        FAKE_BRINGUP_COUNT="2",
    )

    assert result.returncode != 0
    assert "multiple" in (result.stdout + result.stderr).lower()
    assert not any(
        "record_episodes_copy.py" in call and "pgrep" not in call
        for call in calls
    )


def test_readiness_or_nvenc_failure_never_starts_recorder(tmp_path):
    ready_result, ready_calls = run_launcher(
        tmp_path / "ready",
        FAKE_READY_EXIT="2",
    )
    nvenc_result, nvenc_calls = run_launcher(
        tmp_path / "nvenc",
        FAKE_NVENC_EXIT="1",
    )

    assert ready_result.returncode != 0
    assert nvenc_result.returncode != 0
    assert not any(
        "record_episodes_copy.py" in call and "pgrep" not in call
        for call in ready_calls + nvenc_calls
    )


def test_dry_run_is_mutation_free(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        "--dry-run",
        FAKE_CONTAINER="absent",
    )

    assert result.returncode == 0
    assert "docker run" in result.stdout
    assert not any(call.startswith("run ") for call in calls)
    assert not any(call.startswith("exec ") for call in calls)


def test_status_is_read_only_and_reports_existing_recorder(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        "--status",
        FAKE_RECORDER="412 python3 record_episodes_copy.py",
    )

    assert result.returncode == 0
    assert "recorder_count=1" in result.stdout
    assert not any(call.startswith("run ") for call in calls)
    assert not any(call.startswith("exec -d ") for call in calls)
    assert not any(
        "record_episodes_copy.py" in call and "pgrep" not in call
        for call in calls
    )


def test_conflicting_passthrough_argument_is_rejected_before_docker(
    tmp_path,
):
    result, calls = run_launcher(
        tmp_path,
        "--",
        "--video-encoder",
        "cpu",
    )

    assert result.returncode != 0
    assert "conflict" in (result.stdout + result.stderr).lower()
    assert calls == []


def test_status_and_dry_run_are_mutually_exclusive(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        "--status",
        "--dry-run",
    )

    assert result.returncode == 2
    assert "conflict" in result.stderr.lower()
    assert calls == []


def test_missing_robot_config_fails_before_docker(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        "--robot",
        "does_not_exist",
    )

    assert result.returncode == 2
    assert "does not exist" in result.stderr
    assert calls == []


def test_overrides_and_nonconflicting_passthrough_reach_recorder(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        "--task-name",
        "wipe_table",
        "--timeout",
        "45",
        "--",
        "--random-start-positions",
    )

    assert result.returncode == 0
    call = recorder_call(calls)
    assert "--task_name wipe_table" in call
    assert "--random-start-positions" in call
    readiness_call = next(
        call for call in calls
        if "check_collect_ready.py" in call
        and "--classify-graph" not in call
    )
    assert "--timeout 45" in readiness_call


def test_missing_pedal_warns_but_keeps_keyboard_collection(tmp_path):
    result, calls = run_launcher(
        tmp_path,
        FAKE_PEDAL_EXIT="1",
    )

    assert result.returncode == 0
    assert "foot pedal is absent" in result.stdout
    assert recorder_call(calls)


def test_single_instance_lock_blocks_before_docker(tmp_path):
    tmp_path.mkdir(parents=True, exist_ok=True)
    lock_path = tmp_path / "collect.lock"
    with lock_path.open("w") as lock_file:
        fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result, calls = run_launcher(tmp_path)

    assert result.returncode == 3
    assert "another collection launcher" in result.stderr
    assert calls == []


def test_recorder_exit_status_is_preserved(tmp_path):
    result, _calls = run_launcher(
        tmp_path,
        FAKE_RECORDER_EXIT="7",
    )

    assert result.returncode == 7
```

- [ ] **Step 3: Run the launcher tests and verify RED**

Run:

```bash
docker run --rm \
  --name aloha-collect-launcher-red \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests/test_collect_launcher.py
  '
```

Expected: tests fail because `scripts/collect.sh` does not exist.

### Task 4: Implement the host launcher

**Files:**

- Create: `scripts/collect.sh`
- Test: `tests/test_collect_launcher.py`

- [ ] **Step 1: Create the launcher with safe parsing and inspection**

Create `scripts/collect.sh`:

```bash
#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DOCKER_BIN="${COLLECT_DOCKER_BIN:-docker}"
LOCK_PATH="${COLLECT_LOCK_PATH:-/tmp/aloha-collect.lock}"
CONTAINER_NAME="aloha2-collect"
IMAGE="lyl472324464/robot:aloha-2.0"
MEMORY_BYTES="51539607552"
CONTAINER_REPO="/root/interbotix_ws/src/aloha"
ROBOT="aloha_stationary"
TASK_NAME="aloha_stationary"
TIMEOUT_SECONDS="120"
MODE="run"
EXTRA_RECORDER_ARGS=()
CREATED_CONTAINER=0

check() { printf '[CHECK] %s\n' "$*"; }
wait_log() { printf '[WAIT] %s\n' "$*"; }
ready_log() { printf '[READY] %s\n' "$*"; }
error() { printf '[ERROR] %s\n' "$*" >&2; }

usage() {
    cat <<'EOF'
Usage: scripts/collect.sh [OPTIONS] [-- RECORDER_ARGS...]

Options:
  --status             Read-only runtime status.
  --dry-run            Print resolved actions without changing state.
  --task-name NAME     Recorder task name (default: aloha_stationary).
  --robot CONFIG       Robot config name (default: aloha_stationary).
  --timeout SECONDS    Readiness timeout (default: 120).
  -h, --help           Show this help.
EOF
}

need_value() {
    if [[ $# -lt 2 || -z "$2" ]]; then
        error "$1 requires a value"
        exit 2
    fi
}

while (($#)); do
    case "$1" in
        --status)
            if [[ "$MODE" != "run" ]]; then
                error "--status conflicts with $MODE"
                exit 2
            fi
            MODE="status"
            shift
            ;;
        --dry-run)
            if [[ "$MODE" != "run" ]]; then
                error "--dry-run conflicts with $MODE"
                exit 2
            fi
            MODE="dry-run"
            shift
            ;;
        --task-name)
            need_value "$1" "${2:-}"
            TASK_NAME="$2"
            shift 2
            ;;
        --robot)
            need_value "$1" "${2:-}"
            ROBOT="$2"
            shift 2
            ;;
        --timeout)
            need_value "$1" "${2:-}"
            TIMEOUT_SECONDS="$2"
            shift 2
            ;;
        --)
            shift
            EXTRA_RECORDER_ARGS=("$@")
            break
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            error "unknown argument: $1"
            usage >&2
            exit 2
            ;;
    esac
done

if [[ "$MODE" == "status" && ${#EXTRA_RECORDER_ARGS[@]} -gt 0 ]]; then
    error "--status does not accept recorder arguments"
    exit 2
fi
if [[ ! "$TIMEOUT_SECONDS" =~ ^[1-9][0-9]*$ ]]; then
    error "--timeout must be a positive integer"
    exit 2
fi

for arg in "${EXTRA_RECORDER_ARGS[@]}"; do
    case "$arg" in
        -t|-r|--task_name|--task-name|--robot|--start-trigger|\
        --video-encoder|--leader-hold-policy|\
        --pedal-debounce-seconds|--task_name=*|--task-name=*|\
        --robot=*|--start-trigger=*|--video-encoder=*|\
        --leader-hold-policy=*|--pedal-debounce-seconds=*)
            error "recorder argument conflicts with launcher defaults: $arg"
            exit 2
            ;;
    esac
done

if [[ ! -f "${REPO_ROOT}/config/robot/${ROBOT}.yaml" ]]; then
    error "robot config does not exist: config/robot/${ROBOT}.yaml"
    exit 2
fi

command -v flock >/dev/null 2>&1 || {
    error "required command is unavailable: flock"
    exit 2
}
if [[ "$DOCKER_BIN" == */* ]]; then
    [[ -x "$DOCKER_BIN" ]] || {
        error "Docker command is not executable: $DOCKER_BIN"
        exit 2
    }
else
    command -v "$DOCKER_BIN" >/dev/null 2>&1 || {
        error "required command is unavailable: $DOCKER_BIN"
        exit 2
    }
fi

exec {LOCK_FD}>"$LOCK_PATH"
if ! flock -n "$LOCK_FD"; then
    error "another collection launcher owns $LOCK_PATH"
    exit 3
fi

docker_cmd() {
    "$DOCKER_BIN" "$@"
}

inspect_value() {
    local template="$1"
    docker_cmd inspect --format "$template" "$CONTAINER_NAME"
}

container_exists() {
    docker_cmd inspect "$CONTAINER_NAME" >/dev/null 2>&1
}

run_in_container() {
    docker_cmd exec "$CONTAINER_NAME" \
        bash -lc '
            source /opt/ros/humble/setup.bash
            source /root/interbotix_ws/install/setup.bash
            exec "$@"
        ' collect-env "$@"
}

process_lines() {
    local pattern="$1"
    docker_cmd exec "$CONTAINER_NAME" \
        pgrep -af "$pattern" 2>/dev/null || true
}

validate_container() {
    local status image memory network privileged runtime env_lines mounts
    status="$(inspect_value '{{.State.Status}}')"
    image="$(inspect_value '{{.Config.Image}}')"
    memory="$(inspect_value '{{.HostConfig.Memory}}')"
    network="$(inspect_value '{{.HostConfig.NetworkMode}}')"
    privileged="$(inspect_value '{{.HostConfig.Privileged}}')"
    runtime="$(inspect_value '{{.HostConfig.Runtime}}')"
    env_lines="$(inspect_value \
        '{{range .Config.Env}}{{println .}}{{end}}')"
    mounts="$(inspect_value \
        '{{range .Mounts}}{{printf "%s|%s\n" .Source .Destination}}{{end}}')"

    [[ "$status" == "running" ]] || {
        error "container is not running: status=$status"
        return 1
    }
    [[ "$image" == "$IMAGE" ]] || {
        error "container image mismatch: $image"
        return 1
    }
    [[ "$memory" == "$MEMORY_BYTES" ]] || {
        error "container memory mismatch: $memory"
        return 1
    }
    [[ "$network" == "host" ]] || {
        error "container network mismatch: $network"
        return 1
    }
    [[ "$privileged" == "true" ]] || {
        error "container privileged mismatch: $privileged"
        return 1
    }
    [[ "$runtime" == "nvidia" ]] || {
        error "container runtime mismatch: $runtime"
        return 1
    }
    grep -Fxq 'NVIDIA_VISIBLE_DEVICES=all' <<<"$env_lines" || {
        error "container NVIDIA_VISIBLE_DEVICES mismatch"
        return 1
    }
    grep -Fxq \
        'NVIDIA_DRIVER_CAPABILITIES=compute,utility,video' \
        <<<"$env_lines" || {
        error "container NVIDIA_DRIVER_CAPABILITIES mismatch"
        return 1
    }
    grep -Fxq "${REPO_ROOT}|${CONTAINER_REPO}" <<<"$mounts" || {
        error "container repository mount mismatch"
        return 1
    }
    grep -Fxq '/dev|/dev' <<<"$mounts" || {
        error "container /dev mount mismatch"
        return 1
    }
}

print_docker_run() {
    printf '%q ' docker run -d \
        --name "$CONTAINER_NAME" \
        --memory=48g \
        --network=host \
        -v /dev:/dev \
        -v "${REPO_ROOT}:${CONTAINER_REPO}" \
        --privileged \
        --runtime=nvidia \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,video \
        "$IMAGE" \
        bash -lc \
        'source /root/interbotix_ws/install/setup.bash && exec ros2 launch aloha aloha_bringup.launch.py robot:='"$ROBOT"
    printf '\n'
}

create_container() {
    check "creating canonical ${CONTAINER_NAME}"
    docker_cmd image inspect "$IMAGE" >/dev/null
    docker_cmd run -d \
        --name "$CONTAINER_NAME" \
        --memory=48g \
        --network=host \
        -v /dev:/dev \
        -v "${REPO_ROOT}:${CONTAINER_REPO}" \
        --privileged \
        --runtime=nvidia \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,video \
        "$IMAGE" \
        bash -lc \
        "source /root/interbotix_ws/install/setup.bash && \
         exec ros2 launch aloha aloha_bringup.launch.py robot:=${ROBOT}"
    CREATED_CONTAINER=1
}
```

- [ ] **Step 2: Append bringup, readiness, NVENC, and recorder execution**

Append to `scripts/collect.sh`:

```bash
docker_cmd info >/dev/null

if [[ "$MODE" == "dry-run" ]]; then
    check "dry-run; no Docker or ROS mutations will run"
    if container_exists; then
        validate_container
        printf 'reuse container %q\n' "$CONTAINER_NAME"
    else
        print_docker_run
    fi
    printf '%q ' docker exec -it "$CONTAINER_NAME" \
        python3 "${CONTAINER_REPO}/scripts/record_episodes_copy.py" \
        --task_name "$TASK_NAME" \
        --robot "$ROBOT" \
        --start-trigger b \
        --video-encoder nvenc \
        --leader-hold-policy best-effort \
        --pedal-debounce-seconds 1.0 \
        "${EXTRA_RECORDER_ARGS[@]}"
    printf '\n'
    exit 0
fi

if container_exists; then
    check "validating existing ${CONTAINER_NAME}"
    validate_container
else
    if [[ "$MODE" == "status" ]]; then
        check "container ${CONTAINER_NAME} is absent"
        exit 0
    fi
    create_container
fi

recorder_processes="$(
    process_lines 'python3 .*[r]ecord_episodes_copy.py'
)"
if [[ -n "$recorder_processes" && "$MODE" != "status" ]]; then
    error "recorder is already running:"
    printf '%s\n' "$recorder_processes" >&2
    exit 4
fi

bringup_processes="$(
    process_lines \
        'ros2 launch aloha [a]loha_bringup.launch.py'
)"
bringup_count="$(
    grep -cve '^[[:space:]]*$' <<<"$bringup_processes" || true
)"

graph_state="$(
    run_in_container \
        python3 \
        "${CONTAINER_REPO}/scripts/check_collect_ready.py" \
        --robot "$ROBOT" \
        --timeout 1 \
        --classify-graph
)"
graph_state="$(tail -n 1 <<<"$graph_state")"

if [[ "$MODE" == "status" ]]; then
    recorder_count="$(
        grep -cve '^[[:space:]]*$' <<<"$recorder_processes" || true
    )"
    check "recorder_count=${recorder_count}"
    check "bringup_count=${bringup_count} graph=${graph_state}"
    ready_log "status completed without mutations"
    exit 0
fi

if (( bringup_count > 1 )); then
    error "multiple ROS bringup processes detected"
    printf '%s\n' "$bringup_processes" >&2
    exit 5
fi

if (( bringup_count == 0 )) && (( CREATED_CONTAINER == 0 )); then
    if [[ "$graph_state" != "empty" ]]; then
        error "ROS graph is ${graph_state} without a bringup owner"
        exit 5
    fi
    check "starting ROS bringup in existing container"
    docker_cmd exec -d "$CONTAINER_NAME" \
        bash -lc "
            source /opt/ros/humble/setup.bash
            source /root/interbotix_ws/install/setup.bash
            exec ros2 launch aloha aloha_bringup.launch.py \
                robot:=${ROBOT} \
                >/tmp/aloha-bringup.log 2>&1
        "
fi

check "waiting for four arms and four cameras"
run_in_container \
    python3 \
    "${CONTAINER_REPO}/scripts/check_collect_ready.py" \
    --robot "$ROBOT" \
    --timeout "$TIMEOUT_SECONDS"

check "probing NVIDIA runtime"
run_in_container nvidia-smi >/dev/null
check "probing h264_nvenc"
run_in_container \
    ffmpeg -hide_banner -loglevel error \
    -f lavfi -i color=size=640x480:rate=50 \
    -t 1 -c:v h264_nvenc -f null - \
    >/dev/null

pedal_path="$(
    run_in_container python3 -c \
        'from aloha.local_pedal import DEFAULT_PEDAL_PATH; print(DEFAULT_PEDAL_PATH)'
)"
if ! docker_cmd exec "$CONTAINER_NAME" test -e "$pedal_path"; then
    wait_log "foot pedal is absent; keyboard b and socket remain available"
fi

if [[ "${COLLECT_TEST_ALLOW_NON_TTY:-0}" != "1" ]] \
    && { [[ ! -t 0 ]] || [[ ! -t 1 ]]; }; then
    error "interactive recorder requires a terminal"
    exit 6
fi

ready_log "launching interactive recorder"
set +e
docker_cmd exec -it "$CONTAINER_NAME" \
    bash -lc '
        source /opt/ros/humble/setup.bash
        source /root/interbotix_ws/install/setup.bash
        cd /root/interbotix_ws/src/aloha/scripts
        exec python3 record_episodes_copy.py "$@"
    ' collect-recorder \
    --task_name "$TASK_NAME" \
    --robot "$ROBOT" \
    --start-trigger b \
    --video-encoder nvenc \
    --leader-hold-policy best-effort \
    --pedal-debounce-seconds 1.0 \
    "${EXTRA_RECORDER_ARGS[@]}"
recorder_status=$?
set -e

ready_log "recorder exited; Docker and ROS remain running"
exit "$recorder_status"
```

Make the launcher executable:

```bash
chmod +x scripts/collect.sh
```

- [ ] **Step 3: Run syntax and launcher tests**

Run:

```bash
bash -n scripts/collect.sh
docker run --rm \
  --name aloha-collect-launcher-green \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider \
      tests/test_collect_launcher.py \
      tests/test_collect_ready.py
  '
```

Expected: Bash syntax passes and all launcher/readiness tests pass.

- [ ] **Step 4: Run ShellCheck only if already installed**

Run:

```bash
if command -v shellcheck >/dev/null 2>&1; then
    shellcheck scripts/collect.sh
else
    echo "SKIP: shellcheck is not installed on machine 103"
fi
```

Expected on the current host: the explicit SKIP message. Do not install
ShellCheck as part of this feature.

- [ ] **Step 5: Verify no destructive normal-path commands were introduced**

Run:

```bash
rg -n 'docker (kill|rm)|pkill|kill -9|systemctl|sudo' \
  scripts/collect.sh scripts/check_collect_ready.py
rg -n 'create_publisher|create_client|call_async' \
  scripts/check_collect_ready.py
```

Expected: neither query finds a match; each exits 1.

- [ ] **Step 6: Commit the launcher**

```bash
git add \
  scripts/collect.sh \
  tests/fakes/fake_docker.py \
  tests/test_collect_launcher.py
git commit -m "feat: add one-command collection launcher"
```

### Task 5: Make one-command collection the documented default

**Files:**

- Create: `tests/test_collect_docs.py`
- Modify: `README.md:82-125`

- [ ] **Step 1: Add a documentation contract test**

Create `tests/test_collect_docs.py`:

```python
from pathlib import Path


README = (
    Path(__file__).resolve().parents[1] / "README.md"
).read_text(encoding="utf-8")


def test_readme_recommends_one_command_collection():
    assert "./scripts/collect.sh" in README
    assert "./scripts/collect.sh --status" in README
    assert "./scripts/collect.sh --dry-run" in README
    assert "故障排查备用流程" in README


def test_readme_preserves_manual_bringup_and_recorder_commands():
    assert "ros2 launch aloha aloha_bringup.launch.py" in README
    assert "python3 record_episodes_copy.py" in README
```

- [ ] **Step 2: Run the documentation test and verify RED**

Run in a device-free container:

```bash
docker run --rm \
  --name aloha-collect-docs-red \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests/test_collect_docs.py
  '
```

Expected: the first test fails because the new launcher is not documented.

- [ ] **Step 3: Update the operation commands section**

Insert before the current manual Docker instructions in `README.md`:

````markdown
### 103 日常采集：一条命令启动

在 103 宿主机执行：

```bash
cd /home/eii/aloha-2.0
./scripts/collect.sh
```

脚本会创建或复用 `aloha2-collect`，检查 Docker/NVIDIA 配置，启动或
复用 ROS bringup，等待 4 个机械臂和 4 个相机都有实时数据，然后在当前
终端进入 `record_episodes_copy.py`。默认参数与 103 当前采集流程一致：
`--start-trigger b --video-encoder nvenc --leader-hold-policy best-effort
--pedal-debounce-seconds 1.0`。

只读查看当前状态：

```bash
./scripts/collect.sh --status
```

只预览将执行的命令：

```bash
./scripts/collect.sh --dry-run
```

传递额外 recorder 参数：

```bash
./scripts/collect.sh -- --random-start-positions
```

若脚本报告容器不匹配、ROS 部分启动或已有 recorder，它会拒绝自动清理。
先按输出诊断，不要使用 `docker kill`、`docker rm -f` 或 `kill -9`。

### 故障排查备用流程

以下手动 Docker、ROS 和 recorder 命令只用于诊断与恢复。
````

Keep the existing manual commands immediately after this new subsection.

- [ ] **Step 4: Run the docs and focused feature tests**

Run:

```bash
docker run --rm \
  --name aloha-collect-docs-green \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider \
      tests/test_collect_docs.py \
      tests/test_collect_ready.py \
      tests/test_collect_launcher.py
  '
```

Expected: all feature tests pass.

- [ ] **Step 5: Commit documentation**

```bash
git add README.md tests/test_collect_docs.py
git commit -m "docs: recommend one-command data collection"
```

### Task 6: Run device-free regression and inspect the final diff

**Files:**

- Verify all files above.

- [ ] **Step 1: Run static checks**

```bash
bash -n scripts/collect.sh
python3 -m py_compile scripts/check_collect_ready.py
git diff --check 47701a5..HEAD
```

Expected: all commands exit 0.

- [ ] **Step 2: Run the complete feature suite in a device-free container**

```bash
docker run --rm \
  --name aloha-collect-feature-final \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider \
      tests/test_collect_ready.py \
      tests/test_collect_launcher.py \
      tests/test_collect_docs.py
  '
```

Expected: all feature tests pass with zero failures.

- [ ] **Step 3: Run the complete formal test suite device-free**

```bash
docker run --rm \
  --name aloha-collect-regression-final \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/one-command-collection:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests
  '
```

Expected: zero failures under `tests/`. Existing intentional skips are
acceptable only when their printed reasons are unrelated to the launcher.
Do not run bare `pytest` from the repository root because it also collects
`scripts/h5py_test.py`, a manual utility that opens a hard-coded historical
dataset during import.

- [ ] **Step 4: Inspect scope and safety**

```bash
git status --short
git diff 47701a5..HEAD --stat
git log -5 --oneline
```

Expected: the worktree is clean; the diff since the feature worktree baseline
`47701a5` contains only the two production scripts, three test files, fake
Docker helper, README, and this plan. No robot control or recorder
implementation file changed. The earlier design commit `97c9ce3` predates a
merge already present in the baseline, so it is not a valid scope boundary.

### Task 7: Perform separately authorized machine-103 acceptance

**Files:**

- No code changes.

This task controls Docker/ROS and can move the real robot when the recorder
starts. Stop and obtain explicit user confirmation immediately before Step 3.

- [ ] **Step 1: Run read-only status**

```bash
cd /home/eii/aloha-2.0
./scripts/collect.sh --status
```

Expected: reports the current container, bringup, graph, and recorder state
without any `docker run` or `docker exec -d`.

- [ ] **Step 2: Run mutation-free dry-run**

```bash
./scripts/collect.sh --dry-run
```

Expected: prints the resolved canonical Docker and recorder commands without
creating a container or process.

- [ ] **Step 3: After explicit confirmation, run the launcher**

Before this step, verify the work area is clear, all four arms are supported,
the emergency-stop procedure is understood, and no recorder exists.

```bash
./scripts/collect.sh
```

Expected:

- creates or reuses `aloha2-collect`;
- reports graph and eight live topics ready;
- passes `nvidia-smi` and the synthetic NVENC probe;
- enters the foreground recorder;
- reaches the existing trigger-ready state with the configured `b` trigger.

- [ ] **Step 4: Verify duplicate launch is refused**

While the first launcher still owns the interactive recorder, use a second 103
terminal to run:

```bash
./scripts/collect.sh
```

Expected: exits before Docker inspection because the first launcher still owns
the single-instance lock. It does not start another recorder.

- [ ] **Step 5: Request verified sleep**

In the recorder terminal, press:

```text
s
```

Expected: the recorder discards the unpublished attempt if applicable,
independently verifies every responsive arm at sleep, exits safely, and leaves
the container and ROS running.

- [ ] **Step 6: Verify reuse without starting a second recorder**

Run:

```bash
./scripts/collect.sh --status
./scripts/collect.sh
```

Expected: status reports one healthy bringup and no recorder; the second
launcher reuses Docker and ROS, then reaches trigger-ready state. Request `s`
again before ending acceptance.

- [ ] **Step 7: Record acceptance evidence**

Capture:

```bash
git rev-parse HEAD
docker inspect --format \
  'status={{.State.Status}} image={{.Config.Image}} runtime={{.HostConfig.Runtime}}' \
  aloha2-collect
docker exec aloha2-collect pgrep -af \
  'ros2 launch aloha [a]loha_bringup.launch.py'
```

Expected: exact tested commit, running canonical image/runtime, and exactly one
bringup process.
