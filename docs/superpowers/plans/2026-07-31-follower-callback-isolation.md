# Follower Callback Isolation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep 60 Hz camera conversion callbacks from starving leader joint-state callbacks and causing 0.3-0.8 second stale follower targets.

**Architecture:** Give every camera subscription its own retained `MutuallyExclusiveCallbackGroup` while leaving robot callbacks in the node default group. The existing Interbotix `MultiThreadedExecutor` can then execute robot callbacks concurrently with image conversion, while callbacks for one camera remain serialized.

**Tech Stack:** Python 3.12, ROS 2 Humble rclpy, CvBridge, pytest, Interbotix ALOHA.

---

## File map

- Modify `aloha/robot_utils.py`: create, retain, and wire one mutually-exclusive callback group and subscription per camera.
- Create `tests/test_image_recorder_callback_groups.py`: unit wiring contract and real rclpy executor starvation regression.
- Use `docs/superpowers/specs/2026-07-31-follower-callback-isolation-design.md` as the acceptance contract.

### Task 1: Reproduce callback starvation and isolate camera subscriptions

**Files:**
- Modify: `aloha/robot_utils.py:1-60`
- Create: `tests/test_image_recorder_callback_groups.py`

- [ ] **Step 1: Write the failing unit and executor regression tests**

Create `tests/test_image_recorder_callback_groups.py` with:

```python
import threading
import time
from types import SimpleNamespace

import pytest

from aloha import robot_utils
from aloha.robot_utils import ImageRecorder


def camera_config(*names):
    return {
        "cameras": {
            "common_parameters": {
                "color_image_topic_name": "{}/camera/color/image_raw",
            },
            "camera_instances": [
                {"name": name}
                for name in names
            ],
        },
    }


class FakeNode:
    def __init__(self):
        self.calls = []

    def create_subscription(
        self,
        message_type,
        topic,
        callback,
        qos,
        *,
        callback_group=None,
    ):
        subscription = SimpleNamespace(
            message_type=message_type,
            topic=topic,
            callback=callback,
            qos=qos,
            callback_group=callback_group,
        )
        self.calls.append(subscription)
        return subscription


def test_each_camera_uses_a_distinct_retained_mutually_exclusive_group(
    monkeypatch,
):
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

    monkeypatch.setattr(robot_utils.time, "sleep", lambda _seconds: None)
    node = FakeNode()

    recorder = ImageRecorder(
        config=camera_config("camera_high", "camera_low"),
        node=node,
    )

    assert [call.topic for call in node.calls] == [
        "camera_high/camera/color/image_raw",
        "camera_low/camera/color/image_raw",
    ]
    assert [call.qos for call in node.calls] == [20, 20]
    groups = [call.callback_group for call in node.calls]
    assert all(
        isinstance(group, MutuallyExclusiveCallbackGroup)
        for group in groups
    )
    assert groups[0] is not groups[1]
    assert recorder.camera_callback_groups == {
        "camera_high": groups[0],
        "camera_low": groups[1],
    }
    assert recorder.camera_subscriptions == {
        "camera_high": node.calls[0],
        "camera_low": node.calls[1],
    }


def test_blocked_camera_callback_does_not_block_default_group_robot_callback(
    monkeypatch,
):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import Empty

    monkeypatch.setattr(robot_utils.time, "sleep", lambda _seconds: None)
    context = Context()
    rclpy.init(context=context)
    node = Node("image_callback_group_regression", context=context)
    executor = MultiThreadedExecutor(num_threads=2, context=context)
    image_started = threading.Event()
    release_image = threading.Event()
    robot_seen = threading.Event()
    spin_thread = None
    try:
        recorder = ImageRecorder(
            config=camera_config("camera_probe"),
            node=node,
        )

        def blocking_image_callback(_camera_name, _message):
            image_started.set()
            assert release_image.wait(timeout=2.0)

        recorder.image_cb = blocking_image_callback
        node.create_subscription(
            Empty,
            "robot_probe",
            lambda _message: robot_seen.set(),
            10,
        )
        image_publisher = node.create_publisher(
            Image,
            "camera_probe/camera/color/image_raw",
            10,
        )
        robot_publisher = node.create_publisher(
            Empty,
            "robot_probe",
            10,
        )
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        deadline = time.monotonic() + 1.0
        while not image_started.is_set() and time.monotonic() < deadline:
            image_publisher.publish(Image())
            time.sleep(0.01)
        assert image_started.is_set()

        robot_publisher.publish(Empty())
        assert robot_seen.wait(timeout=0.5)
        assert not release_image.is_set()
    finally:
        release_image.set()
        executor.shutdown(timeout_sec=1.0)
        if spin_thread is not None:
            spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown(context=context)
```

- [ ] **Step 2: Run both tests and verify the RED state**

Run inside `aloha2-collect` from the worktree mounted path:

```bash
pytest -q tests/test_image_recorder_callback_groups.py
```

Expected: both tests fail because the existing `ImageRecorder` passes no
`callback_group`, so the unit test sees `None` and the blocked image callback
prevents the default-group robot callback from running.

- [ ] **Step 3: Implement the minimal callback-group isolation**

In `aloha/robot_utils.py`, add:

```python
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
```

Initialize retained collections after `self.bridge = CvBridge()`:

```python
self.camera_callback_groups = {}
self.camera_subscriptions = {}
```

Replace the bare camera subscription creation in the camera loop with:

```python
callback_group = MutuallyExclusiveCallbackGroup()
subscription = node.create_subscription(
    Image,
    topic,
    callback_func,
    20,
    callback_group=callback_group,
)
camera_name = str(cam_name)
self.camera_callback_groups[camera_name] = callback_group
self.camera_subscriptions[camera_name] = subscription
```

Do not change callback behavior, topic construction, QoS depth, timestamp
fields, or the readiness sleep.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run:

```bash
pytest -q tests/test_image_recorder_callback_groups.py
```

Expected: `2 passed`, with no warnings or leaked executor threads.

- [ ] **Step 5: Run adjacent robot and recorder tests**

Run:

```bash
pytest -q \
  tests/test_robot_health.py \
  tests/test_current_pose_recorder_integration.py \
  tests/test_image_recorder_callback_groups.py
```

Expected: all selected tests pass.

- [ ] **Step 6: Commit the behavior change**

```bash
git add aloha/robot_utils.py tests/test_image_recorder_callback_groups.py
git diff --cached --check
git commit -m "fix: isolate camera callbacks from robot state"
```

### Task 2: Verify the repository and review the implementation

**Files:**
- Inspect: `aloha/robot_utils.py`
- Inspect: `tests/test_image_recorder_callback_groups.py`
- Inspect: all files changed since the design commit

- [ ] **Step 1: Run the complete test suite**

Run inside the ALOHA container:

```bash
pytest -q
```

Expected: all tests pass with zero failures. Existing intentional skips are
acceptable only when their skip reasons are printed and unrelated to this
change.

- [ ] **Step 2: Inspect the complete diff**

Run:

```bash
git status --short --branch
git diff 8ca6a76..HEAD --check
git diff 8ca6a76..HEAD --stat
git diff 8ca6a76..HEAD -- aloha/robot_utils.py \
  tests/test_image_recorder_callback_groups.py
```

Confirm:

- only the planned source and test files changed after the plan commit;
- every camera gets exactly one distinct retained group;
- no robot/device settings changed;
- test cleanup releases the blocking callback and stops the executor;
- no credentials, generated data, or runtime artifacts are tracked.

- [ ] **Step 3: Perform a manual requirements review**

Check every goal in
`docs/superpowers/specs/2026-07-31-follower-callback-isolation-design.md`
against the implementation and record the result in the final handoff.
Multi-agent code review is not used because the active collaboration policy
does not permit spawning a reviewer unless the user explicitly requests
delegation.

- [ ] **Step 4: Verify commit and branch state**

Run:

```bash
git log --oneline --decorate -4
git status --porcelain
```

Expected: the implementation commit follows the plan/design commits and the
worktree is clean.

### Task 3: Integrate into `hxz` without restarting the robot

**Files:**
- Update branch: `hxz`
- Do not modify runtime processes or robot state.

- [ ] **Step 1: Verify the main checkout is still clean and unchanged**

Run:

```bash
git -C /home/eii/aloha-2.0 status --short --branch
git -C /home/eii/aloha-2.0 rev-parse HEAD
```

Expected: clean `hxz` at the plan commit.

- [ ] **Step 2: Fast-forward `hxz` to the verified implementation**

Run from the main checkout:

```bash
git merge --ff-only <implementation-branch>
```

Expected: a fast-forward only; no merge commit and no conflict.

- [ ] **Step 3: Verify final repository state**

Run:

```bash
git status --short --branch
git log --oneline --decorate -5
git show --stat --oneline HEAD
```

Expected: clean `hxz` containing the tested implementation commit.

- [ ] **Step 4: Stop before runtime restart**

Report that source integration is complete. Do not restart the active
container, recorder, ROS launch, or robot. A controlled live verification
requires separate explicit confirmation because it changes active robot
runtime state.
