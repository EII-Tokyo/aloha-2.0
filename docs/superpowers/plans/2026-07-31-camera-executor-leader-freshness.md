# Camera Executor Isolation and Leader Freshness Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep camera conversion work out of the robot executor, discard stale camera frames, and stop teleoperation before a stale leader cache can generate repeated follower targets.

**Architecture:** `ImageRecorder` becomes a thread-safe latest-frame receiver using sensor-data QoS with depth 1. A new `CameraRuntime` owns a separate ROS node, `SingleThreadedExecutor`, and thread; the production recorder injects its image recorder into `RealEnv`. The existing joint-state health monitor gates current-pose rearm and synchronously checks both leaders before every 50 Hz command.

**Tech Stack:** Python 3, ROS 2 Humble `rclpy`, CvBridge, pytest, Interbotix ALOHA runtime

---

### Task 1: Make ImageRecorder a bounded latest-frame receiver

**Files:**
- Modify: `aloha/robot_utils.py`
- Modify: `tests/test_image_recorder_callback_groups.py`

- [ ] **Step 1: Replace the old depth-20 assertion with failing sensor QoS and snapshot tests**

Add imports for `numpy`, `DurabilityPolicy`, `HistoryPolicy`, and
`ReliabilityPolicy`. Update the existing subscription test to assert:

```python
qos_profiles = [call.qos for call in node.calls]
assert all(profile.depth == 1 for profile in qos_profiles)
assert all(
    profile.history is HistoryPolicy.KEEP_LAST
    for profile in qos_profiles
)
assert all(
    profile.reliability is ReliabilityPolicy.BEST_EFFORT
    for profile in qos_profiles
)
assert all(
    profile.durability is DurabilityPolicy.VOLATILE
    for profile in qos_profiles
)
```

Add a callback replacement test using a fake bridge:

```python
def test_callback_replaces_latest_frame_and_snapshot_is_stable(monkeypatch):
    monkeypatch.setattr(robot_utils.time, "sleep", lambda _seconds: None)
    node = FakeNode()
    recorder = ImageRecorder(config=camera_config("camera_high"), node=node)
    frames = [
        np.full((2, 3, 3), 1, dtype=np.uint8),
        np.full((2, 3, 3), 2, dtype=np.uint8),
    ]
    recorder.bridge = SimpleNamespace(
        imgmsg_to_cv2=lambda message, desired_encoding: frames[message.index],
    )
    callback = node.calls[0].callback
    callback(
        SimpleNamespace(
            index=0,
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=10, nanosec=100),
            ),
        )
    )
    first = recorder.get_images()
    callback(
        SimpleNamespace(
            index=1,
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=11, nanosec=200),
            ),
        )
    )
    second = recorder.get_images()

    assert np.all(first["camera_high"] == 1)
    assert np.all(second["camera_high"] == 2)
    assert recorder.camera_high_secs == 11
    assert recorder.camera_high_nsecs == 200
```

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_image_recorder_callback_groups.py \
  -k "distinct_retained or replaces_latest"
```

Expected: the subscription test fails because depth is still 20, and the new
test fails because the desired snapshot synchronization is not implemented.

- [ ] **Step 3: Implement explicit sensor QoS and locked latest snapshots**

In `aloha/robot_utils.py`, import `threading` and the QoS types, create one
profile per recorder, and protect published snapshots:

```python
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
import threading


def latest_image_qos() -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
```

In `ImageRecorder.__init__`:

```python
self._snapshot_lock = threading.Lock()
self.image_qos = latest_image_qos()
```

Pass `self.image_qos` instead of `20` to `create_subscription`. Convert outside
the lock and publish all fields under one lock:

```python
image = self.bridge.imgmsg_to_cv2(
    data,
    desired_encoding="passthrough",
)
with self._snapshot_lock:
    setattr(self, f"{cam_name}_image", image)
    setattr(self, f"{cam_name}_secs", data.header.stamp.sec)
    setattr(self, f"{cam_name}_nsecs", data.header.stamp.nanosec)
```

Build and return the `get_images()` mapping while holding the same lock.

- [ ] **Step 4: Run the complete ImageRecorder tests and verify GREEN**

Run:

```bash
python3 -m pytest -q tests/test_image_recorder_callback_groups.py
```

Expected: all tests in the file pass, including the existing two-thread
callback-group regression test.

- [ ] **Step 5: Commit the bounded image receiver**

```bash
git add aloha/robot_utils.py tests/test_image_recorder_callback_groups.py
git commit -m "fix: keep only latest camera frames"
```

### Task 2: Add a dedicated camera node and executor

**Files:**
- Create: `aloha/camera_runtime.py`
- Create: `tests/test_camera_runtime.py`

- [ ] **Step 1: Write lifecycle tests against the desired CameraRuntime API**

Use fake node, executor, and thread factories. The test doubles record
`add_node`, `spin`, `shutdown`, `join`, `remove_node`, and `destroy_node`.
Cover successful startup, idempotent close, bounded join failure, and
constructor rollback:

```python
def test_camera_runtime_owns_one_node_executor_and_thread():
    events, dependencies = fake_dependencies()
    runtime = CameraRuntime.create(
        config=camera_config(),
        context=object(),
        **dependencies,
    )

    assert runtime.image_recorder is dependencies["image_recorder_result"]
    assert events[:3] == ["create_node", "create_executor", "add_node"]
    assert dependencies["thread"].started

    runtime.close()
    runtime.close()

    assert events.count("executor_shutdown") == 1
    assert events.count("thread_join") == 1
    assert events.count("remove_node") == 1
    assert events.count("destroy_node") == 1
```

```python
def test_camera_runtime_rolls_back_when_image_recorder_creation_fails():
    events, dependencies = fake_dependencies(
        image_recorder_error=RuntimeError("camera init failed"),
    )

    with pytest.raises(RuntimeError, match="camera init failed"):
        CameraRuntime.create(
            config=camera_config(),
            context=object(),
            **dependencies,
        )

    assert "executor_shutdown" in events
    assert "remove_node" in events
    assert "destroy_node" in events
```

- [ ] **Step 2: Run the new file and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_camera_runtime.py
```

Expected: collection fails with `ModuleNotFoundError:
aloha.camera_runtime`.

- [ ] **Step 3: Implement CameraRuntime with injected factories**

Create `aloha/camera_runtime.py` with a production `create` classmethod and an
idempotent `close`:

```python
@dataclass
class CameraRuntime:
    node: object
    executor: object
    thread: threading.Thread
    image_recorder: ImageRecorder
    _closed: bool = False
    _close_lock: threading.Lock = field(
        default_factory=threading.Lock,
        repr=False,
    )

    @classmethod
    def create(
        cls,
        *,
        config,
        context,
        node_factory=None,
        executor_factory=None,
        image_recorder_factory=ImageRecorder,
        thread_factory=threading.Thread,
        logger=print,
    ):
        node_factory = node_factory or (
            lambda: Node("aloha_camera_recorder", context=context)
        )
        executor_factory = executor_factory or (
            lambda: SingleThreadedExecutor(context=context)
        )
        node = None
        executor = None
        added = False
        try:
            node = node_factory()
            executor = executor_factory()
            executor.add_node(node)
            added = True
            image_recorder = image_recorder_factory(
                config=config,
                node=node,
            )
            thread = thread_factory(
                target=executor.spin,
                name="aloha-camera-executor",
                daemon=True,
            )
            runtime = cls(node, executor, thread, image_recorder)
            thread.start()
            logger(
                "[camera-runtime] isolated executor started; "
                "QoS=BEST_EFFORT/KEEP_LAST/depth=1"
            )
            return runtime
        except BaseException:
            if executor is not None:
                executor.shutdown(timeout_sec=1.0)
                if added:
                    executor.remove_node(node)
            if node is not None:
                node.destroy_node()
            raise
```

Implement bounded, idempotent close:

```python
def close(self) -> None:
    with self._close_lock:
        if self._closed:
            return
        self._closed = True
    error = None
    try:
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=1.0)
        if self.thread.is_alive():
            error = RuntimeError("camera executor thread did not stop")
    finally:
        try:
            self.executor.remove_node(self.node)
        finally:
            self.node.destroy_node()
    if error is not None:
        raise error
```

- [ ] **Step 4: Run lifecycle and existing image tests**

Run:

```bash
python3 -m pytest -q \
  tests/test_camera_runtime.py \
  tests/test_image_recorder_callback_groups.py
```

Expected: both files pass.

- [ ] **Step 5: Commit the camera runtime**

```bash
git add aloha/camera_runtime.py tests/test_camera_runtime.py
git commit -m "feat: isolate camera subscriptions in dedicated executor"
```

### Task 3: Inject and own CameraRuntime in the production recorder

**Files:**
- Modify: `aloha/real_env.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_current_pose_recorder_integration.py`
- Modify: `tests/test_safe_stop.py`

- [ ] **Step 1: Write failing dependency-injection and lifecycle tests**

Add a focused `RealEnv` constructor test, or inspect the constructor through a
minimal fake, proving a supplied image recorder is retained rather than
creating a global-node subscription:

```python
def test_real_env_uses_injected_image_recorder(monkeypatch):
    supplied = object()
    monkeypatch.setattr(
        real_env,
        "ImageRecorder",
        lambda **_kwargs: pytest.fail("must not create shared image recorder"),
    )
    monkeypatch.setattr(
        real_env,
        "InterbotixManipulatorXS",
        lambda **_kwargs: SimpleNamespace(),
    )
    env = real_env.RealEnv(
        node=object(),
        setup_robots=False,
        config={
            "leader_arms": [
                {"name": "leader_left", "model": "wx250s"},
            ],
        },
        image_recorder=supplied,
    )
    assert env.image_recorder is supplied
```

Extend recorder runtime tests with a fake camera owner:

```python
def test_runtime_creation_injects_isolated_image_recorder(monkeypatch):
    camera = SimpleNamespace(image_recorder=object(), close=lambda: None)
    captured = {}
    node = SimpleNamespace(context=object())
    env = SimpleNamespace(
        robots={
            "leader_left": SimpleNamespace(
                core=SimpleNamespace(robot_name="leader_left"),
                arm=SimpleNamespace(
                    group_info=SimpleNamespace(joint_names=["waist"]),
                ),
                gripper=SimpleNamespace(
                    gripper_info=SimpleNamespace(joint_names=["gripper"]),
                ),
            ),
        },
    )
    health = SimpleNamespace(start=lambda: None, stop=lambda: None)
    monkeypatch.setattr(
        recorder,
        "create_interbotix_global_node",
        lambda _name: node,
    )
    monkeypatch.setattr(
        recorder.CameraRuntime,
        "create",
        lambda **_kwargs: camera,
    )
    monkeypatch.setattr(
        recorder,
        "make_real_env",
        lambda **kwargs: captured.update(kwargs) or env,
    )
    monkeypatch.setattr(recorder, "robot_startup", lambda _node: None)
    monkeypatch.setattr(
        recorder,
        "RobotHealthMonitor",
        lambda **_kwargs: health,
    )
    monkeypatch.setattr(
        recorder,
        "attach_joint_state_subscriptions",
        lambda *_args, **_kwargs: [],
    )
    monkeypatch.setattr(
        recorder,
        "publish_safety_state",
        lambda *_args, **_kwargs: None,
    )
    runtime = recorder.create_recorder_runtime(
        config={"fps": 50, "base": False},
        torque_base=False,
        continuous_roll_joints=True,
    )

    assert captured["image_recorder"] is camera.image_recorder
    assert runtime.camera_runtime is camera
```

Add rollback/finalization assertions that `camera.close()` occurs exactly once,
after verified safe recovery and before `robot_shutdown()`. Verify
`robot_shutdown()` still executes if camera close raises.

- [ ] **Step 2: Run focused tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_current_pose_recorder_integration.py \
  tests/test_safe_stop.py \
  -k "camera_runtime or injected_image"
```

Expected: tests fail because `RealEnv`, `make_real_env`, and `RecorderRuntime`
do not accept or own a camera runtime.

- [ ] **Step 3: Add RealEnv injection**

Add `image_recorder=None` to `RealEnv.__init__` and `make_real_env`. In the
constructor:

```python
self.image_recorder = (
    image_recorder
    if image_recorder is not None
    else ImageRecorder(node=node, config=config)
)
```

Forward the argument unchanged through `make_real_env`.

- [ ] **Step 4: Integrate camera lifecycle into RecorderRuntime**

Import `CameraRuntime`. Add `camera_runtime: object | None = None` to
`RecorderRuntime`. In `create_recorder_runtime`:

```python
camera_runtime = CameraRuntime.create(
    config=config,
    context=node.context,
)
env = make_real_env(
    node=node,
    image_recorder=camera_runtime.image_recorder,
    # preserve all existing arguments
)
```

Initialize `camera_runtime = None` before the `try`. In startup rollback, close
it if present before `robot_shutdown()`. In successful finalization, after safe
recovery and `runtime.health.stop()`:

```python
try:
    if runtime.camera_runtime is not None:
        runtime.camera_runtime.close()
finally:
    robot_shutdown()
```

Do not close the camera runtime in the unsafe-hold or external-recovery branch
while the recorder still owns a live ROS context.

- [ ] **Step 5: Run lifecycle regressions and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  tests/test_camera_runtime.py \
  tests/test_current_pose_recorder_integration.py \
  tests/test_safe_stop.py
```

Expected: all selected tests pass.

- [ ] **Step 6: Commit production ownership**

```bash
git add \
  aloha/real_env.py \
  scripts/record_episodes_copy.py \
  tests/test_current_pose_recorder_integration.py \
  tests/test_safe_stop.py
git commit -m "feat: own isolated camera runtime in recorder"
```

### Task 4: Add a synchronous leader freshness API and rearm gate

**Files:**
- Modify: `aloha/robot_health.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_robot_health.py`
- Modify: `tests/test_current_pose_recorder_integration.py`

- [ ] **Step 1: Write failing RobotHealthMonitor freshness tests**

Add tests for a fresh set and for stale/invalid refusal:

```python
def test_require_fresh_returns_valid_snapshots():
    _, monitor = make_monitor()
    monitor.accept("leader_left", joint_state(0.1, 0.2, 0.3))
    snapshots = monitor.require_fresh(
        {"leader_left"},
        max_age=0.10,
        phase="teleop_wait",
    )
    assert snapshots["leader_left"].message_age == 0.0
```

```python
def test_require_fresh_reports_robot_phase_and_age():
    clock, monitor = make_monitor()
    monitor.accept("leader_left", joint_state(0.1, 0.2, 0.3))
    clock.advance(0.11)
    with pytest.raises(
        RobotHealthUnavailable,
        match=r"leader_left.*teleop_wait.*0\\.110",
    ):
        monitor.require_fresh(
            {"leader_left"},
            max_age=0.10,
            phase="teleop_wait",
        )
```

- [ ] **Step 2: Run monitor tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_robot_health.py -k require_fresh
```

Expected: both tests fail because `require_fresh` is absent.

- [ ] **Step 3: Implement the synchronous freshness API**

Add to `RobotHealthMonitor`:

```python
def require_fresh(
    self,
    robot_names: Iterable[str],
    *,
    max_age: float,
    phase: str,
) -> Mapping[str, RobotHealthSnapshot]:
    names = frozenset(robot_names)
    if not names or max_age <= 0:
        raise ValueError("freshness check requires names and positive max_age")
    snapshots = {name: self.snapshot(name) for name in names}
    for name in sorted(snapshots):
        snapshot = snapshots[name]
        if not snapshot.valid or snapshot.message_age > max_age:
            raise RobotHealthUnavailable(
                f"{name} failed health check during {phase}: "
                f"{snapshot.reason or 'joint_state_stale'} "
                f"(message age={snapshot.message_age:.3f}s)"
            )
    return snapshots
```

- [ ] **Step 4: Write a failing current-pose rearm gate test**

Update `prepare_episode_start` tests so the second episode must call a health
gate for all initialized robots before `rearm`:

```python
def test_current_pose_rearm_requires_post_pause_joint_states(monkeypatch):
    recorder = load_recorder()
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=SimpleNamespace(
            robots={
                name: object()
                for name in (
                    "leader_left",
                    "leader_right",
                    "follower_left",
                    "follower_right",
                )
            }
        ),
        health=object(),
        health_subscriptions=[],
        home_initialized=True,
    )
    calls = []
    monkeypatch.setattr(
        recorder,
        "_wait_for_health_gate",
        lambda _health, names, **kwargs: calls.append(
            ("fresh", frozenset(names), kwargs["phase"])
        ),
    )

    assert recorder.prepare_episode_start(
        runtime,
        robots=runtime.env.robots,
        gravity_compensation=False,
        dt=0.02,
        start_arm_pose={},
        continuous_roll_joints=True,
        return_home_between_episodes=False,
        rearm=lambda **_kwargs: calls.append(("rearm",)) or True,
    )
    assert calls[0] == (
        "fresh",
        frozenset(runtime.env.robots),
        "current_pose_rearm",
    )
    assert calls[1] == ("rearm",)
```

- [ ] **Step 5: Run the rearm test and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_current_pose_recorder_integration.py \
  -k current_pose_rearm_requires_post_pause
```

Expected: `rearm` occurs without the expected freshness call.

- [ ] **Step 6: Gate current-pose rearm with post-entry samples**

Add `_TELEOP_LEADER_MAX_AGE_SECONDS = 0.10`. Before `prepare_episode_start`
calls `rearm`, invoke:

```python
_wait_for_health_gate(
    runtime.health,
    set(robots),
    phase="current_pose_rearm",
    max_age=_TELEOP_LEADER_MAX_AGE_SECONDS,
    stop_requested=lambda: (
        STOP_NO_SAVE_EVENT.is_set() or STOP_AND_SAVE_EVENT.is_set()
    ),
)
```

This reuses `wait_for_fresh`, which already requires consecutive samples whose
sequence numbers advance after gate entry.

- [ ] **Step 7: Run monitor and rearm tests and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  tests/test_robot_health.py \
  tests/test_current_pose_recorder_integration.py
```

Expected: both files pass.

- [ ] **Step 8: Commit the freshness primitive and rearm gate**

```bash
git add \
  aloha/robot_health.py \
  scripts/record_episodes_copy.py \
  tests/test_robot_health.py \
  tests/test_current_pose_recorder_integration.py
git commit -m "fix: require fresh joint states before rearm"
```

### Task 5: Guard every teleoperation command against stale leaders

**Files:**
- Modify: `aloha/episode_attempt.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_episode_attempt.py`
- Modify: `tests/test_current_pose_recorder_integration.py`

- [ ] **Step 1: Extract one testable guarded teleoperation iteration**

First write tests for a desired helper in `aloha/episode_attempt.py`:

```python
def test_guarded_teleop_step_checks_health_before_action_and_command():
    calls = []
    action = object()
    result = guarded_teleop_step(
        health_check=lambda: calls.append("health"),
        read_action=lambda: calls.append("action") or action,
        command=lambda value: calls.append(("command", value)) or "ts",
    )
    assert calls == ["health", "action", ("command", action)]
    assert result == (action, "ts")
```

```python
def test_guarded_teleop_step_never_commands_after_stale_health():
    def stale():
        raise RobotHealthUnavailable("leader_left stale")

    with pytest.raises(RobotHealthUnavailable):
        guarded_teleop_step(
            health_check=stale,
            read_action=lambda: pytest.fail("must not read stale cache"),
            command=lambda _action: pytest.fail("must not command follower"),
        )
```

- [ ] **Step 2: Run the helper tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_episode_attempt.py -k guarded_teleop
```

Expected: import or attribute failure because the helper is absent.

- [ ] **Step 3: Implement the minimal ordered helper**

Add:

```python
def guarded_teleop_step(*, health_check, read_action, command):
    health_check()
    action = read_action()
    return action, command(action)
```

- [ ] **Step 4: Add failing recorder wiring tests**

Test a new recorder helper `_require_fresh_leaders(runtime, phase)` using fake
snapshots, and use source/behavior tests to prove both the pre-recording wait
and active collection call `guarded_teleop_step` before `env.step`.

The leader set must be derived from initialized interfaces:

```python
leaders = {
    name
    for name in runtime.env.robots
    if name.startswith("leader_")
}
runtime.health.require_fresh(
    leaders,
    max_age=recorder._TELEOP_LEADER_MAX_AGE_SECONDS,
    phase=phase,
)
```

Assert the phase names are `teleop_wait` and `episode_collection`.

- [ ] **Step 5: Run recorder wiring tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_episode_attempt.py \
  tests/test_current_pose_recorder_integration.py \
  -k "guarded_teleop or fresh_leader"
```

Expected: the helper tests pass after Step 3, but recorder wiring tests fail
because the loops still call `get_action` and `env.step` directly.

- [ ] **Step 6: Wire the guarded step into both 50 Hz loops**

In `wait_for_attempt_start`:

```python
action, _ = guarded_teleop_step(
    health_check=lambda: _require_fresh_leaders(
        runtime,
        phase="teleop_wait",
    ),
    read_action=lambda: get_action(
        env.robots,
        joint_unwrapper=joint_unwrapper,
        use_continuous_joints=continuous_roll_joints,
    ),
    command=lambda value: env.step(value, get_obs=False),
)
```

In `collect_attempt`:

```python
action, ts = guarded_teleop_step(
    health_check=lambda: _require_fresh_leaders(
        runtime,
        phase="episode_collection",
    ),
    read_action=lambda: get_action(
        env.robots,
        joint_unwrapper=joint_unwrapper,
        use_continuous_joints=continuous_roll_joints,
    ),
    command=env.step,
)
```

Preserve all timing measurements, trigger bookkeeping, spooling, and stop-event
ordering around these calls.

- [ ] **Step 7: Run focused teleoperation and recorder tests**

Run:

```bash
python3 -m pytest -q \
  tests/test_episode_attempt.py \
  tests/test_robot_health.py \
  tests/test_current_pose_recorder_integration.py \
  tests/test_safe_stop.py
```

Expected: all selected tests pass.

- [ ] **Step 8: Commit per-command freshness protection**

```bash
git add \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py \
  tests/test_episode_attempt.py \
  tests/test_current_pose_recorder_integration.py
git commit -m "fix: stop teleop on stale leader state"
```

### Task 6: Full verification, review, deployment, and physical acceptance

**Files:**
- Modify only if verification or review identifies a defect.

- [ ] **Step 1: Run syntax and whitespace verification**

Run:

```bash
python3 -m compileall -q aloha scripts tests
git diff --check
```

Expected: both commands exit 0 with no errors.

- [ ] **Step 2: Run the complete ROS container test suite from the isolated branch**

Make the isolated clone available to a non-hardware test container or use the
existing project container only after confirming its bind mount. Source ROS and
Interbotix, then run:

```bash
python3 -m pytest -q -p no:cacheprovider tests
```

Expected: zero failures. Record the exact pass count and any pre-existing
warnings.

- [ ] **Step 3: Review the complete branch diff**

Run:

```bash
git status --short
git diff --check hxz...HEAD
git diff --stat hxz...HEAD
git log --oneline hxz..HEAD
```

Request code review against design commit `aee482d` and fix every Critical or
Important finding using a new RED/GREEN test cycle.

- [ ] **Step 4: Push and merge the reviewed feature branch into 103 `hxz`**

Push `fix/camera-executor-leader-freshness`, verify remote `hxz` is still at
the expected base, merge without overwriting unrelated changes, and rerun the
full suite from `/home/eii/aloha-2.0`.

- [ ] **Step 5: Ask for explicit recorder restart approval**

Report the exact commits and test output. Do not signal, stop, or restart
`aloha2-collect` or the recorder until the operator explicitly approves this
process action.

- [ ] **Step 6: Run the physical frozen-wake acceptance test**

After approval:

1. start the new recorder in the formal ROS environment;
2. record one normal short episode;
3. stop/freeze at the supported current-pose hold;
4. leave it frozen for at least five minutes;
5. start the read-only live monitor;
6. notify the operator that monitoring is ready;
7. have the operator rearm and move both leaders for about five seconds;
8. stop monitoring without stopping the recorder;
9. analyze external leader rate, action distinct-update rate, follower command
   rate, maximum repeated-target plateau, and process/thread CPU.

Accept only if:

- both external leader topics remain near 100 Hz;
- moving actions update near the 50 Hz recorder rate;
- no repeated-target plateau reaches 100 ms;
- follower motion is visually smooth;
- recorder/executor CPU does not grow with the frozen interval;
- no stale-leader refusal occurs during healthy motion.

- [ ] **Step 7: Inspect and commit any final validation-only changes**

Run the full test suite again after any adjustment, ensure `git status` contains
only intended files, and create the final commit. Do not commit datasets,
runtime logs, credentials, temporary monitor artifacts, or unrelated dirty
files.
