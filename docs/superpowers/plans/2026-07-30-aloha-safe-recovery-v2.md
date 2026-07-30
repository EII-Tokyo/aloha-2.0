# ALOHA Safe Recovery v2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make recorder shutdown and standalone sleep recover every responsive arm through a valid ROS context, verified safe pose, torque-off settle check, and owner-scoped fail-closed state.

**Architecture:** Keep normal recovery in process while the recorder's ROS context is valid, and launch one unbuffered standalone recovery process when that context is invalid. Split recovery ownership and state serialization into focused modules; extend the existing per-arm sleep engine with named pose validation and torque-off settle verification. Machine 103 keeps gravity compensation disabled unless an operator explicitly opts in.

**Tech Stack:** Python 3, ROS 2 Humble `rclpy`, Interbotix XS services, pytest, Bash, YAML.

---

### Task 1: Exclusive recovery ownership

**Files:**
- Create: `aloha/recovery_lease.py`
- Create: `tests/test_recovery_lease.py`

- [x] **Step 1: Write failing lease tests**

```python
def test_only_one_process_can_hold_recovery_lease(tmp_path):
    path = tmp_path / "safe-sleep.lock"
    first = RecoveryLease.acquire(
        path=path,
        source="recorder",
        robot="aloha_stationary",
        recovery_id="first",
    )
    try:
        with pytest.raises(RecoveryLeaseBusy, match="first"):
            RecoveryLease.acquire(
                path=path,
                source="standalone",
                robot="aloha_stationary",
                recovery_id="second",
            )
    finally:
        first.release()


def test_release_allows_the_next_owner(tmp_path):
    path = tmp_path / "safe-sleep.lock"
    first = RecoveryLease.acquire(
        path=path,
        source="recorder",
        robot="aloha_stationary",
        recovery_id="first",
    )
    first.release()
    second = RecoveryLease.acquire(
        path=path,
        source="standalone",
        robot="aloha_stationary",
        recovery_id="second",
    )
    assert second.metadata.recovery_id == "second"
    second.release()
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_recovery_lease.py`

Expected: collection fails because `aloha.recovery_lease` does not exist.

- [x] **Step 3: Implement the lock-backed lease**

```python
@dataclass(frozen=True)
class RecoveryLeaseMetadata:
    recovery_id: str
    owner_pid: int
    source: str
    robot: str
    started_wall_time: str


class RecoveryLease:
    @classmethod
    def acquire(cls, *, path, source, robot, recovery_id=None):
        handle = Path(path).open("a+", encoding="utf-8")
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            handle.seek(0)
            owner = handle.read().strip() or "unknown owner"
            handle.close()
            raise RecoveryLeaseBusy(owner) from exc
        metadata = RecoveryLeaseMetadata(
            recovery_id=recovery_id or uuid.uuid4().hex,
            owner_pid=os.getpid(),
            source=source,
            robot=robot,
            started_wall_time=datetime.now(timezone.utc).isoformat(),
        )
        handle.seek(0)
        handle.truncate()
        json.dump(asdict(metadata), handle, sort_keys=True)
        handle.flush()
        os.fsync(handle.fileno())
        return cls(path=Path(path), handle=handle, metadata=metadata)

    def release(self):
        if self._handle is None:
            return
        fcntl.flock(self._handle.fileno(), fcntl.LOCK_UN)
        self._handle.close()
        self._handle = None
```

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_recovery_lease.py`

Expected: both lease tests pass.

- [x] **Step 5: Commit**

```bash
git add aloha/recovery_lease.py tests/test_recovery_lease.py
git commit -m "feat: serialize safe sleep recovery ownership"
```

### Task 2: Owner-scoped schema-v2 safety state

**Files:**
- Create: `aloha/safety_state.py`
- Modify: `aloha/safe_stop.py`
- Modify: `tests/test_safe_stop.py`
- Create: `tests/test_safety_state.py`

- [x] **Step 1: Write failing schema tests**

```python
def test_schema_v2_records_owner_recovery_and_per_arm_phase(tmp_path):
    result = RobotSleepResult(
        robot_name="leader_left",
        status=SleepStatus.FAILED,
        max_error_rad=0.2,
        reason="drift",
        phase="verify_settle",
        torque_off_verified=False,
    )
    publish_safety_state(
        "UNSAFE_HOLD",
        report=SafeSleepReport({"leader_left": result}),
        path=tmp_path / "state.json",
        recovery=RecoveryIdentity(
            recovery_id="abc",
            owner_pid=123,
            source="standalone",
        ),
        context_ok=True,
        monotonic_clock=lambda: 4.5,
        wall_clock=lambda: "2026-07-30T00:00:00+00:00",
    )
    payload = read_safety_state(tmp_path / "state.json")
    assert payload["schema_version"] == 2
    assert payload["safe_to_stop"] is False
    assert payload["recovery_id"] == "abc"
    assert payload["robots"]["leader_left"]["phase"] == "verify_settle"
    assert payload["robots"]["leader_left"]["torque_off_verified"] is False


def test_safe_state_requires_every_arm_torque_off_verified(tmp_path):
    report = SafeSleepReport({"leader_left": slept("leader_left")})
    publish_safety_state(
        "SAFE_TO_STOP",
        report=report,
        path=tmp_path / "state.json",
        recovery=RecoveryIdentity("abc", 123, "recorder"),
    )
    assert read_safety_state(tmp_path / "state.json")["safe_to_stop"] is True
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_safety_state.py tests/test_safe_stop.py`

Expected: imports and new result fields fail because schema v2 is absent.

- [x] **Step 3: Implement atomic schema-v2 serialization**

```python
@dataclass(frozen=True)
class RecoveryIdentity:
    recovery_id: str
    owner_pid: int
    source: str


def build_safety_payload(state, *, report, recovery, context_ok, monotonic, wall):
    robots = {}
    if report is not None:
        robots = {
            name: {
                "status": result.status.value,
                "phase": result.phase,
                "reason": result.reason,
                "max_error_rad": result.max_error_rad,
                "torque_off_verified": result.torque_off_verified,
            }
            for name, result in sorted(report.results.items())
        }
    safe = bool(
        state == "SAFE_TO_STOP"
        and report is not None
        and report.safe_to_stop
    )
    return {
        "schema_version": 2,
        "state": state,
        "safe_to_stop": safe,
        "recovery_id": recovery.recovery_id,
        "owner_pid": recovery.owner_pid,
        "source": recovery.source,
        "context_ok": context_ok,
        "updated_wall_time": wall,
        "updated_monotonic": monotonic,
        "robots": robots,
    }
```

Keep `aloha.safe_stop.publish_safety_state` as a compatibility import from
`aloha.safety_state`, then update unsafe-hold calls to preserve the supplied
`RecoveryIdentity`.

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_safety_state.py tests/test_safe_stop.py`

Expected: schema and existing controller tests pass.

- [x] **Step 5: Commit**

```bash
git add aloha/safety_state.py aloha/safe_stop.py tests/test_safety_state.py tests/test_safe_stop.py
git commit -m "feat: publish owner scoped safety state"
```

### Task 3: Named safe poses and pre-motion limit validation

**Files:**
- Modify: `aloha/safe_sleep.py`
- Modify: `tests/test_safe_sleep.py`
- Modify: `config/robot/aloha_stationary.yaml`

- [x] **Step 1: Write failing pose-resolution tests**

```python
def test_named_pose_is_resolved_in_group_joint_order():
    group = SimpleNamespace(
        joint_names=["waist", "shoulder"],
        joint_lower_limits=[-2.0, -1.85],
        joint_upper_limits=[2.0, 1.85],
        joint_sleep_positions=[0.4, -1.0],
    )
    assert resolve_safe_sleep_target(
        "follower_left",
        group,
        {"follower_left": {"shoulder": -1.84, "waist": 0.0}},
        limit_margin_rad=0.01,
    ) == (0.0, -1.84)


@pytest.mark.parametrize(
    "configured,match",
    [
        ({"waist": 0.0}, "joint names"),
        ({"waist": 0.0, "shoulder": float("nan")}, "finite"),
        ({"waist": 0.0, "shoulder": -1.85}, "inside limits"),
    ],
)
def test_invalid_named_pose_fails_before_prepare(configured, match):
    calls = []
    report = recover_robots_to_sleep(
        robots={"follower_left": robot_with_group()},
        health=healthy("follower_left"),
        safe_sleep_positions={"follower_left": configured},
        prepare_robot=lambda *_: calls.append("prepare"),
        torque_off_robot=lambda *_: calls.append("torque_off"),
        read_positions=lambda _: [0.0, 0.0],
        home_positions=[0.0, 0.0],
    )
    assert report.results["follower_left"].status is SleepStatus.FAILED
    assert match in report.results["follower_left"].reason
    assert calls == []
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_safe_sleep.py`

Expected: `resolve_safe_sleep_target` and `safe_sleep_positions` are absent.

- [x] **Step 3: Implement exact-name and finite-limit validation**

```python
def resolve_safe_sleep_target(robot_name, group_info, configured, *, limit_margin_rad=0.01):
    names = tuple(group_info.joint_names)
    robot_pose = configured.get(robot_name)
    if robot_pose is None:
        values = tuple(float(v) for v in group_info.joint_sleep_positions)
    else:
        if set(robot_pose) != set(names):
            raise ValueError(f"{robot_name} safe pose joint names do not exactly match")
        values = tuple(float(robot_pose[name]) for name in names)
    for name, value, lower, upper in zip(
        names,
        values,
        group_info.joint_lower_limits,
        group_info.joint_upper_limits,
    ):
        if not math.isfinite(value):
            raise ValueError(f"{robot_name}.{name} target must be finite")
        if value < lower + limit_margin_rad or value > upper - limit_margin_rad:
            raise ValueError(
                f"{robot_name}.{name} target {value:.3f} must remain inside limits "
                f"[{lower:.3f}, {upper:.3f}] by {limit_margin_rad:.3f} rad"
            )
    return values
```

Add the calibrated follower targets:

```yaml
  safe_sleep_positions:
    follower_left:
      waist: 0.0
      shoulder: -1.84
      elbow: 1.59
      forearm_roll: 0.0
      wrist_angle: -1.68
      wrist_rotate: 0.0
    follower_right:
      waist: 0.0
      shoulder: -1.84
      elbow: 1.59
      forearm_roll: 0.0
      wrist_angle: -1.68
      wrist_rotate: 0.0
```

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_safe_sleep.py`

Expected: named pose, default pose, malformed pose, and limit tests pass.

- [x] **Step 5: Commit**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py config/robot/aloha_stationary.yaml
git commit -m "fix: validate calibrated safe sleep poses"
```

### Task 4: Torque-off settle verification

**Files:**
- Modify: `aloha/safe_sleep.py`
- Modify: `tests/test_safe_sleep.py`

- [x] **Step 1: Write failing torque-off tests**

```python
def test_success_requires_torque_off_and_stable_fresh_feedback():
    calls = []
    report = recover_robots_to_sleep(
        robots={"leader_left": robot_with_group(sleep=[0.2])},
        health=sequenced_health("leader_left"),
        prepare_robot=lambda *_: calls.append("prepare"),
        torque_off_robot=lambda *_: calls.append("torque_off"),
        read_positions=iter_positions([0.0], [0.1], [0.2], [0.2]),
        home_positions=[0.1],
        settle_sleep=lambda seconds: calls.append(("settle", seconds)),
        settle_seconds=0.5,
        move_guarded=lambda **_: None,
        plan_duration=lambda *_args, **_kwargs: 4.0,
    )
    result = report.results["leader_left"]
    assert result.status is SleepStatus.SLEPT_VERIFIED
    assert result.phase == "complete"
    assert result.torque_off_verified is True
    assert calls[-2:] == ["torque_off", ("settle", 0.5)]


def test_post_torque_drift_fails_closed():
    report = recover_with_positions([0.0], [0.1], [0.2], [0.35])
    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "verify_settle"
    assert result.torque_off_verified is False
    assert "drift" in result.reason
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_safe_sleep.py`

Expected: recovery reports success without calling torque-off or settle checks.

- [x] **Step 3: Implement torque-off and post-torque verification**

Extend `RobotSleepResult` with:

```python
phase: str = "unknown"
torque_off_verified: bool = False
```

After three individually validated pre-torque pose samples:

```python
torque_off_robot(robot_name, robot)
settle_sleep(settle_seconds)
for sample_index in range(3):
    health.wait_for_fresh(
        {robot_name},
        consecutive=1,
        max_age=idle_timeout,
        timeout=gate_timeout,
        stop_requested=stop_requested,
    )
    settled_positions = tuple(float(v) for v in read_positions(robot))
    settle_error = maximum_joint_error(settled_positions, target_sleep)
    if settle_error > settle_error_rad:
        return RobotSleepResult(
            robot_name,
            SleepStatus.FAILED,
            settle_error,
            f"post-torque drift at sample {sample_index + 1}/3",
            phase="verify_settle",
            torque_off_verified=False,
        )
```

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_safe_sleep.py`

Expected: all recovery tests pass and success is impossible without torque-off.

- [x] **Step 5: Commit**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py
git commit -m "fix: verify arms after torque off"
```

### Task 5: Standalone recovery with explicit ROS and gravity ownership

**Files:**
- Create: `aloha/safe_sleep_runtime.py`
- Modify: `scripts/sleep.py`
- Modify: `tests/test_safe_sleep.py`
- Create: `tests/test_sleep_cli.py`

- [x] **Step 1: Write failing CLI and initialization tests**

```python
def test_gravity_compensation_is_inactive_by_default():
    args = parse_args(["--robot", "aloha_stationary"])
    assert args.gravity_compensation_active is False


def test_inactive_gravity_never_calls_service():
    prepare = build_prepare_robot(
        gravity_compensation_active=False,
        set_gravity=lambda *_args, **_kwargs: pytest.fail("must not create client"),
        set_mode=lambda *_args, **_kwargs: None,
        set_torque=lambda *_args, **_kwargs: None,
    )
    prepare("leader_left", object())


def test_ros_context_is_initialized_without_rclpy_signal_handlers():
    calls = []
    initialize_ros_context(
        ok=lambda: False,
        init=lambda **kwargs: calls.append(kwargs),
        no_signal_handlers="NO",
    )
    assert calls == [{"signal_handler_options": "NO"}]
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_sleep_cli.py tests/test_safe_sleep.py`

Expected: parser helpers, explicit initialization, and active-gravity flag are absent.

- [x] **Step 3: Implement standalone lifecycle**

```python
def initialize_ros_context(*, ok=rclpy.ok, init=rclpy.init,
                           no_signal_handlers=SignalHandlerOptions.NO):
    if not ok():
        init(signal_handler_options=no_signal_handlers)


parser.add_argument(
    "--gravity-compensation-active",
    action="store_true",
    default=False,
)
parser.add_argument(
    "--skip-gravity-compensation",
    action="store_true",
    help=argparse.SUPPRESS,
)
parser.add_argument("--recovery-id")
```

Keep `parse_sleep_args`, `initialize_ros_context`, and
`build_prepare_robot` in `aloha/safe_sleep_runtime.py` so their policy is
tested without importing ROS or Interbotix hardware packages. Call
`initialize_ros_context()` before
`create_interbotix_global_node("aloha")`, acquire `RecoveryLease`, pass the
configured safe poses and a bounded arm-group torque-off callback, and publish
all states with a `RecoveryIdentity` built from the lease metadata. All prints
use `flush=True`, and a line-buffered tee logger mirrors bounded recovery
messages to `/tmp/aloha-safe-sleep-<recovery_id>.log`.

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_sleep_cli.py tests/test_safe_sleep.py tests/test_interbotix_service.py`

Expected: inactive gravity performs no service work and standalone lifecycle tests pass.

- [x] **Step 5: Commit**

```bash
git add scripts/sleep.py tests/test_sleep_cli.py tests/test_safe_sleep.py
git commit -m "fix: make standalone safe sleep context independent"
```

### Task 6: Recorder context gate and external fallback

**Files:**
- Create: `aloha/external_recovery.py`
- Create: `tests/test_external_recovery.py`
- Modify: `aloha/safe_stop.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_safe_stop.py`
- Modify: `tests/test_current_pose_recorder_integration.py`

- [x] **Step 1: Write failing context and child-recovery tests**

```python
def test_invalid_context_skips_in_process_recovery_and_launches_child(monkeypatch):
    calls = []
    report = finalize_recorder_runtime(
        runtime,
        sleep_required=True,
        robot_name="aloha_stationary",
        gravity_compensation_active=False,
        context_ok=lambda: False,
        recover_to_sleep=lambda **_: pytest.fail("invalid context reused"),
        external_recovery=lambda **kwargs: calls.append(kwargs) or safe_report(),
        publish_state=record_state,
    )
    assert report.safe_to_stop
    assert calls[0]["robot_name"] == "aloha_stationary"


def test_external_recovery_launches_once_unbuffered_and_matches_recovery_id():
    process = FakeProcess()
    report = run_external_recovery(
        robot_name="aloha_stationary",
        recovery_id="abc",
        gravity_compensation_active=False,
        process_factory=record_process(process),
        read_state=lambda: safe_payload(recovery_id="abc", owner_pid=process.pid),
        retry_requested=lambda timeout: False,
    )
    assert process.command[:3] == [sys.executable, "-u", str(SLEEP_SCRIPT)]
    assert report.safe_to_stop


def test_external_recovery_rejects_mismatched_recovery_id():
    process = FakeProcess()
    with pytest.raises(ExternalRecoveryError, match="recovery_id"):
        run_external_recovery(
            robot_name="aloha_stationary",
            recovery_id="abc",
            process_factory=record_process(process),
            read_state=lambda: safe_payload(recovery_id="other"),
            retry_requested=lambda timeout: False,
        )
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_safe_stop.py tests/test_current_pose_recorder_integration.py`

Expected: context gate and external recovery API do not exist.

- [x] **Step 3: Implement explicit signal ownership and fallback**

At recorder startup:

```python
initialize_ros_context(
    ok=rclpy.ok,
    init=rclpy.init,
    no_signal_handlers=SignalHandlerOptions.NO,
)
```

At finalization:

```python
with RecoveryLease.acquire(
    source="recorder",
    robot=robot_name,
) as lease:
    identity = RecoveryIdentity(
        recovery_id=lease.metadata.recovery_id,
        owner_pid=lease.metadata.owner_pid,
        source=lease.metadata.source,
    )
    if context_ok():
        report = recover(runtime=runtime, recovery=identity)
    else:
        publish_state(
            "EXTERNAL_RECOVERY_REQUIRED",
            recovery=identity,
            context_ok=False,
        )
        recovery_id = lease.metadata.recovery_id
        lease.release()
        return external_recovery(
            robot_name=robot_name,
            recovery_id=recovery_id,
            gravity_compensation_active=gravity_compensation_active,
        )
```

The child command is:

```python
[
    sys.executable,
    "-u",
    str(Path(__file__).with_name("sleep.py")),
    "--all",
    "--robot",
    robot_name,
    "--recovery-id",
    recovery_id,
]
```

Do not append `--gravity-compensation-active` for machine 103 unless the
recorder's existing `--gravity_compensation` option is true. While waiting,
forward an explicit safety retry to the child with `SIGUSR1`; never call
Interbotix APIs through the invalid parent context.

- [x] **Step 4: Verify GREEN**

Run: `python3 -m pytest -q tests/test_safe_stop.py tests/test_current_pose_recorder_integration.py`

Expected: double-interrupt source/lifecycle tests and invalid-context fallback tests pass.

- [x] **Step 5: Commit**

```bash
git add aloha/safe_stop.py scripts/record_episodes_copy.py tests/test_safe_stop.py tests/test_current_pose_recorder_integration.py
git commit -m "fix: recover through a fresh ROS context when required"
```

### Task 7: Fail-closed host stop gate and complete verification

**Files:**
- Create: `aloha/container_stop_gate.py`
- Create: `scripts/validate_safety_state.py`
- Create: `tests/test_container_stop_gate.py`
- Modify: `scripts/safe_stop_container.sh`
- Modify: `tests/test_safe_stop.py`
- Modify: `docs/superpowers/plans/2026-07-30-aloha-safe-recovery-v2.md`

- [x] **Step 1: Write failing wrapper validation tests**

```python
@pytest.mark.parametrize(
    "payload",
    [
        {"schema_version": 1, "state": "SAFE_TO_STOP"},
        schema_v2(safe_to_stop=False),
        schema_v2(recovery_id="other"),
        schema_v2(owner_pid=999999),
    ],
)
def test_stop_wrapper_rejects_unowned_or_unsafe_state(payload):
    result = run_wrapper_with_fake_docker(payload)
    assert result.returncode != 0
    assert "docker stop" not in result.stdout
```

- [x] **Step 2: Verify RED**

Run: `python3 -m pytest -q tests/test_safe_stop.py`

Expected: the current wrapper accepts state by the `state` string alone.

- [x] **Step 3: Implement schema, owner, and recovery matching**

Replace the state-only extraction with a Python validator that requires:

```python
payload["schema_version"] == 2
payload["state"] == "SAFE_TO_STOP"
payload["safe_to_stop"] is True
payload["owner_pid"] == recorder_pid
isinstance(payload["recovery_id"], str)
bool(payload["recovery_id"])
all(
    arm["status"] == "slept_verified"
    and arm["torque_off_verified"] is True
    for arm in payload["robots"].values()
)
```

When external fallback owns recovery, obtain its live PID and matching
`recovery_id` from schema v2, validate `kill -0` inside the container, and
stop only after that owner published the safe state. The wrapper records the
first non-empty schema-v2 `recovery_id` it observes and rejects any later state
whose ID changes unexpectedly.

- [x] **Step 4: Run focused verification**

Run:

```bash
python3 -m pytest -q \
  tests/test_recovery_lease.py \
  tests/test_safety_state.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py \
  tests/test_interbotix_service.py \
  tests/test_safe_stop.py \
  tests/test_current_pose_recorder_integration.py
bash -n scripts/safe_stop_container.sh
git diff --check
```

Expected: all focused tests pass, shell syntax is valid, and no whitespace errors are reported.

- [ ] **Step 5: Run the ROS-enabled regression suite**

Run in an isolated copy using the 103 container image with no serial devices:

```bash
source /opt/ros/humble/setup.bash
source /root/interbotix_ws/install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -p no:cacheprovider -q tests
```

Expected: all device-free tests pass. Hardware acceptance remains separate and
must not run while the old recorder/runtime is active.

- [x] **Step 6: Commit**

```bash
git add scripts/safe_stop_container.sh tests/test_safe_stop.py docs/superpowers/plans/2026-07-30-aloha-safe-recovery-v2.md
git commit -m "fix: require owned verified state before container stop"
```

- [x] **Step 7: Review the final diff against the design**

Run:

```bash
git diff --stat origin/hxz...HEAD
git diff --check origin/hxz...HEAD
git status --short --branch
```

Expected: only planned safety modules, scripts, tests, config, and documents
are changed; the worktree is clean after commits.
