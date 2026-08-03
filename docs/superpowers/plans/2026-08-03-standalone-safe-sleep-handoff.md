# Standalone Safe-Sleep Handoff Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make every recorder exit hand robot recovery to a supervised fresh `sleep.py` process after data disposition and recorder ROS teardown.

**Architecture:** The continuous-session loop passes its exact `SessionOutcome` to cleanup. The recorder drains accepted saves, permanently quiesces its old ROS runtime, and remains alive only as a fail-closed supervisor for a fresh standalone recovery child. The child exclusively owns robot motion, recovery signals, final arm verification, and post-session gripper restoration.

**Tech Stack:** Python 3.10, ROS 2 Humble/rclpy, Interbotix ALOHA APIs, multiprocessing, POSIX signals/file locks, pytest, Bash, Docker.

---

## File map

- Modify `aloha/continuous_recorder.py`: pass the exact terminal outcome to cleanup.
- Modify `aloha/external_recovery.py`: supervise fresh child attempts and respawn after early exit.
- Modify `scripts/sleep.py`: own post-session gripper restoration in the standalone process.
- Modify `scripts/record_episodes_copy.py`: drain saves, quiesce old ROS, and invoke only external recovery.
- Modify `aloha/safe_stop.py`: make first-stop and recovery-retry messages unambiguous.
- Modify `tests/test_continuous_recorder.py`, `tests/test_external_recovery.py`, `tests/test_safe_sleep.py`, `tests/test_safe_stop.py`, `tests/test_current_pose_recorder_integration.py`, and `tests/test_command_coordinator.py`.
- Reuse `SaveWorker.drain()`; modify `aloha/async_save_worker.py` only if a failing test demonstrates a missing guarantee.

### Task 1: Pass the exact session outcome to cleanup

**Files:**
- Modify: `aloha/continuous_recorder.py:162-214`
- Modify: `tests/test_continuous_recorder.py:330-590`

- [ ] **Step 1: Write failing cleanup-contract tests**

Change successful cleanup assertions to expect the exact `SessionOutcome`, including `EXIT_SAVE_WITHOUT_SLEEP`. Add:

```python
def test_loop_exception_cleans_up_with_failure_outcome():
    calls = []
    runtime = object()

    def fail_capture(_runtime, _index):
        raise RuntimeError("capture broke")

    with pytest.raises(RuntimeError, match="capture broke"):
        run_continuous_session(
            create_runtime=lambda: runtime,
            capture_episode=fail_capture,
            next_index=lambda index: index + 1,
            initial_index=0,
            final_cleanup=lambda seen, outcome: calls.append((seen, outcome)),
        )

    assert calls == [(runtime, SessionOutcome.EXIT_FAILURE_AND_SLEEP)]
```

- [ ] **Step 2: Run the test and verify it fails**

Run: `python3 -m pytest tests/test_continuous_recorder.py -q`

Expected: cleanup receives a Boolean instead of `SessionOutcome`.

- [ ] **Step 3: Implement the exact-outcome contract**

Change the annotation to `Callable[[RuntimeT, SessionOutcome], Any]` and replace `sleep_required` with:

```python
cleanup_outcome = SessionOutcome.EXIT_FAILURE_AND_SLEEP
active_session_failure = False
try:
    while True:
        outcome = capture_episode(runtime, index)
        if not isinstance(outcome, SessionOutcome):
            raise TypeError(
                "capture_episode returned invalid outcome "
                f"{outcome!r} of type {type(outcome).__name__}; "
                "expected SessionOutcome"
            )
        if outcome is not SessionOutcome.CONTINUE_NEXT_EPISODE:
            cleanup_outcome = outcome
            return outcome
        index = next_index(index)
except BaseException:
    active_session_failure = True
    raise
finally:
    try:
        final_cleanup(runtime, cleanup_outcome)
    except BaseException as exc:
        if not active_session_failure:
            raise
        _best_effort_log(logger, f"Final cleanup failed after session error: {exc!r}")
```

- [ ] **Step 4: Run `tests/test_continuous_recorder.py` and verify all tests pass**

Run: `python3 -m pytest tests/test_continuous_recorder.py -q`

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add aloha/continuous_recorder.py tests/test_continuous_recorder.py
git commit -m "refactor: pass recorder outcome to final cleanup"
```

### Task 2: Supervise fresh external recovery attempts

**Files:**
- Modify: `aloha/external_recovery.py:1-175`
- Modify: `tests/test_external_recovery.py:1-180`

- [ ] **Step 1: Write failing supervision tests**

Keep the existing `UNSAFE_HOLD` forwarding test. Import
`RobotSleepResult`, `SafeSleepReport`, and `SleepStatus` from
`aloha.safe_sleep`, then add a first-success test and this respawn test:

```python
def test_supervisor_waits_then_uses_new_id_after_child_exit():
    ids = iter(["attempt-1", "attempt-2"])
    prepared = []
    waits = []
    attempts = []
    report = SafeSleepReport(results={
        "leader_left": RobotSleepResult(
            robot_name="leader_left",
            status=SleepStatus.SLEPT_VERIFIED,
            max_error_rad=0.0,
            reason="verified",
            phase="complete",
            torque_off_verified=True,
        ),
    })

    def run_attempt(**kwargs):
        attempts.append(kwargs["recovery_id"])
        if len(attempts) == 1:
            raise ExternalRecoveryError("child exited")
        return report

    result = supervise_external_recovery(
        robot_name="aloha_stationary",
        gravity_compensation_active=False,
        sleep_script=Path("/repo/scripts/sleep.py"),
        retry_requested=lambda _timeout: False,
        recovery_id_factory=lambda: next(ids),
        prepare_attempt=prepared.append,
        wait_for_restart=lambda rid, exc: waits.append((rid, str(exc))),
        run_attempt=run_attempt,
    )

    assert result is report
    assert attempts == ["attempt-1", "attempt-2"]
    assert prepared == attempts
    assert waits == [("attempt-1", "child exited")]
```

- [ ] **Step 2: Run the tests and verify import failure**

Run: `python3 -m pytest tests/test_external_recovery.py -q`

Expected: `supervise_external_recovery` is missing.

- [ ] **Step 3: Implement the supervision loop**

Add a named `_new_recovery_id()` returning `uuid.uuid4().hex`, then:

```python
def supervise_external_recovery(
    *,
    robot_name: str,
    gravity_compensation_active: bool,
    sleep_script: Path,
    retry_requested: Callable[[float], bool],
    prepare_attempt: Callable[[str], None],
    wait_for_restart: Callable[[str, ExternalRecoveryError], None],
    recovery_id_factory: Callable[[], str] = _new_recovery_id,
    run_attempt: Callable[..., SafeSleepReport] = run_external_recovery,
    logger: Callable[[str], None] = print,
) -> SafeSleepReport:
    while True:
        recovery_id = recovery_id_factory()
        prepare_attempt(recovery_id)
        try:
            return run_attempt(
                robot_name=robot_name,
                recovery_id=recovery_id,
                gravity_compensation_active=gravity_compensation_active,
                sleep_script=sleep_script,
                retry_requested=retry_requested,
            )
        except ExternalRecoveryError as exc:
            logger(
                "[UNSAFE_HOLD] 独立 safe-sleep 提前退出: "
                f"{exc}。恢复反馈后按 s 启动全新恢复进程。"
            )
            wait_for_restart(recovery_id, exc)
```

- [ ] **Step 4: Run the focused tests**

Run: `python3 -m pytest tests/test_external_recovery.py -q`

Expected: PASS, including identity mismatch and one-`SIGUSR1` tests.

- [ ] **Step 5: Commit**

```bash
git add aloha/external_recovery.py tests/test_external_recovery.py
git commit -m "feat: supervise fresh safe-sleep processes"
```

### Task 3: Make standalone sleep own gripper restoration

**Files:**
- Modify: `scripts/sleep.py:1-360`
- Modify: `tests/test_safe_sleep.py:990-1040`

- [ ] **Step 1: Write the failing ordering test**

Extend `test_manual_sleep_uses_isolated_recovery_and_fails_closed`:

```python
source = SLEEP_SCRIPT.read_text(encoding="utf-8")
restore_idle = source.index("restore_gripper_idle_modes(")
safe_publish = source.index('publish_state("SAFE_TO_STOP"')
shutdown = source.index("robot_shutdown(node)", safe_publish)
assert restore_idle < safe_publish < shutdown
```

- [ ] **Step 2: Run the test and verify it fails**

Run: `python3 -m pytest tests/test_safe_sleep.py::test_manual_sleep_uses_isolated_recovery_and_fails_closed -q`

Expected: `restore_gripper_idle_modes` is absent.

- [ ] **Step 3: Restore gripper modes from the child with bounded services**

Import `restore_gripper_idle_modes` and, after a safe arm report but before `SAFE_TO_STOP`, call:

```python
def configure_follower_gripper(robot_name, robot):
    profile_type, velocity, acceleration = {
        "follower_left": ("velocity", 50, 10),
        "follower_right": ("velocity", 0, 0),
    }[robot_name]
    set_operating_modes_with_timeout(
        robot,
        "single",
        "gripper",
        "current_based_position",
        timeout_sec=SERVICE_TIMEOUT_SECONDS,
        profile_type=profile_type,
        profile_velocity=velocity,
        profile_acceleration=acceleration,
    )

restore_gripper_idle_modes(
    robots,
    configure_follower_gripper=configure_follower_gripper,
    torque_enable=lambda robot, command_type, name, enabled: (
        torque_enable_with_timeout(
            robot, command_type, name, enabled,
            timeout_sec=SERVICE_TIMEOUT_SECONDS,
        )
    ),
    logger=logger,
)
```

Restoration stays best-effort; arm sleep and arm torque-off remain authoritative.

- [ ] **Step 4: Run safe-sleep and gripper tests**

Run: `python3 -m pytest tests/test_safe_sleep.py tests/test_gripper_control.py -q`

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add scripts/sleep.py tests/test_safe_sleep.py
git commit -m "fix: restore gripper idle modes in standalone sleep"
```

### Task 4: Replace recorder in-process sleep with external-only finalization

**Files:**
- Modify: `scripts/record_episodes_copy.py:1406-1435, 1750-2005`
- Modify: `tests/test_safe_stop.py:460-790`
- Modify: `tests/test_current_pose_recorder_integration.py:370-620`

- [ ] **Step 1: Write failing finalizer-order tests**

Use injected dependencies:

```python
def test_finalizer_drains_then_quiesces_then_runs_external_recovery(monkeypatch):
    recorder = load_recorder()
    calls = []
    runtime = fake_finalizer_runtime()
    worker = SimpleNamespace(drain=lambda: calls.append("save_drain"))
    monkeypatch.setattr(
        recorder,
        "_quiesce_recorder_runtime",
        lambda seen: calls.append(("quiesce", seen)),
    )
    report = sleep_report(safe=True)

    result = recorder.finalize_recorder_runtime(
        runtime,
        outcome=SessionOutcome.EXIT_SAVE_AND_SLEEP,
        save_worker=worker,
        robot_name="aloha_stationary",
        supervise_recovery=lambda **_kwargs: calls.append(
            "external_recovery"
        ) or report,
    )

    assert result is report
    assert calls == ["save_drain", ("quiesce", runtime), "external_recovery"]
```

Also test: drain error is raised only after safe recovery; camera-close error does not skip health stop, ROS shutdown, or recovery; `EXIT_SAVE_WITHOUT_SLEEP` still recovers; finalizer has no `recover(runtime=runtime)`.

- [ ] **Step 2: Run the focused tests and verify they fail**

Run:

```bash
python3 -m pytest tests/test_safe_stop.py tests/test_current_pose_recorder_integration.py -q
```

Expected: signature and in-process recovery assertions fail.

- [ ] **Step 3: Implement idempotent ROS teardown**

Add:

```python
class RecorderRuntimeShutdownError(RuntimeError):
    pass

def _quiesce_recorder_runtime(runtime: RecorderRuntime) -> None:
    errors = []
    actions = []
    if runtime.camera_runtime is not None:
        actions.append(("camera", runtime.camera_runtime.close))
    actions.extend([
        ("health", runtime.health.stop),
        ("ros", lambda: robot_shutdown(runtime.node)),
    ])
    for label, action in actions:
        try:
            action()
        except BaseException as exc:
            errors.append(f"{label}: {type(exc).__name__}: {exc}")
    runtime.health_subscriptions.clear()
    runtime.camera_runtime = None
    if errors:
        raise RecorderRuntimeShutdownError("; ".join(errors))
```

Do not restore gripper modes or issue any motor command here.

- [ ] **Step 4: Implement lease-backed handoff callbacks**

Inside the finalizer, `publish_attempt_ready(recovery_id)` must acquire a short recorder lease with that ID, publish `EXTERNAL_RECOVERY_REQUIRED` with `context_ok=False`, and release before child launch. `wait_for_restart(recovery_id, error)` must acquire the recorder lease, publish `UNSAFE_HOLD`, block on `_SAFE_STOP_CONTROLLER.wait_for_safety_retry(timeout=1.0)`, and release before respawn.

Use this concrete identity construction in both callbacks:

```python
identity = RecoveryIdentity(
    recovery_id=lease.metadata.recovery_id,
    owner_pid=lease.metadata.owner_pid,
    source=lease.metadata.source,
)
```

- [ ] **Step 5: Implement the external-only control flow**

The finalizer must execute:

```python
_SAFE_STOP_CONTROLLER.begin_cleanup()
deferred_errors = []
try:
    save_worker.drain()
except BaseException as exc:
    deferred_errors.append(exc)
try:
    _quiesce_recorder_runtime(runtime)
except BaseException as exc:
    deferred_errors.append(exc)

_SAFE_STOP_CONTROLLER.enter_unsafe_hold()
try:
    report = supervise_recovery(
        robot_name=robot_name,
        gravity_compensation_active=gravity_compensation_active,
        sleep_script=Path(__file__).with_name("sleep.py"),
        retry_requested=_SAFE_STOP_CONTROLLER.wait_for_safety_retry,
        prepare_attempt=publish_attempt_ready,
        wait_for_restart=wait_for_restart,
    )
finally:
    _SAFE_STOP_CONTROLLER.leave_unsafe_hold()

if deferred_errors:
    raise deferred_errors[0]
return report
```

Remove `_recover_runtime_to_sleep`, `_hold_unsafe_runtime`, recorder-only safe-sleep motion imports, and `_restore_post_session_gripper_idle_modes` after references disappear.

- [ ] **Step 6: Run focused finalizer tests**

Run:

```bash
python3 -m pytest \
  tests/test_external_recovery.py \
  tests/test_safe_stop.py \
  tests/test_current_pose_recorder_integration.py \
  tests/test_async_save_worker.py -q
```

Expected: PASS; no recorder finalizer test observes arm motion.

- [ ] **Step 7: Commit**

```bash
git add scripts/record_episodes_copy.py tests/test_safe_stop.py tests/test_current_pose_recorder_integration.py
git commit -m "fix: hand recorder shutdown to standalone sleep"
```

### Task 5: Wire main and operator messages

**Files:**
- Modify: `scripts/record_episodes_copy.py:780-830, 2880-2980`
- Modify: `aloha/safe_stop.py:135-235`
- Modify: `tests/test_safe_stop.py`
- Modify: `tests/test_command_coordinator.py`

- [ ] **Step 1: Write failing main-wiring and message tests**

Require main to contain `outcome=outcome` and `save_worker=save_worker`, and require two distinct messages: first stop says the unfinished episode will be discarded; unsafe retry says the child will be retried or replaced. Add a source assertion that recorder signal registration has no `SIGUSR1`.

- [ ] **Step 2: Run focused tests and verify they fail**

Run: `python3 -m pytest tests/test_safe_stop.py tests/test_command_coordinator.py -q`

Expected: old `sleep_required` wiring and old messages fail assertions.

- [ ] **Step 3: Wire the finalizer**

```python
final_cleanup=lambda runtime, outcome: finalize_recorder_runtime(
    runtime,
    outcome=outcome,
    save_worker=save_worker,
    robot_name=robot_base,
    gravity_compensation_active=gravity_compensation,
)
```

Keep `save_worker.shutdown(...)` in outer `finally` only for process closure; the finalizer owns the pre-recovery `drain()`.

- [ ] **Step 4: Make messages authoritative**

First `s`:

```python
self._logger(
    "\n[s] 已收到：停止采集并丢弃当前未完成 episode；"
    "随后启动独立 safe-sleep。"
)
```

Recovery `s`:

```python
self._logger(
    "\n[s] UNSAFE_HOLD 显式重试已请求；"
    "将重试当前独立进程或启动全新 safe-sleep。"
)
```

Do not register `SIGUSR1` in recorder code. Preserve the existing non-TTY
fail-closed behavior: `collect.sh` refuses an interactive launch without a
terminal, while `run_keyboard_listener` explicitly logs that hotkeys are
disabled when invoked with non-TTY stdin. No disabled-input path may instruct
the operator to press `s`.

- [ ] **Step 5: Run interaction tests**

Run:

```bash
python3 -m pytest \
  tests/test_safe_stop.py \
  tests/test_command_coordinator.py \
  tests/test_discard_retry_integration.py \
  tests/test_keyboard_listener.py \
  tests/test_collect_launcher.py \
  tests/test_continuous_recorder.py -q
```

Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add scripts/record_episodes_copy.py aloha/safe_stop.py tests/test_safe_stop.py tests/test_command_coordinator.py
git commit -m "feat: supervise standalone sleep from recorder"
```

### Task 6: Full verification and staged machine-103 validation

**Files:**
- Verify all files above, `scripts/collect.sh`, and `/tmp/aloha_recorder_safety.json`.

- [ ] **Step 1: Run static checks**

```bash
git diff --check db5adb0..HEAD
bash -n scripts/collect.sh
python3 -m py_compile aloha/continuous_recorder.py aloha/external_recovery.py aloha/safe_stop.py scripts/record_episodes_copy.py scripts/sleep.py
```

Expected: exit 0.

- [ ] **Step 2: Run the complete suite**

Run: `python3 -m pytest -q`

Expected: all tests pass; only pre-existing warnings may remain.

- [ ] **Step 3: Inspect scope and history**

```bash
git status --short
git diff --stat db5adb0..HEAD
git log --oneline db5adb0..HEAD
```

Expected: only planned files, no untracked files, focused commits.

- [ ] **Step 4: Run no-motion launcher checks**

```bash
./scripts/collect.sh --status
./scripts/collect.sh --dry-run
```

Expected: zero recorder processes before launch, one bringup owner, correct dry-run command.

- [ ] **Step 5: Stop for explicit real-robot authorization**

Report automated evidence. Ask the physically present operator for explicit permission before starting collection or moving any arm.

- [ ] **Step 6: Validate a short `s` discard session**

After authorization, record briefly and press `s`. Verify ordered acknowledgements, recorder ROS teardown, fresh child PID/recovery ID, four `slept_verified` results, `torque_off_verified=true`, and `SAFE_TO_STOP`. Verify no new complete episode and no incomplete artifact for the discarded attempt.

- [ ] **Step 7: Stop for separate `m` authorization**

Report the discard result and separately request permission for save-and-sleep validation.

- [ ] **Step 8: Validate a short `m` save session**

After authorization, verify the episode is fully published before child launch, then verify all four sleep and torque-off results.

- [ ] **Step 9: Verify final state**

```bash
./scripts/collect.sh --status
flock -n /tmp/aloha-collect.lock -c true
docker exec aloha2-collect flock -n /tmp/aloha-safe-sleep.lock -c true
docker exec aloha2-collect python3 -c '
import json
d=json.load(open("/tmp/aloha_recorder_safety.json"))
assert d["state"] == "SAFE_TO_STOP"
assert d["source"] == "standalone"
assert d["safe_to_stop"] is True
assert len(d["robots"]) == 4
assert all(v["status"] == "slept_verified" for v in d["robots"].values())
assert all(v["torque_off_verified"] is True for v in d["robots"].values())
'
```

Expected: zero recorder/save/sleep processes, free locks, zero incomplete artifacts, and four standalone-owned verified results.

- [ ] **Step 10: Finish cleanly**

If validation required an in-scope correction, rerun Steps 1-3 and commit exact paths with `git commit -m "test: verify standalone safe-sleep handoff"`. Otherwise, do not create an empty commit; report the clean commit range and separate verified, unverified, failed, and skipped checks.
