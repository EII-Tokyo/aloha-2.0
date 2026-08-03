# Keyboard `s` Pose-Diagnostic Exit Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make only the recorder's keyboard `s` path complete shutdown when a robot misses the configured sleep pose, while preserving the observed pose error and keeping feedback, torque-off, and post-torque motion checks fail-closed.

**Architecture:** Freeze an explicit `allow_pose_deviation` policy in `SafeStopController` when `s` is accepted, then pass it unchanged through the recorder finalizer, external recovery supervisor, standalone sleep CLI, and safe-sleep runtime. The safe-sleep runtime may downgrade only a finite pose-tolerance mismatch to a diagnostic; every other safety failure remains blocking. Existing strict paths (`m`, `r`, Ctrl+C, SIGTERM, internal failures) keep the default `False` policy.

**Tech Stack:** Python 3.10, pytest, ROS 2 Python runtime, multiprocessing, standalone recovery subprocess, Git.

---

## Scope invariants

- Only an accepted keyboard `s` request sets `allow_pose_deviation=True`.
- `m`, `r`, Ctrl+C, SIGTERM, forced shutdown, internal failure, and direct `sleep.py` calls remain strict by default.
- A finite sleep-pose tolerance miss is recorded in `max_error_rad` and `reason`, then recovery continues to torque-off verification.
- Missing, malformed, non-finite, or stale feedback is not a pose deviation and must still fail closed.
- Torque-disable failure, torque feedback still enabled, or post-torque motion above tolerance must still produce `UNSAFE_HOLD`.
- Successful relaxed shutdown must not print that every pose was verified; it must say torque-off was verified and pose deviation was recorded.

## Task 1: Freeze the `s`-only policy in the stop controller

**Files:**

- Modify: `tests/test_safe_stop.py`
- Modify: `aloha/safe_stop.py`

- [ ] **Step 1: Write failing controller tests**

Add tests that construct a fresh `SafeStopController` and prove:

```python
assert controller.allow_pose_deviation is False
controller.request_from_s(wake_main=False)
assert controller.allow_pose_deviation is True
```

Add a parameterized strict-path test covering `request_no_save(source="m")`, termination/forced-stop entry points already exposed by the controller tests, and save requests. Assert each leaves the property false. Add a first-request-wins test: after `s` is accepted, a later signal/error request must not erase the frozen `s` policy; if a non-`s` request wins first, a later `s` must not turn it on.

- [ ] **Step 2: Run the focused test and confirm RED**

Run:

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_safe_stop.py -q
```

Expected: the new assertions fail because `allow_pose_deviation` does not exist.

- [ ] **Step 3: Implement the smallest controller change**

In `SafeStopController.__init__`, initialize a private boolean to `False` and expose a read-only property. Set it to `True` only inside the branch where the first ordinary `request_from_s()` request is accepted. Keep it unchanged for the existing unsafe-hold retry branch so pressing `s` to retry does not silently change the policy. Ensure non-`s` request paths freeze the default `False` before publishing the stop outcome.

Do not infer policy later from a mutable reason string or the final outcome enum: multiple strict paths can share the same discard-and-sleep outcome.

- [ ] **Step 4: Re-run the focused test and confirm GREEN**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_safe_stop.py -q
```

- [ ] **Step 5: Commit**

```bash
git add aloha/safe_stop.py tests/test_safe_stop.py
git commit -m "feat: record s-only pose deviation policy"
```

## Task 2: Make only a finite pose miss diagnostic in safe sleep

**Files:**

- Modify: `tests/test_safe_sleep.py`
- Modify: `aloha/safe_sleep.py`

- [ ] **Step 1: Write failing relaxed-policy tests**

Next to the existing pre-torque pose-tolerance failure test, add a test that passes `allow_pose_deviation=True`, supplies one finite pose error above tolerance, then supplies stable post-torque samples. Assert:

```python
assert result.status is SleepStatus.SLEPT_VERIFIED
assert result.torque_off_verified is True
assert result.max_error_rad == pytest.approx(original_pose_error)
assert "pose deviation accepted for s exit" in result.reason
assert torque_off_was_called
```

Add regression cases proving that relaxed mode still fails for:

- a non-finite joint sample;
- a torque-disable exception or torque feedback that remains enabled;
- excessive motion during the post-torque stability window.

Retain the existing strict test unchanged so the same finite pose miss still fails in `verify_sleep_pose` when the option is false.

- [ ] **Step 2: Run the focused tests and confirm RED**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_safe_sleep.py -q
```

Expected: the new call rejects the unknown `allow_pose_deviation` argument or still returns `FAILED` before torque-off.

- [ ] **Step 3: Implement the policy at the safety boundary**

Add `allow_pose_deviation: bool = False` to `recover_robots_to_sleep()` and `_sleep_one_robot()`, and pass it through every internal call.

At `verify_sleep_pose`, distinguish a finite tolerance miss from invalid feedback. Under strict mode, preserve the current return path exactly. Under relaxed mode, save the finite pose error and diagnostic text, continue through torque disable and post-torque settling, and return `SLEPT_VERIFIED` only after those checks succeed.

Make that distinction structural rather than parsing the error text: extend `_verify_pose_samples()` to return an explicit tolerance-exceeded indicator alongside `max_error` and the diagnostic. Invalid samples return the indicator as false.

For a successful relaxed result:

```python
reason = (
    "pose deviation accepted for s exit: "
    f"{pose_error:.3f} rad > {pose_tolerance:.3f} rad; "
    "torque-off stability verified"
)
```

Keep `max_error_rad` equal to the original pose miss so the safety JSON and operator output preserve why the arm was not at the expected sleep pose. Do not accept `NaN`, infinity, absent samples, joint-count mismatches, stale feedback, or exceptions as pose deviations.

- [ ] **Step 4: Re-run safe-sleep tests and confirm GREEN**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_safe_sleep.py -q
```

- [ ] **Step 5: Commit**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py
git commit -m "feat: treat s pose mismatch as diagnostic"
```

## Task 3: Propagate the explicit policy into the independent sleep process

**Files:**

- Modify: `tests/test_sleep_cli.py`
- Modify: `tests/test_external_recovery.py`
- Modify: `aloha/safe_sleep_runtime.py`
- Modify: `aloha/external_recovery.py`
- Modify: `scripts/sleep.py`

- [ ] **Step 1: Write failing CLI and command-construction tests**

In `tests/test_sleep_cli.py`, assert the new CLI option defaults to false and parses true only when `--allow-pose-deviation` is present. Verify `scripts/sleep.py` passes the parsed value to `recover_robots_to_sleep()`.

In `tests/test_external_recovery.py`, retain an exact strict command assertion with no new flag. Add a relaxed-policy case asserting the child command ends with `--allow-pose-deviation`. Add supervisor forwarding coverage so retries preserve the same policy.

- [ ] **Step 2: Run the focused tests and confirm RED**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_sleep_cli.py tests/test_external_recovery.py -q
```

- [ ] **Step 3: Add explicit end-to-end plumbing**

Add a boolean parameter, defaulting to false at public compatibility boundaries, through:

```text
supervise_external_recovery
  -> run_external_recovery
  -> scripts/sleep.py --allow-pose-deviation
  -> parse_sleep_args
  -> recover_robots_to_sleep
```

Append the CLI flag only when the value is true. Keep direct/manual invocations strict unless the internal flag is deliberately supplied. Do not use environment variables, global files, result-text parsing, or inflated tolerances to carry the policy.

- [ ] **Step 4: Re-run the focused tests and confirm GREEN**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_sleep_cli.py tests/test_external_recovery.py -q
```

- [ ] **Step 5: Commit**

```bash
git add aloha/safe_sleep_runtime.py aloha/external_recovery.py scripts/sleep.py \
  tests/test_sleep_cli.py tests/test_external_recovery.py
git commit -m "feat: propagate s pose policy to sleep child"
```

## Task 4: Connect recorder finalization and make the operator message truthful

**Files:**

- Modify: `tests/test_current_pose_recorder_integration.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Write failing recorder-finalizer tests**

Extend the finalizer fakes with `allow_pose_deviation`. Add tests proving:

- `EXIT_DISCARD_AND_SLEEP` plus controller policy true passes `allow_pose_deviation=True` to the external recovery supervisor;
- the same outcome with policy false passes false;
- save-and-sleep, Ctrl+C, signal, and failure paths never pass true;
- successful relaxed exit prints a message that torque-off was verified and pose deviation was recorded;
- strict success retains the existing all-arms-slept message.

- [ ] **Step 2: Run the focused test and confirm RED**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_current_pose_recorder_integration.py -q
```

- [ ] **Step 3: Pass the frozen policy during finalization**

In `finalize_recorder_runtime()`, compute the child policy from both the final outcome and the controller's frozen property:

```python
allow_pose_deviation = (
    outcome is SessionOutcome.EXIT_DISCARD_AND_SLEEP
    and _SAFE_STOP_CONTROLLER.allow_pose_deviation
)
```

Pass that value to the recovery supervisor. On success, select the final operator message from the same frozen boolean. The relaxed message must not claim that all four sleep poses were verified; it should state that four-arm torque-off was verified and any pose deviation was retained in the per-arm diagnostics/safety JSON.

- [ ] **Step 4: Re-run the integration test and confirm GREEN**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests/test_current_pose_recorder_integration.py -q
```

- [ ] **Step 5: Commit**

```bash
git add scripts/record_episodes_copy.py tests/test_current_pose_recorder_integration.py
git commit -m "feat: relax pose gate only for s shutdown"
```

## Task 5: Verify the complete change without moving hardware

**Files:**

- Verify only; no new production files expected.

- [ ] **Step 1: Confirm no live recorder or sleep child before testing**

Use bounded process inspection for `record_episodes_copy.py`, `scripts/sleep.py`, and the asynchronous save worker. Do not stop or move any robot as part of this verification.

- [ ] **Step 2: Run the complete automated suite**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest tests -q
```

Expected: every test passes; only previously documented warnings are acceptable.

- [ ] **Step 3: Run static and syntax checks**

```bash
git diff --check origin/hxz...HEAD
python3 -m py_compile \
  aloha/safe_stop.py \
  aloha/safe_sleep.py \
  aloha/safe_sleep_runtime.py \
  aloha/external_recovery.py \
  scripts/sleep.py \
  scripts/record_episodes_copy.py
bash -n scripts/collect.sh
git status --short --branch
```

- [ ] **Step 4: Inspect the final diff against the approved scope**

Confirm there is exactly one behavioral relaxation: finite sleep-pose mismatch after keyboard `s`. Confirm no tolerance values changed, no other exit source enables the flag, and all torque/feedback/stability failure branches remain unchanged or have explicit regression coverage.

- [ ] **Step 5: Report before hardware validation or remote push**

Summarize commits and test evidence. Do not run a real four-arm sleep cycle, start collection, or push `hxz` without explicit authorization. When authorized, perform one supervised real `s` test with the operator supporting the arms, then push the verified commits to `origin/hxz`.
