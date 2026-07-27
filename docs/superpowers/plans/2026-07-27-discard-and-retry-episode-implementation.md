# Discard and Retry Episode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a `d` command that discards the active attempt and returns to the same start pose without exiting or restarting the recorder; `b` mode waits for a fresh first `b`, while `gripper` mode starts a fresh attempt automatically.

**Architecture:** Keep one process-level robot environment and add an inner attempt loop. Coordinate trigger and stop commands through one shared `threading.RLock`, use non-daemon/joined return workers, restore teleoperation modes between attempts, keep diagnostics in an owned temporary artifact, and commit that artifact only after MP4/HDF5 save validation.

**Tech Stack:** Python 3.10, `threading.Event`, `Enum`, `dataclasses`, `tempfile`, `os.replace`, pytest

---

### Task 1: Model discard-and-retry transitions

**Files:**
- Modify: `aloha/record_trigger.py`
- Modify: `tests/test_record_trigger.py`

- [ ] **Step 1: Write failing phase-transition tests**

Add tests that require this public behavior:

```python
events, controller = make_controller()

assert controller.handle_b() is TriggerResult.STARTED
assert controller.handle_d() is TriggerResult.DISCARD_STARTED
assert events.discard_and_retry.is_set()
assert controller.handle_b() is TriggerResult.IGNORED

controller.complete_retry()

assert not events.recording_started.is_set()
assert not events.discard_and_retry.is_set()
assert controller.handle_b() is TriggerResult.STARTED
assert controller.handle_b() is TriggerResult.STOPPED
```

Add separate tests for `d` before recording, `d` after the second `b`, repeated
`d`, and an eight-thread concurrent `b`/`d` boundary where exactly one transition
wins.

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_record_trigger.py
```

Expected: FAIL because `RecordingEvents` has no discard event and the controller
has no retry transition.

- [ ] **Step 3: Implement the minimal state machine**

In `aloha/record_trigger.py`:

- add `RecordingPhase` with `WAITING_FOR_B`, `RECORDING`,
  `RETURNING_TO_RETRY`, and `RETURNING_TO_SAVE`;
- add `discard_and_retry` to `RecordingEvents`;
- add `DISCARD_STARTED` and `NOT_RECORDING` to `TriggerResult`;
- make `handle_b()`, `handle_d()`, and `complete_retry()` transition under the
  existing lock;
- reject transitions whenever process stop events are set.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run the same pytest command and expect all trigger tests to pass.

### Task 2: Own and clean attempt diagnostic artifacts

**Files:**
- Create: `aloha/episode_attempt.py`
- Create: `tests/test_episode_attempt.py`

- [ ] **Step 1: Write failing artifact lifecycle tests**

Specify an API with real temporary paths:

```python
artifact = AttemptArtifact.create(tmp_path, "episode_4")
artifact.diagnostic_path.write_text("attempt-data", encoding="utf-8")

artifact.discard()

assert not artifact.diagnostic_path.exists()
assert not (tmp_path / "episode_4").exists()
```

Add a commit test:

```python
artifact = AttemptArtifact.create(tmp_path, "episode_4")
artifact.diagnostic_path.write_text("accepted", encoding="utf-8")

committed = artifact.commit(tmp_path / "episode_4")

assert committed == tmp_path / "episode_4" / "motor6_diagnostics.jsonl"
assert committed.read_text(encoding="utf-8") == "accepted"
assert not artifact.diagnostic_path.exists()
```

Also test repeated `discard()`, refusal to commit twice, and preservation of an
unrelated neighboring file.

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_episode_attempt.py
```

Expected: collection FAIL because `aloha.episode_attempt` does not exist.

- [ ] **Step 3: Implement `AttemptArtifact`**

Use `tempfile.NamedTemporaryFile(delete=False, dir=dataset_dir, prefix=...)` to
allocate a unique hidden file. Track the owned path and lifecycle state. Use
`Path.unlink(missing_ok=True)` for discard and `os.replace()` for commit after
creating the exact final episode directory.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run the same pytest command and expect all artifact tests to pass.

### Task 3: Route terminal `d` without weakening safe stop

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_safe_stop.py`
- Create: `tests/test_discard_retry_integration.py`

- [ ] **Step 1: Write failing keyboard integration tests**

Assert that `_handle_keyboard_key()` has a `d` branch calling one shared
`_handle_d_trigger("keyboard")`, and that `_handle_d_trigger()` delegates to the
locked recording controller.

Add a pure integration test that drives:

```text
keyboard b -> keyboard d -> complete retry -> pedal b -> pedal b
```

and verifies the listener remains alive and process-level no-save/save events are
not set by `d`.

- [ ] **Step 2: Run focused tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_stop.py \
  tests/test_discard_retry_integration.py
```

Expected: FAIL because no `d` route exists.

- [ ] **Step 3: Implement command routing**

Add `DISCARD_AND_RETRY_EVENT`, include it in `RecordingEvents`, add
`_handle_d_trigger()`, and route terminal `d` to it. Print:

```text
[d] 放弃当前 episode，正在回到本轮初始位置...
```

Make `b/m/r/d` return an ignored message while the controller phase is
`RETURNING_TO_RETRY`. Route `s` through the shared command coordinator so it
immediately establishes no-save dominance but defers main-thread wakeup during
both `RETURNING_TO_RETRY` and `RETURNING_TO_SAVE`.

- [ ] **Step 4: Run focused tests and verify GREEN**

Run the same focused pytest command and expect all tests to pass.

### Task 4: Extract a retryable attempt loop

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Create: `tests/test_attempt_loop.py`

- [ ] **Step 1: Write failing attempt-loop tests**

Extract robot-independent orchestration behind injectable callbacks so tests can
assert:

```python
outcome = runner.run()

assert calls == [
    "wait_for_b",
    "collect",
    "return_to_start_for_discard",
    "discard_artifact",
    "reset_attempt",
    "wait_for_b",
    "collect",
    "return_to_start_for_save",
    "commit_artifact",
]
assert outcome is AttemptOutcome.SAVE
```

Add tests proving:

- attempt 1 samples never appear in attempt 2 buffers;
- the same `dataset_name` and selected start pose are passed to both attempts;
- return failure yields `AttemptOutcome.EXIT_NO_SAVE`;
- `s` during retry return yields `EXIT_NO_SAVE`;
- no video/HDF5 callback runs on a discarded attempt.

- [ ] **Step 2: Run focused tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_attempt_loop.py
```

Expected: collection FAIL because the attempt runner does not exist.

- [ ] **Step 3: Implement the minimal runner**

Place the robot-independent orchestration in `aloha/episode_attempt.py` as
`EpisodeAttemptRunner`. Keep robot operations as callbacks supplied by
`record_episodes_copy.py`.

In `capture_one_episode()`:

- keep node/environment startup, opening ceremony, selected start pose, camera
  verification, and final cleanup outside the attempt loop;
- create fresh `timesteps`, `actions`, timing history, diagnostic stop event, and
  artifact for every attempt;
- on `d`, stop/join diagnostics, run `_return_to_start_position()` with the same
  start pose, join the return worker, and restore teleoperation modes while the
  controller is still in `RETURNING_TO_RETRY`; only after restoration succeeds,
  discard all returned samples and the artifact, call `complete_retry()`, reset
  the environment timestep, and either wait for `b` or auto-start in `gripper`
  mode;
- run return motion in a non-daemon worker and join it before cleanup, sleep,
  shutdown, or retry, even after timeout/interrupt;
- on accepted save, stop/join diagnostics, pass only the accepted attempt
  buffers to existing MP4/HDF5 assembly, validate all output files, and only
  then commit the artifact;
- make diagnostic interval waits and per-register sampling interruptible;
- represent episode-path permission with `EpisodeIndexDecision`, keeping
  `proceed` separate from confirmed `allow_existing` overwrite authority;
- enter `_SAFE_STOP_CONTROLLER.begin_cleanup()` only when leaving the overall
  session, never between retry attempts.

- [ ] **Step 4: Run focused tests and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  tests/test_attempt_loop.py \
  tests/test_episode_attempt.py \
  tests/test_record_trigger.py
```

Expected: all attempt, artifact, and trigger tests pass.

### Task 5: Document and statically verify operator behavior

**Files:**
- Modify: `README.md`
- Modify: `tests/test_safe_stop.py`

- [x] **Step 1: Update the operator key table**

Document:

```text
d: discard the active attempt, return to the same start pose, and wait for b
s: discard and sleep/exit
m: save and sleep/exit
r: save and exit without sleep
```

State that `d` requires focus in the recorder terminal and does not come from the
foot pedal.

- [x] **Step 2: Add source-contract assertions**

Assert the recorder defines `DISCARD_AND_RETRY_EVENT`, routes `d`, resets the
attempt without setting `PROGRAM_EXIT_EVENT`, and does not call
`begin_cleanup()` inside the retry branch. The final assertions also cover the
shared command lock/coordinator, non-daemon joined return worker, teleoperation
mode restoration, interruptible diagnostics, post-validation diagnostic commit,
and separate overwrite authority.

- [x] **Step 3: Run documentation-adjacent tests**

Run:

```bash
python3 -m pytest -q tests/test_safe_stop.py
```

Expected: all safe-stop and key-routing assertions pass.

### Task 6: Full verification and local commit

**Files:**
- Verify all files changed by Tasks 1-5

- [ ] **Step 1: Run the full offline test suite**

Run:

```bash
python3 -m pytest -q tests
```

Expected: zero failures.

- [ ] **Step 2: Run syntax and diff checks**

Run:

```bash
python3 -m py_compile \
  aloha/record_trigger.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py
git diff --check
```

Expected: both commands exit zero.

- [ ] **Step 3: Request code review**

Review the final diff specifically for:

- races between pedal `b`, keyboard `d`, and process stop events;
- diagnostic thread shutdown before artifact deletion;
- accidental `robot_shutdown()` or sleep between retry attempts;
- stale buffers, stale events, or episode-number consumption;
- preservation of `s` as the authoritative emergency no-save exit.

- [ ] **Step 4: Commit locally on `hxz`**

Commit the implementation with a Conventional Commit message. Do not push,
merge, restart the recorder, or run real-hardware tests without explicit user
authorization.

### Task 7: Bound return services and remove diagnostic pressure

**Files:**
- Create: `aloha/interbotix_service.py`
- Create: `aloha/motor_diagnostics.py`
- Create: `tests/test_interbotix_service.py`
- Modify: `aloha/episode_attempt.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_attempt_loop.py`
- Modify: `tests/test_safe_stop.py`
- Modify: `README.md`

- [x] **Step 1: Write failing service-timeout tests**

Test a fake unfinished future through the wished-for bounded service API.
Assert that the node receives the exact timeout, the future is cancelled, and
`InterbotixServiceTimeout` names the operation. Test a completed exceptional
future separately.

- [x] **Step 2: Run timeout tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_interbotix_service.py
```

Expected: collection fails because `aloha.interbotix_service` does not exist.

- [x] **Step 3: Implement the minimal bounded service API**

Build `OperatingModes` and `TorqueEnable` requests directly, wait through the
robot node with a finite timeout, cancel unfinished futures, propagate service
exceptions, and provide bounded `torque_on`/`torque_off` helpers.

- [x] **Step 4: Write and run failing return-preparation tests**

Add a pure `prepare_return_modes()` orchestration test. A timeout from the first
leader mode call must propagate and must prevent torque, follower preparation,
and motion setup. Run the focused test and confirm it fails before production
implementation.

- [x] **Step 5: Implement fail-closed return preparation**

Move leader/follower mode preparation behind injected bounded operations.
Replace the current catch-and-continue loops in `_return_to_start_position()`.
Pass bounded mode and torque helpers to retry teleoperation restoration. Any
failure must return `False`, force no-save, and avoid starting a motion worker.
Use the same bounded wrappers in accepted-save and final pre-sleep preparation,
and give the external `sleep.py` subprocess a 30-second total timeout.

- [x] **Step 6: Write and run failing diagnostic policy tests**

Assert that leader diagnostics omit unsupported current registers, follower
diagnostics retain them, timed-out register futures are cancelled, and CLI
source defaults diagnostics to off at a lower opt-in rate.

- [x] **Step 7: Implement the diagnostic policy**

Add a role-aware register selector, cancel unfinished register futures, change
`--motor6-diagnostics` to opt-in with a conservative default rate, and document
the flag for intentional troubleshooting runs.

- [x] **Step 8: Verify focused and full suites**

Run:

```bash
python3 -m pytest -q \
  tests/test_interbotix_service.py \
  tests/test_attempt_loop.py \
  tests/test_safe_stop.py
python3 -m pytest -q tests
python3 -m py_compile \
  aloha/interbotix_service.py \
  aloha/motor_diagnostics.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py
git diff --check
```

Expected: every command exits zero, with no recorder process started.

- [x] **Step 9: Commit locally and prepare hardware retest**

Commit on `hxz` without pushing or merging. Confirm bringup remains healthy,
then provide the exact `--start-trigger b` command. Do not start the recorder or
move the robot until the user explicitly begins the hardware retest.
