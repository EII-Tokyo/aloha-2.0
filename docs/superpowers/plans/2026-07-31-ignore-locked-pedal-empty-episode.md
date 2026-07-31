# Ignore Locked Pedal and Empty Episode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prevent pedal presses during locked/preparation phases, and guarantee that an episode with zero actions is never submitted to the background save worker.

**Architecture:** Extend the centralized recording trigger with a `PREPARING` phase and a first-sample latch. Wire preparation completion and sample publication from the recorder, then add a foreground empty-payload invariant immediately before save handoff.

**Tech Stack:** Python 3, `threading.Event`/`RLock`, pytest, existing ALOHA recorder state machine.

---

### Task 1: Preparation state gate

**Files:**
- Modify: `aloha/record_trigger.py`
- Test: `tests/test_record_trigger.py`
- Test: `tests/test_command_coordinator.py`

- [ ] **Step 1: Write failing preparation-state tests**

Add tests proving that a new controller is `PREPARING`, `b` returns
`NOT_READY`, preparation completion enables a pedal start, gripper preparation
can auto-start, and a save handoff returns to `PREPARING`.

```python
assert controller.phase is RecordingPhase.PREPARING
assert controller.handle_b() is TriggerResult.NOT_READY
assert controller.complete_preparation() is True
assert controller.phase is RecordingPhase.WAITING_FOR_B
```

- [ ] **Step 2: Run the preparation tests and verify RED**

Run:

```bash
pytest -q tests/test_record_trigger.py tests/test_command_coordinator.py
```

Expected: failures because `PREPARING`, `NOT_READY`, and
`complete_preparation()` do not exist.

- [ ] **Step 3: Implement the minimal preparation transitions**

Add `TriggerResult.NOT_READY`, `RecordingPhase.PREPARING`, initialize the
controller in `PREPARING`, ignore `b`/`d` in that phase, add
`complete_preparation(auto_start=False)`, and make
`complete_save_handoff()` return to `PREPARING`.

- [ ] **Step 4: Run the preparation tests and verify GREEN**

Run:

```bash
pytest -q tests/test_record_trigger.py tests/test_command_coordinator.py
```

Expected: all selected tests pass.

### Task 2: First-sample stop gate

**Files:**
- Modify: `aloha/record_trigger.py`
- Test: `tests/test_record_trigger.py`

- [ ] **Step 1: Write failing first-sample tests**

Add tests proving that a stop press before `mark_sample_recorded()` returns
`NO_SAMPLES`, does not set `return_to_start`, and a stop press after the mark
keeps the existing `STOPPED` transition.

```python
controller.complete_preparation()
assert controller.handle_b() is TriggerResult.STARTED
assert controller.handle_b() is TriggerResult.NO_SAMPLES
assert controller.mark_sample_recorded() is True
assert controller.handle_b() is TriggerResult.STOPPED
```

- [ ] **Step 2: Run the new tests and verify RED**

Run:

```bash
pytest -q tests/test_record_trigger.py -k 'sample or preparation'
```

Expected: failures because `NO_SAMPLES` and `mark_sample_recorded()` do not
exist.

- [ ] **Step 3: Implement the sample latch**

Track a private boolean under the controller lock, reset it on every attempt
transition, set it only from `mark_sample_recorded()`, and reject early stop
presses without changing phase or events.

- [ ] **Step 4: Run trigger tests and verify GREEN**

Run:

```bash
pytest -q tests/test_record_trigger.py tests/test_command_coordinator.py
```

Expected: all selected tests pass.

### Task 3: Recorder integration and foreground invariant

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Test: `tests/test_current_pose_recorder_integration.py`
- Test: `tests/test_safe_stop.py`

- [ ] **Step 1: Write failing recorder wiring tests**

Add source/integration tests proving that readiness is committed only after
camera validation, every appended action marks a sample, `NOT_READY` and
`NO_SAMPLES` produce clear messages, and an empty action list returns through
safe foreground cleanup before `SaveWorker.submit`.

- [ ] **Step 2: Run the recorder tests in the no-device test environment and verify RED**

Run:

```bash
pytest -q tests/test_current_pose_recorder_integration.py tests/test_safe_stop.py
```

Expected: the new assertions fail against the old wiring.

- [ ] **Step 3: Wire the state and safety checks**

Call `complete_preparation(auto_start=...)` after camera validation, call
`mark_sample_recorded()` after appending each action, handle the two new trigger
results in `_handle_b_trigger()`, and reject empty actions before payload
construction/submission with `EXIT_DISCARD_AND_SLEEP`.

- [ ] **Step 4: Run focused tests and verify GREEN**

Run:

```bash
pytest -q tests/test_record_trigger.py tests/test_command_coordinator.py \
  tests/test_current_pose_recorder_integration.py tests/test_safe_stop.py \
  tests/test_local_pedal.py tests/test_discard_retry_integration.py
```

Expected: all selected tests pass.

### Task 4: Regression and delivery

**Files:**
- Verify only; no new production files.

- [ ] **Step 1: Run syntax validation**

```bash
python3 -m py_compile aloha/record_trigger.py scripts/record_episodes_copy.py
```

Expected: exit status 0.

- [ ] **Step 2: Run the complete no-device suite**

Run inside the approved 103 no-device test container:

```bash
pytest -q tests
```

Expected: all tests pass; no robot devices or serial ports are mounted.

- [ ] **Step 3: Review the diff and commit**

```bash
git diff --check
git status --short
git add aloha/record_trigger.py scripts/record_episodes_copy.py \
  tests/test_record_trigger.py tests/test_command_coordinator.py \
  tests/test_current_pose_recorder_integration.py tests/test_safe_stop.py \
  docs/superpowers/specs/2026-07-31-ignore-locked-pedal-empty-episode-design.md \
  docs/superpowers/plans/2026-07-31-ignore-locked-pedal-empty-episode.md
git commit -m "fix: ignore recording triggers until episode ready"
```

Expected: a clean worktree with one reviewed bug-fix commit.
