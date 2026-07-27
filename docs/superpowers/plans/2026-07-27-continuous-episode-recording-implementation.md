# Continuous Episode Recording Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep the recorder process alive after each successful pedal-`b` save, allocate a collision-free next episode index, and wait for the next `b` until an explicit exit command is received.

**Architecture:** Separate episode-level `b` transitions from process-level `m/s/r` stops in `RecordingTriggerController`. Keep the existing per-episode capture boundary, add a pure collision-safe index allocator, and let `main()` coordinate successful save completion, trigger reset, and the next capture iteration.

**Tech Stack:** Python 3, ROS 2 Humble, `threading.Event`, pytest, HDF5/MP4 recorder integration.

---

## File Structure

- Modify `aloha/record_trigger.py`: episode-level save transition and `complete_save()`.
- Modify `aloha/episode_attempt.py`: pure next-available-index selection.
- Modify `scripts/record_episodes_copy.py`: successful-save sleep guard and continuous outer loop.
- Modify `tests/test_record_trigger.py`: trigger state and concurrency regression tests.
- Modify `tests/test_episode_attempt.py`: index allocation and collision tests.
- Modify `tests/test_safe_stop.py`: source-level recorder wiring and exit-semantics checks.
- Modify `README.md`: operator-facing continuous capture workflow.

### Task 1: Separate Normal `b` Save From Process Stop

**Files:**
- Modify: `aloha/record_trigger.py:76-138`
- Modify: `tests/test_record_trigger.py:25-215`
- Modify: `tests/test_command_coordinator.py:45-65`

- [ ] **Step 1: Write failing tests for episode-level `b` save**

Change the second-`b` assertions and add successful save reset coverage:

```python
def test_two_b_presses_start_then_request_episode_save_without_process_stop():
    events, controller = make_controller()

    assert controller.handle_b() is TriggerResult.STARTED
    assert controller.handle_b() is TriggerResult.STOPPED

    assert controller.phase is RecordingPhase.RETURNING_TO_SAVE
    assert events.return_to_start.is_set()
    assert not events.stop_and_save.is_set()
    assert not events.stop_no_save.is_set()
    assert not events.skip_sleep.is_set()


def test_complete_save_resets_state_and_allows_another_b():
    events, controller = make_controller()
    controller.handle_b()
    controller.handle_b()

    assert controller.complete_save() is True

    assert controller.phase is RecordingPhase.WAITING_FOR_B
    assert not events.recording_started.is_set()
    assert not events.return_to_start.is_set()
    assert controller.handle_b() is TriggerResult.STARTED


def test_complete_save_preserves_return_state_when_process_stop_wins():
    for stop_event_name in ("stop_no_save", "stop_and_save"):
        events, controller = make_controller()
        controller.handle_b()
        controller.handle_b()
        getattr(events, stop_event_name).set()

        assert controller.complete_save() is False
        assert controller.phase is RecordingPhase.RETURNING_TO_SAVE
        assert events.recording_started.is_set()
        assert events.return_to_start.is_set()
```

Update concurrency assertions to identify the winning return with
`return_to_start` plus `RecordingPhase`, rather than expecting a normal `b` to
set `stop_and_save`.

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py
```

Expected: failures show that `handle_b()` still sets `stop_and_save` and
`skip_sleep`, and that `complete_save()` does not exist.

- [ ] **Step 3: Implement the minimal trigger transition**

In `RecordingTriggerController.handle_b()`, retain
`self._events.return_to_start.set()` and the `RETURNING_TO_SAVE` phase, but
remove the two process-level event writes:

```python
self._events.return_to_start.set()
self._phase = RecordingPhase.RETURNING_TO_SAVE
return TriggerResult.STOPPED
```

Add:

```python
def complete_save(self) -> bool:
    with self._lock:
        if (
            self._phase is not RecordingPhase.RETURNING_TO_SAVE
            or self._events.stop_and_save.is_set()
            or self._events.stop_no_save.is_set()
        ):
            return False
        self._events.return_to_start.clear()
        self._events.recording_started.clear()
        self._phase = RecordingPhase.WAITING_FOR_B
        return True
```

- [ ] **Step 4: Run focused tests and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py
```

Expected: all selected tests pass, including concurrent second-`b` and
`b`-versus-`d` tests.

- [ ] **Step 5: Commit the trigger change**

```bash
git add aloha/record_trigger.py \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py
git commit -m "feat: separate episode save from recorder stop"
```

### Task 2: Allocate Collision-Free Successor Indices

**Files:**
- Modify: `aloha/episode_attempt.py:29-70`
- Modify: `tests/test_episode_attempt.py:230-285`

- [ ] **Step 1: Write failing index-allocation tests**

Import `find_next_available_episode_index` and add:

```python
def test_next_episode_index_uses_requested_start_when_free(tmp_path):
    logs = []

    assert find_next_available_episode_index(
        tmp_path,
        start_index=10,
        logger=logs.append,
    ) == 10
    assert logs == []


def test_next_episode_index_skips_directories_and_legacy_files(tmp_path):
    (tmp_path / "episode_11").mkdir()
    (tmp_path / "episode_12.hdf5").write_bytes(b"existing")
    logs = []

    assert find_next_available_episode_index(
        tmp_path,
        start_index=11,
        logger=logs.append,
    ) == 13
    assert logs == [
        "[episode-index] episode_11 already exists; skipping.",
        "[episode-index] episode_12 already exists; skipping.",
    ]
```

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_episode_attempt.py
```

Expected: collection fails because
`find_next_available_episode_index` is not defined.

- [ ] **Step 3: Implement the pure allocator**

Add to `aloha/episode_attempt.py`:

```python
def find_next_available_episode_index(
    dataset_dir: str | os.PathLike[str],
    *,
    start_index: int,
    data_suffix: str = "hdf5",
    logger: Callable[[str], None] = print,
) -> int:
    if start_index < 0:
        raise ValueError("start_index must be non-negative")
    dataset_path = Path(dataset_dir)
    episode_idx = start_index
    while True:
        episode_dir = dataset_path / f"episode_{episode_idx}"
        legacy_file = dataset_path / f"episode_{episode_idx}.{data_suffix}"
        if not episode_dir.exists() and not legacy_file.exists():
            return episode_idx
        logger(
            f"[episode-index] episode_{episode_idx} already exists; skipping."
        )
        episode_idx += 1
```

- [ ] **Step 4: Add and verify negative-index rejection**

Add:

```python
def test_next_episode_index_rejects_negative_start(tmp_path):
    with pytest.raises(ValueError, match="non-negative"):
        find_next_available_episode_index(tmp_path, start_index=-1)
```

Run:

```bash
python3 -m pytest -q tests/test_episode_attempt.py
```

Expected: all episode-attempt tests pass.

- [ ] **Step 5: Commit the index allocator**

```bash
git add aloha/episode_attempt.py tests/test_episode_attempt.py
git commit -m "feat: allocate continuous episode indices"
```

### Task 3: Continue After a Verified Normal Save

**Files:**
- Modify: `scripts/record_episodes_copy.py:35-50`
- Modify: `scripts/record_episodes_copy.py:1165-1920`
- Modify: `scripts/record_episodes_copy.py:2018-2098`
- Modify: `tests/test_safe_stop.py:327-390`

- [ ] **Step 1: Write failing recorder-wiring tests**

Import no ROS objects. Extend the existing source-level test to assert the
required integration boundary:

```python
def test_normal_save_continues_only_after_validated_commit_and_state_reset():
    source = RECORDER.read_text(encoding="utf-8")
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def get_auto_index(",
        1,
    )[0]
    main_source = source.split("def main(args:", 1)[1].split(
        'if __name__ == "__main__":',
        1,
    )[0]

    validation = capture.index("HDF5 文件已确认存在")
    diagnostic_commit = capture.index("artifact.commit_into_existing(")
    continue_flag = capture.index("continue_session_after_save = True")
    assert validation < diagnostic_commit < continue_flag
    assert (
        "if not SKIP_SLEEP_EVENT.is_set() "
        "and not continue_session_after_save:"
    ) in capture

    ok_branch = main_source.index('if status == "OK":')
    complete_save = main_source.index(
        "_TRIGGER_CONTROLLER.complete_save()",
        ok_branch,
    )
    next_index = main_source.index(
        "find_next_available_episode_index(",
        complete_save,
    )
    loop_continue = main_source.index("continue", next_index)
    assert ok_branch < complete_save < next_index < loop_continue
    assert "allow_existing = False" in main_source[complete_save:loop_continue]
```

Add a second source assertion that `ABORT_SAVE` and `ABORT_NO_SAVE` still
break, so `m/r/s` retain process-exit semantics.

- [ ] **Step 2: Run the recorder-wiring tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_safe_stop.py
```

Expected: failures show the missing continuation flag, `complete_save()` call,
and successor-index allocation.

- [ ] **Step 3: Guard sleep with verified save success**

Import `find_next_available_episode_index`. At the start of
`capture_one_episode()`, before its main `try`, initialize:

```python
continue_session_after_save = False
```

After HDF5 verification and diagnostic commit succeed, immediately before
returning the status, set:

```python
if not STOP_AND_SAVE_EVENT.is_set():
    continue_session_after_save = True
```

Change the final sleep condition to:

```python
if (
    not SKIP_SLEEP_EVENT.is_set()
    and not continue_session_after_save
):
```

This keeps sleep enabled on partial saves and exceptions. `r` still skips sleep
through `SKIP_SLEEP_EVENT`; normal `b` skips it only after complete validation.

- [ ] **Step 4: Implement the continuous main loop**

Before the loop, copy first-episode overwrite authority into a mutable local:

```python
allow_existing = episode_decision.allow_existing
```

Pass `allow_existing` to `capture_one_episode()`. Replace the `OK` branch with:

```python
if status == "OK":
    if not _TRIGGER_CONTROLLER.complete_save():
        print(
            "[连续采集] 保存已完成，但停止命令或状态转换阻止下一局；"
            "正在安全退出。"
        )
        break
    episode_idx = find_next_available_episode_index(
        dataset_dir,
        start_index=episode_idx + 1,
    )
    dataset_name = f"episode_{episode_idx}"
    allow_existing = False
    print(f"[连续采集] 下一局: {dataset_name}")
    print("[连续采集] 已准备完成，等待下一次 b 开始采集。")
    continue
elif status == "ABORT_SAVE":
    break
elif status == "ABORT_NO_SAVE":
    break
```

Do not call `check_episode_index()` for automatically selected successor
indices, because the allocator has already proven they do not exist and no
overwrite authority is granted.

- [ ] **Step 5: Run focused integration tests and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py \
  tests/test_episode_attempt.py \
  tests/test_safe_stop.py
```

Expected: all selected tests pass.

- [ ] **Step 6: Commit the recorder loop**

```bash
git add scripts/record_episodes_copy.py tests/test_safe_stop.py
git commit -m "feat: keep recorder alive between episodes"
```

### Task 4: Document, Review, and Verify

**Files:**
- Modify: `README.md`
- Modify: `docs/superpowers/plans/2026-07-27-continuous-episode-recording-implementation.md`

- [ ] **Step 1: Update operator documentation**

Add the exact continuous workflow:

```text
b: first press starts the current episode; second press returns, saves, and
   waits for the next b under a new episode index.
d: discard the current attempt, return, and reuse the same episode index.
m: save and sleep, then exit.
s: discard and sleep, then exit.
r: save without sleep, then exit.
```

Document that extra pedal presses during return/save are ignored and do not
start the next episode.

- [ ] **Step 2: Run documentation and syntax checks**

Run:

```bash
git diff --check
python3 -m py_compile \
  aloha/record_trigger.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py
```

Expected: both commands exit zero with no output.

- [ ] **Step 3: Run the full automated suite**

Run:

```bash
python3 -m pytest -q tests
```

Expected: all tests pass with zero failures.

- [ ] **Step 4: Request independent code review**

Provide the reviewer with:

```text
Requirement: normal b saves and continues with a collision-free next index;
d reuses the index; m/s/r exit; failed save or state reset never opens a new
episode; no hardware/process actions.
Base: a8ff8ad
Head: current hxz HEAD
```

Fix all Critical and Important findings using a fresh RED-GREEN test cycle, then
rerun the full suite.

- [ ] **Step 5: Commit documentation and review fixes**

```bash
git add README.md \
  docs/superpowers/plans/2026-07-27-continuous-episode-recording-implementation.md
git commit -m "docs: explain continuous episode capture"
```

If review fixes modify production or test files, include those exact files in
the same commit after verifying the staged diff.

- [ ] **Step 6: Perform final non-hardware verification**

Run:

```bash
python3 -m pytest -q tests
python3 -m py_compile \
  aloha/record_trigger.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py
git diff --check
git status --short --branch
```

Expected: all tests pass, syntax checks pass, `git diff --check` is clean, and
the branch has no uncommitted files.

- [ ] **Step 7: Prepare but do not start the hardware test**

Report the command:

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b
```

Verify only that no recorder process was started by implementation work.
Real-hardware pedal, return, save, next-index, and `s` shutdown behavior remains
explicitly unverified until the user performs the test.
