# Continuous Episode Recording Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Record multiple validated episodes in one process-scoped Interbotix runtime, with atomic `b/m/s/r` finalization, collision-safe staging, and exactly one final sleep/shutdown.

**Architecture:** Keep the accepted trigger and index foundations, replace the rejected repeated-`capture_one_episode()` prototype with three hardware-independent units: episode storage, data validation, and a continuous session coordinator. The recorder script owns one ROS node/environment for the whole process and delegates only short finalization decisions to the coordinator under the shared command lock.

**Tech Stack:** Python 3, ROS 2 Humble, Interbotix ALOHA, `threading.RLock`, `fcntl`, HDF5/h5py, OpenCV, pytest.

---

## File Structure

- Existing `aloha/record_trigger.py`: accepted episode-level `b` transition and `complete_save()`.
- Existing `aloha/episode_attempt.py`: accepted first-free successor lookup.
- Create `aloha/episode_storage.py`: exclusive claim, owned staging, validation-independent atomic publication.
- Create `aloha/episode_validation.py`: HDF5 and MP4 behavioral validation.
- Create `aloha/continuous_recorder.py`: pure session outcomes, stop arbitration, and one-runtime loop.
- Modify `scripts/record_episodes_copy.py`: process-scoped robot runtime and adapters for the pure units.
- Create `tests/test_episode_storage.py`.
- Create `tests/test_episode_validation.py`.
- Create `tests/test_continuous_recorder.py`.
- Modify `tests/test_safe_stop.py` only for a small script-wiring smoke check.
- Modify `README.md` and this plan after verification.

## Accepted Foundations

- [x] Task 1: `fe45fad` separates normal second `b` from process stop and adds `complete_save()`.
- [x] Task 2: `84acbda` and `cce98da` add collision-safe successor lookup, including dangling symlinks.
- [x] Revised design: `3d59562` defines process-scoped runtime, atomic finalization, staging, and behavioral tests.

### Task 3: Remove the Rejected Repeated-Runtime Prototype

**Files:**
- Revert changes from: `scripts/record_episodes_copy.py`
- Revert changes from: `tests/test_safe_stop.py`

- [x] **Step 1: Revert only the rejected Task 3 commit**

Run:

```bash
git revert --no-edit 1a17d95c9134a31eaba021166e8ac0863f1d7dd5
```

Expected: Task 1, Task 2, and revised docs remain; only the old loop that
recreated the global node is removed.

- [x] **Step 2: Verify the clean behavioral baseline**

Run:

```bash
python3 -m pytest -q \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py \
  tests/test_episode_attempt.py \
  tests/test_safe_stop.py
git diff --check
```

Expected: all selected tests pass and the worktree is clean after the revert
commit.

### Task 4: Build Atomic Session Finalization and One-Runtime Loop

**Files:**
- Create: `aloha/continuous_recorder.py`
- Create: `tests/test_continuous_recorder.py`

- [x] **Step 1: Write failing finalization tests**

Create fakes for publication, discard, and trigger completion. Cover:

```python
def test_normal_save_publishes_completes_trigger_and_continues():
    harness = make_finalizer()
    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )
    assert result is SessionOutcome.CONTINUE_NEXT_EPISODE
    assert harness.calls == ["publish", "complete_save"]


def test_s_discards_requires_sleep_and_never_publishes():
    harness = make_finalizer(stop_no_save=True)
    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )
    assert result is SessionOutcome.EXIT_DISCARD_AND_SLEEP
    assert harness.calls == ["discard"]


@pytest.mark.parametrize(
    ("skip_sleep", "expected"),
    [
        (False, SessionOutcome.EXIT_SAVE_AND_SLEEP),
        (True, SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP),
    ],
)
def test_m_and_r_publish_then_exit(skip_sleep, expected):
    harness = make_finalizer(stop_and_save=True, skip_sleep=skip_sleep)
    assert harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    ) is expected
    assert harness.calls == ["publish"]
```

Also test publication failure and `complete_save() == False` return
`EXIT_FAILURE_AND_SLEEP`, and that all callbacks run while the injected
`RLock` is held.

- [x] **Step 2: Run RED**

Run:

```bash
python3 -m pytest -q tests/test_continuous_recorder.py
```

Expected: import failure because `aloha.continuous_recorder` does not exist.

- [x] **Step 3: Implement the minimal finalizer**

Create:

```python
class SessionOutcome(Enum):
    CONTINUE_NEXT_EPISODE = "continue_next_episode"
    EXIT_SAVE_AND_SLEEP = "exit_save_and_sleep"
    EXIT_DISCARD_AND_SLEEP = "exit_discard_and_sleep"
    EXIT_SAVE_WITHOUT_SLEEP = "exit_save_without_sleep"
    EXIT_FAILURE_AND_SLEEP = "exit_failure_and_sleep"

    @property
    def requires_sleep(self) -> bool:
        return self is not SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP


class EpisodeFinalizer:
    def __init__(
        self,
        *,
        lock,
        stop_no_save,
        stop_and_save,
        skip_sleep,
        complete_save,
    ):
        self._lock = lock
        self._stop_no_save = stop_no_save
        self._stop_and_save = stop_and_save
        self._skip_sleep = skip_sleep
        self._complete_save = complete_save

    def finalize_validated(self, *, publish, discard):
        with self._lock:
            if self._stop_no_save.is_set():
                discard()
                return SessionOutcome.EXIT_DISCARD_AND_SLEEP
            if self._stop_and_save.is_set():
                publish()
                return (
                    SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP
                    if self._skip_sleep.is_set()
                    else SessionOutcome.EXIT_SAVE_AND_SLEEP
                )
            try:
                publish()
                if not self._complete_save():
                    return SessionOutcome.EXIT_FAILURE_AND_SLEEP
            except BaseException:
                return SessionOutcome.EXIT_FAILURE_AND_SLEEP
            return SessionOutcome.CONTINUE_NEXT_EPISODE
```

Publication failures must be logged through an injected logger before returning
failure. Do not swallow `KeyboardInterrupt` outside this explicit fail-closed
boundary.

- [x] **Step 4: Write failing one-runtime lifecycle tests**

Use a runtime identity object and assert:

```python
def test_two_episodes_share_one_runtime_and_shutdown_once():
    calls = []
    runtime = object()
    outcomes = iter([
        SessionOutcome.CONTINUE_NEXT_EPISODE,
        SessionOutcome.EXIT_DISCARD_AND_SLEEP,
    ])
    result = run_continuous_session(
        create_runtime=lambda: calls.append("startup") or runtime,
        capture_episode=lambda seen_runtime, index: (
            calls.append(("capture", seen_runtime, index))
            or next(outcomes)
        ),
        next_index=lambda index: index + 1,
        initial_index=6,
        final_cleanup=lambda seen_runtime, sleep: calls.append(
            ("cleanup", seen_runtime, sleep)
        ),
    )
    assert result is SessionOutcome.EXIT_DISCARD_AND_SLEEP
    assert calls == [
        "startup",
        ("capture", runtime, 6),
        ("capture", runtime, 7),
        ("cleanup", runtime, True),
    ]
```

Add a test that `EXIT_SAVE_WITHOUT_SLEEP` passes `sleep=False`, and exceptions
from capture still call final cleanup once with `sleep=True`.

- [x] **Step 5: Implement `run_continuous_session` and verify GREEN**

The function creates runtime before the loop, never replaces it, increments
only for `CONTINUE_NEXT_EPISODE`, and calls `final_cleanup` exactly once in a
`finally`:

```python
def run_continuous_session(
    *,
    create_runtime,
    capture_episode,
    next_index,
    initial_index,
    final_cleanup,
):
    runtime = create_runtime()
    index = initial_index
    outcome = SessionOutcome.EXIT_FAILURE_AND_SLEEP
    try:
        while True:
            outcome = capture_episode(runtime, index)
            if outcome is not SessionOutcome.CONTINUE_NEXT_EPISODE:
                return outcome
            index = next_index(index)
    finally:
        final_cleanup(runtime, outcome.requires_sleep)
```

Run:

```bash
python3 -m pytest -q tests/test_continuous_recorder.py
```

Expected: all finalizer and lifecycle tests pass.

- [x] **Step 6: Commit**

```bash
git add aloha/continuous_recorder.py tests/test_continuous_recorder.py
git commit -m "feat: coordinate continuous recording sessions"
```

### Task 5: Build Owned Staging and Exclusive Episode Claims

**Files:**
- Create: `aloha/episode_storage.py`
- Create: `tests/test_episode_storage.py`
- Modify: `aloha/episode_attempt.py`
- Modify: `tests/test_episode_attempt.py`

- [x] **Step 1: Write failing claim and ownership tests**

Test:

```python
def test_claim_is_exclusive_and_collision_does_not_remove_owner(tmp_path):
    first = EpisodeClaim.acquire(tmp_path, 7)
    with pytest.raises(EpisodeClaimCollision):
        EpisodeClaim.acquire(tmp_path, 7)
    first.release()
    assert not first.path.exists()


def test_discard_removes_only_owned_staging_and_claim(tmp_path):
    artifact = StagedEpisode.create(tmp_path, 7)
    unrelated = tmp_path / "episode_99"
    unrelated.mkdir()
    artifact.discard()
    assert not artifact.staging_dir.exists()
    assert not artifact.claim.path.exists()
    assert unrelated.is_dir()
```

Add collisions for final directory, legacy file, live claim, dangling link,
and wrong-kind entry. Extend successor lookup so a live `.episode_N.claim` is
also occupied.

- [x] **Step 2: Run RED**

```bash
python3 -m pytest -q \
  tests/test_episode_storage.py \
  tests/test_episode_attempt.py
```

Expected: missing storage module/classes and claim-aware lookup failures.

- [x] **Step 3: Implement claims and staging**

Use:

```python
claim_fd = os.open(
    claim_path,
    os.O_WRONLY | os.O_CREAT | os.O_EXCL,
    0o644,
)
```

Write a UUID owner token, close the descriptor, and retain that token.
`release()` must verify the claim still contains the same token before unlink.
Create staging with `tempfile.mkdtemp(prefix=f".episode_{index}.staging-",
dir=dataset_dir)`.

- [x] **Step 4: Write failing atomic publication tests**

Test that `publish()`:

- holds a dataset `fcntl.flock` lock;
- rechecks final directory and legacy-file entries lexically;
- renames staging to `episode_N` only when free;
- removes the owned claim after success;
- leaves unowned collisions untouched and raises `EpisodePublishCollision`;
- for confirmed first-index overwrite, moves the old directory to an owned
  backup, publishes, then removes the backup; on failure restores the backup.

- [x] **Step 5: Implement publication and verify GREEN**

Use a dataset lock file `.aloha-recording.lock` and `fcntl.flock(...,
LOCK_EX)`. Perform only the final recheck, optional confirmed-overwrite backup,
`os.rename`, and claim release while locked.

Run:

```bash
python3 -m pytest -q \
  tests/test_episode_storage.py \
  tests/test_episode_attempt.py
```

Expected: all storage and index tests pass.

- [x] **Step 6: Commit**

```bash
git add aloha/episode_storage.py \
  aloha/episode_attempt.py \
  tests/test_episode_storage.py \
  tests/test_episode_attempt.py
git commit -m "feat: stage and atomically publish episodes"
```

### Task 6: Validate HDF5 and Camera Videos Before Publication

**Files:**
- Create: `aloha/episode_validation.py`
- Create: `tests/test_episode_validation.py`

- [x] **Step 1: Write failing HDF5 tests**

Generate minimal temporary HDF5 fixtures. The valid fixture contains:

```text
/action
/observations/qpos
/observations/qvel
/observations/effort
```

Every first dimension equals `expected_timesteps`. Test missing datasets and
inconsistent lengths raise `EpisodeValidationError`.

- [x] **Step 2: Write failing MP4 tests**

Create a minimal readable MP4 with OpenCV. Test zero-byte and arbitrary-byte
`.mp4` files are rejected. The public API is:

```python
validate_episode_outputs(
    staging_dir,
    *,
    expected_timesteps,
    camera_file_names,
)
```

- [x] **Step 3: Run RED**

```bash
python3 -m pytest -q tests/test_episode_validation.py
```

Expected: missing validation module.

- [x] **Step 4: Implement validation**

Reopen `episode.hdf5` with h5py, check required paths and first dimensions,
then for each camera file:

```python
if path.stat().st_size <= 0:
    raise EpisodeValidationError(...)
capture = cv2.VideoCapture(str(path))
opened = capture.isOpened()
readable, _frame = capture.read()
capture.release()
if not opened or not readable:
    raise EpisodeValidationError(...)
```

Do not publish or delete files in this module.

- [x] **Step 5: Verify GREEN and commit**

```bash
python3 -m pytest -q tests/test_episode_validation.py
git add aloha/episode_validation.py tests/test_episode_validation.py
git commit -m "feat: validate recorded episode outputs"
```

### Task 7: Make the Robot Runtime Process-Scoped

**Files:**
- Modify: `scripts/record_episodes_copy.py:1165-1920`
- Modify: `tests/test_safe_stop.py`
- Modify: `tests/test_continuous_recorder.py`

- [x] **Step 1: Write failing lifecycle wiring tests**

Parse the recorder source and assert:

```python
capture_source = source_between("def capture_one_episode(", "def get_auto_index(")
main_source = source_between("def main(args:", 'if __name__ == "__main__":')

assert "create_interbotix_global_node(" not in capture_source
assert "robot_startup(" not in capture_source
assert "robot_shutdown(" not in capture_source
assert "_run_sleep_pose(" not in capture_source
assert "_SAFE_STOP_CONTROLLER.begin_cleanup()" not in capture_source

assert main_source.count("create_interbotix_global_node(") == 1
assert main_source.count("robot_startup(") == 1
assert main_source.count("robot_shutdown(") == 1
assert main_source.count("_SAFE_STOP_CONTROLLER.begin_cleanup()") == 1
```

Add a behavioral fake test to `test_continuous_recorder.py` whose
`create_runtime` raises if called twice; two episode iterations must pass.

- [x] **Step 2: Run RED**

```bash
python3 -m pytest -q \
  tests/test_continuous_recorder.py \
  tests/test_safe_stop.py
```

Expected: capture still owns global node/startup/shutdown and fails assertions.

- [x] **Step 3: Extract process runtime in the script**

Add a small dataclass:

```python
@dataclass
class RecorderRuntime:
    node: Any
    env: Any
```

Move global-node creation, `make_real_env`, and `robot_startup` to
`create_recorder_runtime(...)` called once by `main()`. Change
`capture_one_episode(runtime, ...)` to use `runtime.node` and `runtime.env`.

Remove final sleep, permanent safe-stop cleanup, and `robot_shutdown()` from
episode capture. Preserve per-attempt diagnostic cleanup and guaranteed motion
thread joins.

- [x] **Step 4: Add one final cleanup adapter**

In `main()` final cleanup:

```python
_SAFE_STOP_CONTROLLER.begin_cleanup()
if final_outcome.requires_sleep:
    prepare_all_robots_for_sleep_bounded(runtime.env.robots)
    _run_sleep_pose()
robot_shutdown()
PROGRAM_EXIT_EVENT.set()
kb_thread.join(timeout=1.0)
```

Guard creation failures so `robot_shutdown()` is called only when startup
succeeded. Final cleanup must execute once.

- [x] **Step 5: Verify GREEN and commit**

```bash
python3 -m pytest -q \
  tests/test_continuous_recorder.py \
  tests/test_safe_stop.py \
  tests/test_attempt_loop.py
python3 -m py_compile scripts/record_episodes_copy.py
git add scripts/record_episodes_copy.py \
  tests/test_safe_stop.py \
  tests/test_continuous_recorder.py
git commit -m "refactor: keep one recorder robot runtime"
```

### Task 8: Integrate Capture, Validation, Publication, and Finalization

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_continuous_recorder.py`
- Modify: `tests/test_safe_stop.py`

- [x] **Step 1: Write failing two-episode adapter tests**

Use fake runtime, staging, validation, and finalizer adapters. Assert:

- episode 6 publishes and continues;
- episode 7 receives the same runtime object;
- successor has `allow_existing=False`;
- `d` retries episode 7 without calling successor allocation;
- `s` during validated-finalization discards staging and final cleanup sleeps;
- `m` publishes and sleeps;
- `r` publishes and skips sleep;
- validation and publication exceptions never advance the index.

- [x] **Step 2: Run RED**

```bash
python3 -m pytest -q \
  tests/test_continuous_recorder.py \
  tests/test_safe_stop.py
```

Expected: script adapters do not yet use staging/validation/finalizer.

- [x] **Step 3: Write every episode into owned staging**

Before camera/robot capture, acquire `StagedEpisode` for the selected index.
Write `episode.hdf5`, MP4 files, and diagnostics beneath
`staged.staging_dir`. Remove direct writes to the final `episode_N/`.

On `d`, discard only attempt-level temporary diagnostics and retain the claim
for the same episode cycle. On `s` or failure, discard the entire staged
episode.

- [x] **Step 4: Validate and atomically finalize**

After writers close:

```python
validate_episode_outputs(
    staged.staging_dir,
    expected_timesteps=len(actions),
    camera_file_names=list(camera_map.values()),
)
outcome = finalizer.finalize_validated(
    publish=lambda: staged.publish(
        allow_existing_destination=allow_existing,
    ),
    discard=staged.discard,
)
```

Return the explicit `SessionOutcome`; do not return string statuses.

- [x] **Step 5: Wire the process-level loop**

Call `run_continuous_session()` with:

- one `create_recorder_runtime`;
- a capture adapter receiving the same runtime each iteration;
- `find_next_available_episode_index(dataset_dir, start_index=index + 1)`;
- final cleanup that sleeps unless the winning outcome is
  `EXIT_SAVE_WITHOUT_SLEEP`.

For max-timestep completion, publish and return `EXIT_SAVE_AND_SLEEP`.

- [x] **Step 6: Run focused and full GREEN**

```bash
python3 -m pytest -q \
  tests/test_continuous_recorder.py \
  tests/test_episode_storage.py \
  tests/test_episode_validation.py \
  tests/test_record_trigger.py \
  tests/test_command_coordinator.py \
  tests/test_attempt_loop.py \
  tests/test_safe_stop.py
python3 -m pytest -q tests
```

Expected: zero failures.

- [x] **Step 7: Commit**

```bash
git add scripts/record_episodes_copy.py \
  tests/test_continuous_recorder.py \
  tests/test_safe_stop.py
git commit -m "feat: record continuous validated episodes"
```

### Task 9: Documentation, Independent Review, and Final Verification

**Files:**
- Modify: `README.md`
- Modify: `docs/superpowers/plans/2026-07-27-continuous-episode-recording-implementation.md`

- [x] **Step 1: Document exact operator semantics**

Document:

```text
b: start; second b publishes the current episode and waits for the next b.
d: discard current attempt, return, and reuse the same episode index.
m: publish, sleep, and exit.
s: discard unpublished current episode, sleep, and exit.
r: publish, skip sleep, and exit.
```

State that extra pedal presses during finalization are ignored and successor
indices never auto-overwrite.

- [x] **Step 2: Complete spec and quality review in the single main task**

The user explicitly changed execution from subagent mode to a single main
task. The main task therefore performed separate spec-compliance and
failure/concurrency/data-ownership review passes. No Critical or Important
findings remained after the RED-GREEN fixes recorded in the task commits.

For each implementation task, require spec compliance before quality review.
Fix all Critical and Important findings with a new RED-GREEN cycle and request
re-review. Then request a final review of the complete range from `3d59562` to
HEAD.

- [x] **Step 3: Run final non-hardware verification**

```bash
python3 -m pytest -q tests
python3 -m py_compile \
  aloha/record_trigger.py \
  aloha/episode_attempt.py \
  aloha/continuous_recorder.py \
  aloha/episode_storage.py \
  aloha/episode_validation.py \
  scripts/record_episodes_copy.py
git diff --check
git status --short --branch
```

Expected: all tests pass, syntax checks pass, diff check is clean, and the
worktree has no uncommitted files.

Verified on 2026-07-27: 205 tests passed; all listed Python files compiled;
`git diff --check` passed; no recorder process was running. The only
uncommitted files before the documentation commit were this plan and
`README.md`.

- [x] **Step 4: Commit docs and verified plan state**

```bash
git add README.md \
  docs/superpowers/plans/2026-07-27-continuous-episode-recording-implementation.md
git commit -m "docs: explain safe continuous episode capture"
```

- [x] **Step 5: Prepare but do not start hardware testing**

Report:

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b
```

Verify no recorder process was started. Real pedal, motion, camera, publication,
second-episode, and final `s` behavior remains unverified until the user tests.
