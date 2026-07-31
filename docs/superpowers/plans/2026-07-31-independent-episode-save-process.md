# Independent Episode Save Process Implementation Plan

> **Execution constraint:** While data collection is active, work only in
> `feature/independent-save-process`; do not restart recorder/ROS processes,
> merge into `hxz`, or run resource-heavy full-system tests.

**Goal:** Move accepted-episode encoding, HDF5 writing, validation, and
publication into a persistent spawned process without transferring raw camera
history through multiprocessing IPC.

**Architecture:** Spool each camera stream incrementally into unique raw files
inside the owned staging directory. Strip images from retained timesteps, send
the small immutable payload and spool descriptor over a synchronous Pipe, and
let a clean spawned child memory-map the selected frame prefix while saving.

**Tech stack:** Python 3.12, multiprocessing `spawn`/Pipe, NumPy memmap, h5py,
FFmpeg, pytest.

---

## Task 1: Add the file-backed image spool

**Files:**

- Create: `aloha/episode_image_spool.py`
- Create: `tests/test_episode_image_spool.py`

1. Add failing tests for frame round-trip, selected-prefix alignment,
   shape/dtype rejection, idempotent owned cleanup, and timestep image
   stripping.
2. Implement immutable camera/episode descriptors and an append-only writer.
3. Run:

   ```bash
   python3 -m pytest -q tests/test_episode_image_spool.py
   ```

## Task 2: Make serialization consume the spool

**Files:**

- Modify: `aloha/episode_serialization.py`
- Modify: `aloha/video_encoding.py`
- Modify: `tests/test_episode_serialization.py`

1. Add a failing test whose retained timesteps have empty image mappings.
2. Add optional `image_spool` to `EpisodeSavePayload`.
3. Allow the existing parallel encoder to consume a per-camera frame source.
4. Remove raw transport files after successful encoding and before validation
   and atomic publication.
5. Run:

   ```bash
   python3 -m pytest -q tests/test_episode_serialization.py
   ```

## Task 3: Replace the thread saver with a spawned process

**Files:**

- Modify: `aloha/async_save_worker.py`
- Modify: `tests/test_async_save_worker.py`

1. Add failing tests for a distinct PID, bounded capacity, ordinary save
   failure, abnormal child exit, drain, and shutdown.
2. Replace callable jobs with picklable payload jobs.
3. Start one explicit `spawn` process and a result/liveness monitor thread.
4. Keep only lightweight ownership information in the parent after send.
5. Run:

   ```bash
   python3 -m pytest -q tests/test_async_save_worker.py
   ```

## Task 4: Integrate spooling into the recorder

**Files:**

- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_current_pose_recorder_integration.py`
- Modify related source-contract tests if their old lambda/thread assumptions
  intentionally changed.

1. Create a unique writer per attempt and spool the initial, teleoperation,
   and optionally retained return-to-start timesteps as they are collected.
2. Discard retry/no-save spools.
3. Seal the accepted prefix at `len(actions)`, submit the data-only job, then
   clear parent attempt buffers.
4. Preserve current trigger handoff, terminal save, artifact, staging, claim,
   validation, overwrite, and publication behavior.

## Task 5: Verify and integrate

While collection is active, run only isolated low-priority focused tests and
syntax/diff checks. After the user confirms collection has stopped:

1. Run all focused recorder/save tests in the project runtime.
2. Run the full valid suite:

   ```bash
   python3 -m pytest -q tests
   ```

3. Review the complete diff for ownership races, cleanup gaps, payload
   picklability, and behavior compatibility.
4. Commit the isolated branch.
5. Fast-forward `hxz` only after tests and explicit confirmation.
6. Perform a controlled recorder restart and a short live follower-latency
   verification only with separate robot-operation confirmation.
