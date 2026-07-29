# Async Save and Current-Pose Rearm Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Save accepted ALOHA episodes in a bounded background worker with parallel GPU-capable MP4 encoders, while allowing the next teleoperation cycle to rearm safely at the previous stop pose without returning HOME.

**Architecture:** The robot session and episode saver use independent state machines. A single bounded save worker owns one accepted episode at a time; four camera feeder threads invoke explicit FFmpeg H.264 encoders in parallel, preferring NVENC and falling back to libx264. A pure current-pose rearm controller detects a deliberate dual-gripper open-to-close edge and rejects leader/follower joint mismatches before restoring the existing teleoperation modes.

**Tech Stack:** Python 3.10, threading/queue, concurrent.futures, FFmpeg, NumPy, h5py, pytest.

---

### Task 1: Bounded background save worker

**Files:**
- Create: `aloha/async_save_worker.py`
- Test: `tests/test_async_save_worker.py`

- [ ] Write tests proving that submission returns before a blocked job finishes, at most one job is in flight, failures are latched, and shutdown drains accepted work.
- [ ] Run `python3 -m pytest -q tests/test_async_save_worker.py` and confirm import/behavior failures.
- [ ] Implement `SaveJob`, `SaveWorker`, `submit`, `raise_if_failed`, `drain`, and `shutdown` with one non-daemon worker thread and a single capacity semaphore.
- [ ] Re-run the focused tests and confirm they pass.

### Task 2: Parallel FFmpeg video encoding

**Files:**
- Create: `aloha/video_encoding.py`
- Test: `tests/test_video_encoding.py`

- [ ] Write tests for RGB frame validation, FFmpeg command construction, NVENC probe fallback, four-camera parallel execution, and failure cleanup.
- [ ] Run `python3 -m pytest -q tests/test_video_encoding.py` and confirm expected failures.
- [ ] Implement an explicit `h264_nvenc` probe, `libx264` fallback, raw `rgb24` FFmpeg writer, and `ThreadPoolExecutor` camera fan-out.
- [ ] Run focused tests plus a temporary synthetic-frame FFmpeg integration test; validate frame count with OpenCV.

### Task 3: Current-pose rearm safety state machine

**Files:**
- Create: `aloha/current_pose_rearm.py`
- Test: `tests/test_current_pose_rearm.py`
- Modify: `aloha/record_trigger.py`
- Test: `tests/test_record_trigger.py`

- [ ] Write tests proving the detector requires both grippers to open before both close, applies debounce samples, resets after rejection, and computes wrapped joint error for continuous joints.
- [ ] Write trigger tests proving an accepted save handoff clears the stop event before physical publication.
- [ ] Run focused tests and confirm expected failures.
- [ ] Implement `DualGripperRearmDetector`, leader/follower pairing, joint-alignment reporting, and the handoff transition.
- [ ] Re-run focused tests and confirm they pass.

### Task 4: Episode serialization boundary

**Files:**
- Create: `aloha/episode_serialization.py`
- Test: `tests/test_episode_serialization.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] Write tests for camera-name mapping, HDF5 metadata, video filename references, atomic staging publication, and invalid-output cleanup.
- [ ] Run focused tests and confirm expected failures.
- [ ] Move accepted-attempt serialization into a pure save job that writes videos in parallel, writes HDF5, validates all outputs, and publishes only after validation.
- [ ] Keep diagnostic artifacts and `StagedEpisode` ownership inside the job after successful handoff.
- [ ] Re-run focused tests and existing episode storage/validation tests.

### Task 5: Recorder integration

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `README.md`
- Test: `tests/test_current_pose_recorder_integration.py`

- [ ] Write source/integration tests proving HOME is used only on the first normal episode, successful stop holds the current pose, the next episode waits for open-to-close rearm, alignment is checked before `restore_teleop_modes`, the foot pedal remains the recording trigger, and saver failures fail closed.
- [ ] Run the focused test and confirm expected failures.
- [ ] Add mutable runtime session state, create one process-lifetime `SaveWorker`, transfer accepted attempts to it, acknowledge the trigger handoff, and return `CONTINUE_NEXT_EPISODE` without waiting for encoding.
- [ ] Add `--return-home-between-episodes`, `--video-encoder`, `--rearm-max-joint-error-rad`, and `--rearm-debounce-samples`; default to current-pose rearm and automatic NVENC selection.
- [ ] Document the new operator flow and required Docker NVIDIA variables.
- [ ] Re-run focused tests.

### Task 6: Verification and integration

**Files:**
- All files above.

- [ ] Run `python3 -m pytest -q tests` in the 103 ROS/Interbotix container environment.
- [ ] Run `python3 -m compileall -q aloha scripts/record_episodes_copy.py`.
- [ ] Run a no-robot synthetic episode save using four 640×480 RGB streams and verify every MP4 frame count and HDF5 reference.
- [ ] Review `git diff --check`, `git status --short`, and the complete diff; confirm no collection data or unrelated files changed.
- [ ] Copy only reviewed implementation files from the isolated worktree back to `/home/eii/aloha-2.0` and rerun the full test suite there.
