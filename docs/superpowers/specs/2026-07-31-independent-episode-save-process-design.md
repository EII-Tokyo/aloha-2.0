# Independent Episode Save Process Design

## Problem

The recorder currently transfers an accepted episode to a background Python
thread. That thread starts four camera encoder threads, converts every frame
with `numpy.ndarray.tobytes()`, writes four FFmpeg pipes, writes HDF5, validates
the result, and publishes the staging directory.

This avoids blocking on the full save call, but it does not isolate the robot
control loop from Python GIL contention, memory copies, allocator pressure, or
encoder orchestration. A typical 199-frame, four-camera episode contains about
700 MiB of raw RGB data. Passing that payload directly through a
`multiprocessing.Queue` would merely move the same large copy into the parent
queue feeder thread.

## Goals

1. Execute video encoding, HDF5 serialization, validation, and atomic
   publication in a persistent child process started with `spawn`.
2. Keep the object sent through the multiprocessing queue small and bounded;
   raw image arrays must never be pickled into the queue.
3. Preserve existing episode contents, camera naming, frame alignment,
   continuous-joint metadata, overwrite authority, validation, claims, and
   atomic publication.
4. Preserve bounded capacity: at most one accepted episode may be saving or
   queued with the current `capacity=1` configuration.
5. Propagate child save failures and abnormal child exits back to the recorder,
   rejecting later submissions and preserving fail-safe shutdown behavior.
6. Release the previous episode's parent-process memory immediately after a
   successful handoff.
7. Support discard/retry, return-to-start frames, terminal saves, diagnostic
   artifacts, and orderly shutdown.

## Non-goals

- This phase does not restart or modify the currently running recorder.
- It does not change robot commands, callback groups, DYNAMIXEL configuration,
  camera ROS settings, FFmpeg codec selection, or dataset schema.
- It does not make the recorder distributed across machines.
- It does not add multiple concurrent episode saves.

## Alternatives considered

### Send the full payload through a spawn-process queue

Rejected. `multiprocessing.Queue` pickles in a parent feeder thread. Hundreds
of MiB of images would still be copied under parent-process Python and allocator
load, preserving the failure mode we need to remove.

### Fork one process after every episode

Rejected. The recorder is a multithreaded ROS 2, CvBridge, NumPy, and h5py
process running Python 3.12 on the host. Forking after threads exist can inherit
locked runtime/library state and is not a safe production boundary.

### File-backed image spool plus persistent spawn worker

Selected. The control process writes frames incrementally into per-camera raw
spool files inside the owned staging directory. Accepted episodes send only
numeric observations, actions, spool descriptors, and ownership metadata to a
clean process created before the ROS runtime.

## Architecture

### 1. File-backed image spool

Add `aloha/episode_image_spool.py`.

An `EpisodeImageSpoolWriter` owns one unique hidden spool directory inside the
episode staging directory. On the first frame for each configured camera it
records:

- camera name;
- raw file path;
- frame shape;
- `uint8` dtype;
- contiguous row-major layout.

Every collected timestep appends the latest image for each camera in camera-map
order. The writer uses a contiguous buffer view and bounded `os.write` loops;
it does not call `ndarray.tobytes()` and does not retain historical image
arrays. Files are closed when the accepted attempt is sealed.

The immutable, picklable `EpisodeImageSpool` descriptor contains paths, shapes,
dtype strings, available frame count, and selected frame count. The child opens
each raw file with `numpy.memmap` and yields frames without loading the full
camera stream into Python memory.

The selected frame count preserves current alignment. The existing recorder
stores an initial observation before the first action and ultimately saves
`timesteps[:len(actions)]`; the spool follows the same order and exposes only
the first `len(actions)` frames.

### 2. Strip images from inter-process timesteps

When a timestep is accepted into an attempt:

1. append its images to the attempt spool;
2. replace the timestep observation's `images` mapping with an empty mapping;
3. keep qpos, qvel, effort, optional base velocity, reward, discount, and step
   type unchanged;
4. append the lightweight timestep to the existing attempt list.

The same helper handles the initial observation, normal teleoperation frames,
and optional return-to-start frames. Existing numeric data construction remains
unchanged.

Discarded attempts close and delete their unique spool. Accepted attempts seal
the spool and transfer the descriptor with the save payload.

### 3. Spool-aware video encoding

`EpisodeSavePayload` gains an optional `image_spool` field. Existing direct
serialization tests and callers may continue providing in-memory images with
`image_spool=None`.

`save_episode` chooses one of two frame sources:

- existing in-memory timesteps for compatibility;
- memmapped spool frames for the production recorder.

The existing FFmpeg command, four-camera parallelism, frame validation, output
names, and output validation stay unchanged.

After all videos have encoded successfully, the child deletes the raw spool
files before final validation and publication, so hidden transport files never
appear in a published episode. On any exception, the existing staging discard
also removes the spool.

### 4. Persistent spawn save worker

Refactor `aloha/async_save_worker.py`.

`SaveJob` becomes a picklable data object containing `name` and
`EpisodeSavePayload`; it no longer contains a lambda or arbitrary closure.

`SaveWorker` starts, during construction:

- one multiprocessing context using the explicit `spawn` method;
- one duplex multiprocessing pipe;
- one child process running a module-level worker function;
- one lightweight parent monitor thread for results and process liveness.

The recorder already constructs `SaveWorker` before creating the ROS runtime,
so the child starts without inherited ROS nodes, threads, CUDA contexts, or
open serial interfaces.

The parent sends the small job synchronously through the pipe, so pickling
errors are reported by `submit` instead of being hidden in a queue feeder
thread. The child receives a job, calls `save_episode(payload)`, and sends a small
success or failure record. It catches ordinary job exceptions, returns the
exception type/message and formatted traceback, and remains alive long enough
for the parent to perform orderly shutdown.

### 5. Capacity and state

The parent retains the existing bounded semaphore and pending count.

`submit`:

1. rejects a latched failure or closed worker;
2. acquires capacity with the existing optional timeout;
3. increments pending;
4. records the lightweight job as in-flight;
5. sends the small job descriptor through the pipe.

The monitor thread:

1. receives each result;
2. latches the first failure;
3. decrements pending;
4. notifies drain waiters;
5. releases capacity.

If the child exits while a job is pending, the monitor synthesizes a failure
containing the child exit code. The parent retains the lightweight in-flight
ownership descriptor and uses it to discard the staging directory/spool and
release the claim after abnormal child death. It then completes pending
accounting and wakes `drain`.

`shutdown` drains accepted work, sends a sentinel, joins the child and monitor,
and preserves the existing `raise_failure` behavior.

Expose `process_pid` for diagnostics/tests. `thread_ident` is removed because
save execution is no longer a thread contract.

### 6. Recorder integration

Update `scripts/record_episodes_copy.py` to:

- create one unique spool per attempt;
- route every stored timestep through the spool helper;
- discard the spool on retry/no-save cleanup;
- seal it at `len(actions)` for accepted saves;
- build `SaveJob(payload.dataset_name, payload)` without lambdas;
- preserve trigger handoff ordering and terminal-save behavior.

After `submit` succeeds, the parent clears the accepted attempt's timestep and
action lists. The child already owns serialized lightweight data and spool
paths, so the previous episode cannot remain retained by a local worker
variable.

## Ownership and cleanup

| State | Staging/claim owner | Spool owner | Cleanup |
|---|---|---|---|
| collecting | recorder attempt | recorder writer | discard attempt removes spool |
| sealed, before submit | recorder | recorder descriptor | submit failure keeps recorder cleanup authority |
| submit succeeded | child job | child job | child save or failure discards staging |
| published | final episode | none | raw spool removed before publish |
| child abnormal exit | parent in-flight record | parent descriptor | parent discards staging/spool and releases claim |

The parent must not delete a staging directory after successful submit.
Conversely, a failed `submit` must not silently abandon it.

## Error handling

- Frame shape, dtype, or camera-set changes within an attempt fail immediately
  with camera/frame context.
- Short raw spool files fail before FFmpeg starts.
- Missing spool files fail the child job and latch the save-worker failure.
- Queue serialization errors are detected by using only tested picklable data
  types, synchronous pipe send, and a spawn integration test.
- Child exceptions include the job name and child traceback in the parent
  `RuntimeError`.
- Child abnormal exit cannot leave `drain()` blocked indefinitely.
- Published episodes never contain raw transport files.

## Testing strategy

### Spool unit tests

- append several small frames for multiple cameras;
- reject dtype/shape/camera-set changes;
- seal a prefix and memmap exactly that frame count;
- discard removes files;
- raw files do not remain after successful save.

### Serialization integration

- save a small spooled episode through real CPU FFmpeg;
- compare its HDF5 arrays, video frame count, and filenames with the existing
  in-memory path;
- verify validation and atomic publication;
- verify failure discards staging and releases the claim.

### Spawn worker tests

- assert the executed PID differs from the caller PID;
- assert submit returns while a filesystem-gated job remains active;
- assert capacity remains bounded;
- assert ordinary child failure is latched with job context;
- assert abnormal child exit wakes drain with an exit-code failure;
- assert shutdown waits for accepted work and rejects later submissions.

All worker fixtures use tiny payloads, filesystem gates, independent temporary
directories, and an isolated ROS domain. No test connects to robot topics or
devices.

### Recorder integration tests

- normal capture stores lightweight timesteps and a matching spool;
- discard/retry removes the discarded spool and creates a fresh one;
- return-to-start frames preserve existing ordering;
- accepted handoff uses a picklable `SaveJob` without closures;
- parent buffers are released only after successful submit.

## Verification and rollout

While live collection is active:

- work only in `.worktrees/independent-save-process`;
- run only tiny focused tests with `nice`, constrained CPU affinity, and a
  non-production `ROS_DOMAIN_ID`;
- do not merge, restart, or run full/high-I/O tests.

After collection stops:

1. run focused spool/worker/serialization tests;
2. run the complete `tests/` suite;
3. inspect the complete diff and process cleanup paths;
4. fast-forward `hxz`;
5. start a fresh recorder under explicit operator confirmation;
6. record representative short and long episodes;
7. monitor follower source age, command gaps, save-process PID/CPU/RSS, spool
   cleanup, final files, and DYNAMIXEL/kernel errors.

Acceptance requires:

- follower source-age p95 remains below 50 ms during save;
- no follower command gap above 50 ms attributable to save;
- save execution PID differs from recorder PID;
- parent RSS does not retain the previous episode's raw images;
- saved episodes validate and contain no spool transport files;
- save failure and shutdown remain fail-safe.
