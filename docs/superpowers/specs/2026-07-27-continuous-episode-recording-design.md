# Continuous Episode Recording Design

**Date:** 2026-07-27
**Branch:** `hxz-continuous-episodes`
**Status:** Revised architecture approved; pending written review

## Goal

Keep `record_episodes_copy.py` running after a normal foot-pedal `b` save so
operators can record multiple numbered episodes in one process. A successful
save advances to the next available episode index and waits for the next `b`.
Explicit `m`, `s`, or `r` commands end the process with deterministic save and
sleep behavior.

## Why the Original Design Was Rejected

The first implementation loop called `capture_one_episode()` repeatedly. Each
call created an Interbotix global node and unconditionally called
`robot_shutdown()`. The Interbotix Humble node is a process-level singleton;
shutdown does not make a second global-node creation valid. The second episode
would therefore fail before capture began.

The first implementation also decided to skip sleep before atomically
arbitrating a concurrent `m`, `s`, or `r`. An `s` arriving during file writes
could cause the process to exit without the requested sleep. Episode cleanup
also permanently marked `SafeStopController` as cleaning up, making later
commands unusable.

The revised design makes robot lifecycle, command arbitration, and data
publication explicit session responsibilities.

## Architecture

### Process-Scoped Runtime

Create the Interbotix global node, environment, robot objects, and camera
subscriptions exactly once. Call `robot_startup()` once before the first
episode and `robot_shutdown()` exactly once during final process cleanup.

The trigger socket, foot-pedal listener, keyboard listener, and
`SafeStopController` are also process-scoped. A successful episode does not
destroy them or put the safe-stop controller into its permanent cleanup state.

Final cleanup order is:

```text
stop accepting new commands
-> finish or join any active motion/diagnostic worker
-> execute sleep unless the final outcome explicitly skips it
-> robot_shutdown()
-> join listener threads
```

### Episode-Scoped Capture

Each episode cycle owns only:

- the selected episode index and start pose;
- fresh timestep, action, timing, and image buffers;
- an owned staging directory and diagnostic artifact;
- per-episode diagnostics and return-to-start workers.

The episode cycle reuses the process-scoped environment and robots. It never
creates the global node, calls `robot_startup()`, runs final sleep, calls
`robot_shutdown()`, or permanently closes process-level command handling.

`d` discards only the current attempt, returns to the same start pose, and
reuses the same episode index.

### Session Coordinator

Extract a hardware-independent coordinator with explicit results:

```text
CONTINUE_NEXT_EPISODE
EXIT_SAVE_AND_SLEEP
EXIT_DISCARD_AND_SLEEP
EXIT_SAVE_WITHOUT_SLEEP
EXIT_FAILURE_AND_SLEEP
```

The coordinator receives a validated staging artifact and resolves the final
episode action while holding `_COMMAND_LOCK`. It is the only component allowed
to:

- arbitrate normal `b` completion against `m`, `s`, and `r`;
- publish or discard the staging artifact;
- call `complete_save()`;
- authorize allocation of the next episode;
- choose whether final sleep is required.

The lock protects the decision and the short atomic publication step. Lengthy
HDF5/MP4 writes and validation occur outside the lock.

## Input Semantics

| Input | Current episode | Sleep | Process |
| --- | --- | --- | --- |
| First `b` | Start recording | No | Continue |
| Second `b` | Return, validate, publish | No | Allocate next index and wait |
| `d` | Discard attempt and return | No | Reuse index and wait |
| `m` | Validate and publish | Yes | Exit |
| `s` | Discard unpublished staging data | Yes | Exit |
| `r` | Validate and publish | No | Exit |

Extra `b` events during return, write, validation, or publication are ignored.
They never auto-start the next episode.

If the configured maximum timestep count is reached without an explicit
second `b`, the current episode is saved, the robot sleeps, and the process
exits. It does not silently open another episode.

## Trigger State Machine

Normal pedal operation remains:

```text
WAITING_FOR_B
  -> b
RECORDING
  -> b
RETURNING_TO_SAVE
  -> return, write, validate
  -> atomic session finalization
WAITING_FOR_B
```

`RecordingTriggerController.complete_save()` is valid only in
`RETURNING_TO_SAVE` with no process-stop event. It clears
`recording_started` and `return_to_start`, then enters `WAITING_FOR_B`.

The coordinator and trigger controller share `_COMMAND_LOCK`. Whichever of
normal completion, `m`, `s`, or `r` wins the lock determines one complete
outcome; mixed outcomes are forbidden.

## Atomic Stop Arbitration

After staging data validates, the coordinator acquires `_COMMAND_LOCK` and
chooses exactly one outcome:

1. `STOP_NO_SAVE_EVENT` set by `s`:
   discard the owned staging artifact, require sleep, and exit.
2. `STOP_AND_SAVE_EVENT` set by `m`:
   publish the staging artifact, require sleep, and exit.
3. `STOP_AND_SAVE_EVENT` plus `SKIP_SLEEP_EVENT` set by `r`:
   publish the staging artifact, skip sleep, and exit.
4. Normal `RETURNING_TO_SAVE`:
   publish, call `complete_save()`, and continue only if both succeed.
5. Invalid state or publication failure:
   do not open another episode; require sleep and exit as failure.

Stop commands received before this lock acquisition participate in the current
episode. Commands received after the coordinator commits a normal continuation
apply to the next episode. The coordinator resets only episode-level trigger
events; process-stop events remain authoritative until final cleanup.

## Staging, Reservation, and Publication

Never write directly into the final `episode_N/` destination. Create a unique,
owned staging directory in the dataset directory. A per-index claim is created
with exclusive filesystem creation before hardware capture begins.

Index selection treats all of these as occupied:

- `episode_N/`;
- legacy `episode_N.hdf5`;
- another live `episode_N` claim;
- dangling symbolic links or wrong-kind directory entries at those paths.

If a claim collision occurs, release nothing owned by another process, select
the next available index, and retry before recording starts.

After validation, publication occurs under the dataset lock and
`_COMMAND_LOCK`:

1. recheck final directory and legacy-file identities;
2. atomically rename the owned staging directory to `episode_N/`;
3. remove the owned claim;
4. report the episode as committed.

On failure or `s`, delete only the unique staging directory and claim created
by this process. Never delete or overwrite an unowned final path.

The first explicitly requested `--episode_idx` retains the existing confirmed
overwrite behavior. Automatic successor episodes never inherit overwrite
authority.

## Data Validation

Continuation is authorized only after behavioral validation:

- reopen HDF5 and confirm required datasets exist;
- confirm action and observation lengths equal the captured timestep count;
- confirm camera metadata and expected array shapes are present;
- confirm each required MP4 exists, is non-empty, opens successfully, and
  yields at least one readable frame;
- confirm the optional diagnostic artifact has stopped and is ready to publish.

Any validation error yields `EXIT_FAILURE_AND_SLEEP`. It does not advance the
episode index or publish the staging directory.

## Episode Numbering

- Without `--episode_idx`, choose the first collision-free index.
- With `--episode_idx N`, begin at `N` after the existing overwrite prompt.
- After a successful normal `b` publication, search upward from
  `current_index + 1`.
- Existing directories, legacy files, claims, and lexical path entries are
  skipped and logged.
- `d` does not change the index.
- `m`, `s`, `r`, validation failure, and finalization failure do not allocate a
  successor because the process exits.

## Failure Handling

- Mode, torque, gravity-compensation, return, validation, publication, or
  controller-reset failure is fail-closed and ends with sleep.
- A motion worker is always joined before episode cleanup or final shutdown.
- A diagnostic worker is stopped before staging data is discarded or
  published.
- Partial staging data is never exposed as a final episode.
- A second global Interbotix node is never created.
- `SafeStopController.begin_cleanup()` is called only for final process
  cleanup, not after a continuing episode.
- Final sleep executes exactly once unless `r` is the winning outcome.

## Testing

### Pure Coordinator Tests

Use fake capture results, fake publication, and fake lifecycle callbacks to
cover:

1. two successful episodes in one process with one startup and one shutdown;
2. normal `b` publication, `complete_save()`, index advance, and next wait;
3. extra `b` during finalization ignored;
4. `s` before and during finalization discards staging, sleeps, and exits;
5. `m` publishes, sleeps, and exits;
6. `r` publishes, skips sleep, and exits;
7. a failed `complete_save()` sleeps and exits;
8. validation or publication failure sleeps, does not publish, and does not
   advance;
9. the safe-stop controller accepts commands during episode two;
10. `d` reuses the same index and process-scoped runtime;
11. maximum-timestep completion saves, sleeps, and exits.

### Artifact Tests

Use temporary directories and generated minimal HDF5/video fixtures to cover:

1. exclusive claims and collision retry;
2. final-directory, legacy-file, dangling-link, and wrong-kind collisions;
3. validation rejects missing datasets, inconsistent lengths, empty MP4, and
   unreadable MP4;
4. atomic publication exposes only complete final episodes;
5. cleanup removes only owned staging and claims.

### Integration and Hardware Tests

The full existing pytest suite, syntax checks, and independent code review must
pass before hardware testing.

Real-hardware verification remains separate:

1. one process creates the robot runtime once;
2. pedal `b` starts and ends `episode_N`;
3. the program publishes it and waits for the next `b`;
4. a later `b` starts `episode_N+1`;
5. `d` discards and reuses the current index;
6. `s` from the second episode sleeps and safely exits.

## Non-Goals

- No shell supervisor or automatic process relaunch.
- No direct reset of Interbotix private global variables.
- No redesign of the remote foot-pedal transport.
- No change to the final HDF5 schema or camera naming.
- No automatic overwrite of successor episodes.
- No recorder start or robot movement during implementation.
