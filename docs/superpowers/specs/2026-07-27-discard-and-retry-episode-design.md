# Discard and Retry Episode Design

## Goal

Add a terminal `d` command that discards the current recording attempt, returns
the robots to the selected episode start pose, and waits for the next first `b`
without exiting the recorder or restarting ROS, cameras, the foot pedal, or the
keyboard listener.

## Operator semantics

The command applies only while an episode is actively recording:

```text
b -> start attempt
d -> discard attempt, return to the same start pose, wait for b
b -> start a fresh attempt using the same episode number
b -> return to start, save, and exit as before
```

`d` is a terminal key, so it must be typed in the terminal attached to
`record_episodes_copy.py`. The physical pedal continues to emit only `b`.

The complete command contract is:

| Command | Current data | Robot action | Recorder exits |
| --- | --- | --- | --- |
| first `b` | begin recording | follower follows | no |
| second `b` | save | return to start | yes |
| `d` | discard | return to the same start pose, then wait for `b` | no |
| `m` | save | sleep | yes |
| `s` | discard | sleep | yes |
| `r` | save | keep final pose | yes |

`d` before recording, during a discard-return motion, after the second `b`, or
during final cleanup is ignored with a phase-specific message. During a
discard-return motion, `b`, `m`, `r`, and another `d` are ignored. `s` remains an
emergency no-save exit and may unwind into the existing safe sleep cleanup.

## Approaches considered

### A. Inner attempt loop in one robot environment (recommended)

Create the robot environment, run the opening ceremony, select the start pose,
and validate cameras once. Run each recording attempt inside an inner loop.
`d` returns from only the attempt, clears its data and artifacts, resets the
episode controller, and starts the next attempt in the same environment.

This preserves live ROS subscriptions and robot objects, minimizes latency, and
matches the requirement that collection should continue immediately.

### B. Return from `capture_one_episode()` and call it again

This appears smaller, but the current function owns `robot_shutdown()` and sleep
cleanup in its `finally`. Supporting retry would require conditional teardown and
then reconstructing ROS, cameras, and robot objects for every discarded attempt.
That adds latency and repeats the lifecycle bugs this change is intended to avoid.

### C. Exit and respawn the recorder process

A wrapper could discard and restart the command with the same episode index. It
would be operationally slow, would re-run camera and robot initialization, and
would make terminal and pedal ownership more fragile. It does not satisfy the
single-process continuation requirement.

Approach A is selected.

## State model

Extend the recording trigger controller with explicit phases:

```text
WAITING_FOR_B
    b -> RECORDING

RECORDING
    b -> RETURNING_TO_SAVE
    d -> RETURNING_TO_RETRY

RETURNING_TO_RETRY
    retry completed -> WAITING_FOR_B

RETURNING_TO_SAVE
    save/cleanup -> process exit
```

The controller owns the phase transition and a new
`DISCARD_AND_RETRY_EVENT`. Its `handle_d()` and `complete_retry()` methods run
under the same lock already used for pedal and keyboard `b`, preventing races
between a pedal press and terminal `d`.

Process-level no-save/save events remain owned by `SafeStopController`. No-save
always dominates. The episode controller treats process stop events as terminal
and rejects new `b` or `d` transitions.

## Capture lifecycle

`capture_one_episode()` continues to own one ROS environment and one final
episode number. It is split conceptually into:

1. **Session setup:** create the node/environment, start robots, select one start
   pose, run the opening ceremony, reset the environment, and validate cameras.
2. **Attempt loop:** wait for `b`, allocate fresh in-memory buffers and a fresh
   diagnostic artifact, then sample.
3. **Discard path:** on `d`, stop diagnostics, command the existing
   `_return_to_start_position()` using the same selected pose, discard all
   returned and recorded samples, delete only the owned attempt artifact, reset
   the episode controller, and continue waiting for `b`.
4. **Save path:** on the second `b`, keep the existing return-data option, stop
   diagnostics, commit the diagnostic artifact, assemble videos/HDF5, then run
   normal final cleanup.
5. **Process exit path:** `s`, `m`, `r`, Ctrl+C, errors, or a successful save leave
   the attempt loop and use the existing sleep/shutdown semantics.

The selected fixed or random start pose is chosen once for the session and reused
after every `d`. The final `dataset_name` is also chosen once, so discarded
attempts neither consume nor skip episode numbers.

## Attempt artifacts

The existing diagnostic worker appends directly to
`episode_N/motor6_diagnostics.jsonl`, which would retain discarded samples and
create the final episode directory too early.

Introduce an `AttemptArtifact` helper that:

- creates a unique hidden temporary diagnostic file under `dataset_dir`;
- exposes that exact path to the diagnostic thread;
- deletes only that owned path on discard/no-save;
- moves it atomically to `episode_N/motor6_diagnostics.jsonl` only when the
  attempt is committed for saving;
- is idempotent under repeated cleanup.

MP4 and HDF5 generation remains after an attempt is accepted for saving, so `d`
cannot create either output. The final episode directory is not created by a
discarded attempt.

## Error handling

- If return-to-start fails during `d`, do not declare the recorder ready for the
  next attempt. Escalate to the existing no-save safe sleep exit.
- Always stop and join the diagnostic thread before deleting or committing its
  artifact.
- If artifact cleanup fails, report the exact owned path and exit through safe
  no-save cleanup instead of mixing attempts.
- `s` remains authoritative during recording or discard return.
- Keyboard and pedal listener lifetimes remain process-scoped and are unchanged.

## Verification

Automated tests must cover:

1. `b -> d -> complete_retry -> b -> b` state transitions;
2. `d` ignored outside `RECORDING`;
3. concurrent `b` and `d` produce exactly one transition;
4. `b/m/r/d` rejected during `RETURNING_TO_RETRY`, while `s` remains available;
5. discarded attempt buffers are not reused;
6. attempt diagnostics are deleted on discard and atomically committed on save;
7. the same episode number and start pose are reused after retry;
8. no HDF5 or MP4 path is created by the discard path;
9. existing pedal, trigger, safe-stop, PTY, and full test suites remain green.

Real-hardware verification is a separate, explicitly authorized step after the
implementation passes offline review.
