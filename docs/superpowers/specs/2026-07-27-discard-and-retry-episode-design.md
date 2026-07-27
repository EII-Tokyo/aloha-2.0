# Discard and Retry Episode Design

## Goal

Add a terminal `d` command that discards the current recording attempt and
returns the robots to the selected episode start pose without exiting the
recorder or restarting ROS, cameras, the foot pedal, or the keyboard listener.
After the return, `b` start mode waits for the next first `b`; the default
`gripper` start mode automatically begins a fresh attempt.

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
| `d` | discard | return to the same start pose, then wait for `b` or auto-start in `gripper` mode | no |
| `m` | save | sleep | yes |
| `s` | discard | sleep | yes |
| `r` | save | keep final pose | yes |

`d` before recording, during a discard-return motion, after the second `b`, or
during final cleanup is ignored with a phase-specific message. During a
discard-return motion, `b`, `m`, `r`, and another `d` are ignored. `s` remains
the authoritative no-save exit in both `RETURNING_TO_RETRY` and
`RETURNING_TO_SAVE`: it immediately cancels pending save state but defers waking
the main thread until the in-flight return motion has completed. Cleanup then
continues through the existing safe sleep path.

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
`DISCARD_AND_RETRY_EVENT`. One injected `threading.RLock` is shared by
`RecordingTriggerController`, `SafeStopController`, and
`RecorderCommandCoordinator`. The coordinator performs phase checks and event
mutations atomically for pedal/keyboard `b`, terminal `d`, `m`, `r`, and `s`,
preventing a trigger from racing a process-level stop command.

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
   `_return_to_start_position()` using the same selected pose, join the return
   worker, and restore the teleoperation modes while the controller is still in
   `RETURNING_TO_RETRY`. Only after restoration succeeds, discard all returned
   and recorded samples, delete only the owned attempt artifact, complete the
   retry transition, reset the environment timestep, and either wait for `b` or
   auto-start in `gripper` mode.
4. **Save path:** on the second `b`, keep the existing return-data option, stop
   diagnostics, assemble and validate videos/HDF5, then commit the diagnostic
   artifact into the accepted episode and run normal final cleanup.
5. **Process exit path:** `s`, `m`, `r`, Ctrl+C, errors, or a successful save leave
   the attempt loop and use the existing sleep/shutdown semantics.

The selected fixed or random start pose is chosen once for the session and reused
after every `d`. The final `dataset_name` is also chosen once, so discarded
attempts neither consume nor skip episode numbers.

Each return motion runs in a non-daemon worker. The main thread guarantees that
the worker is joined before attempt cleanup, sleep, ROS shutdown, or retry mode
restoration, including timeout and interrupt paths. After a successful discard
return, follower arm/gripper modes and torque plus leader gripper/arm
teleoperation modes are restored before the next attempt.

## Attempt artifacts

The existing diagnostic worker appends directly to
`episode_N/motor6_diagnostics.jsonl`, which would retain discarded samples and
create the final episode directory too early.

Introduce an `AttemptArtifact` helper that:

- creates a unique hidden temporary diagnostic file under `dataset_dir`;
- exposes that exact path to the diagnostic thread;
- deletes only that owned path on discard/no-save;
- moves it atomically to `episode_N/motor6_diagnostics.jsonl` only after every
  MP4 and the HDF5 file has been written and validated;
- is idempotent under repeated cleanup.

MP4 and HDF5 generation remains after an attempt is accepted for saving, so `d`
cannot create either output. The final episode directory is not created by a
discarded attempt. `EpisodeIndexDecision` separately records permission to
proceed and explicit authority to replace an existing episode; a newly absent
path never implicitly grants overwrite authority.

## Error handling

- If return-to-start fails during `d`, do not declare the recorder ready for the
  next attempt. Escalate to the existing no-save safe sleep exit.
- Always stop and join the diagnostic thread before deleting or committing its
  artifact. Diagnostic interval waits are interruptible, and the worker checks
  its stop event between every bounded register read.
- If artifact cleanup fails, report the exact owned path and exit through safe
  no-save cleanup instead of mixing attempts.
- `s` remains authoritative during recording and both return phases, while
  never interrupting an active robot return motion.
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
9. `gripper` mode automatically begins a fresh attempt after retry;
10. both return phases defer `s` wakeup until the non-daemon motion thread is
    joined, while no-save state is set immediately;
11. teleoperation modes are restored before retry and diagnostic sampling is
    interruptible;
12. overwrite authority is distinct from permission to proceed;
13. existing pedal, trigger, safe-stop, PTY, and full test suites remain green.

Real-hardware verification is a separate, explicitly authorized step after the
implementation passes offline review.

## Hardware-test correction: bounded return preparation

The first real `d` test exposed a second failure mode before the motion worker
starts. The optional motor diagnostic worker was issuing hundreds of register
service requests per second across four robots, including current-related
registers that the `aloha_wx250s` leader motors do not expose. After `d` stopped
sampling, a return-preparation operating-mode request entered the congested SDK
service path. The Interbotix helper waited for its future without a timeout, so
the controller remained in `RETURNING_TO_RETRY` indefinitely and no return
motion began.

The correction uses three defenses:

1. Motor diagnostics are opt-in instead of enabled by default. When explicitly
   enabled, their default rate is reduced and leader sampling omits
   `Present_Current`, `Current_Limit`, and `Goal_Current`; follower sampling
   retains those registers because `aloha_vx300s` supports current telemetry.
   A timed-out diagnostic future is cancelled so it cannot accumulate as stale
   work.
2. Return-preparation operating-mode and torque calls use the native
   Interbotix future plus `wait_until_future_complete(..., timeout_sec=...)`.
   An unfinished or failed future raises a descriptive exception. No detached
   wrapper thread is used because Python cannot safely cancel a thread that is
   blocked inside a hardware service.
3. Return preparation fails closed: the first mode or torque failure prevents
   creation of the motion worker, marks the attempt no-save, and leaves through
   the existing sleep cleanup. It must never print retry-ready or expose
   `WAITING_FOR_B` after a timeout.
4. Both the accepted-save pre-sleep preparation and final cleanup use the same
   bounded service wrappers. The external `sleep.py` command has a 30-second
   parent-process timeout so an unresponsive child cannot block recorder exit
   forever; timeout output explicitly states that the robot may not have reached
   its complete sleep pose.

Automated correction tests must prove that unfinished futures are cancelled and
raise within the bound, preparation failures prevent later motion setup,
leader/follower diagnostic register sets differ correctly, diagnostics default
to off, and the full existing suite remains green. Real-hardware verification
must use `--start-trigger b`, confirm `d` returns to the selected pose, and
confirm the discarded attempt does not create an episode.
