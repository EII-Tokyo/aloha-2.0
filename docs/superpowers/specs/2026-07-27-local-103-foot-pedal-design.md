# 103 Local Foot Pedal Design

## Status

Approved on 2026-07-27. This design supersedes the machine-101 relay path in
`2026-07-27-remote-foot-pedal-design.md`.

## Goal

Allow the PCsensor foot switch physically connected to machine 103 to start
and stop `record_episodes_copy.py` without terminal focus while preserving
manual terminal `b` input and the existing recorder command.

## Verified hardware

Machine 103 exposes the pedal as:

- USB device `3553:b001 PCsensor FootSwitch`;
- stable keyboard path
  `/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd`;
- current keyboard event node `/dev/input/event18`;
- one physical press as `EV_KEY`, `KEY_B` (48), value `1`, followed by value
  `0`.

The device is visible inside `aloha2-collect`. Machine 101 has no foot pedal
and is not part of the runtime path.

## Considered approaches

### Recorder-owned reader (selected)

`record_episodes_copy.py` owns a small Linux input reader thread for exactly
the stable PCsensor path. The thread forwards accepted `KEY_B` presses to the
same locked recording-state controller used by terminal and socket input.

This keeps one startup command, ties listener lifetime to recorder lifetime,
and adds no service or network dependency.

### Separate process inside the container

A second command could read the pedal and send the existing Unix-socket
trigger. This reuses the socket boundary but requires operators to supervise
two processes and creates an avoidable ordering failure.

### Host systemd service

A host service could read the pedal and enter the container with
`docker exec`. This works, but adds host permissions, deployment state, and a
service lifecycle even though the recorder container already sees the device.

## Runtime design

When `--start-trigger b` is active, the recorder:

1. checks the stable PCsensor keyboard path;
2. starts a daemon listener thread if the device is available;
3. reads native Linux `input_event` records without adding a Python package;
4. accepts only `EV_KEY`, code 48, value 1;
5. invokes the shared recording-state controller with command `b`.

Terminal input and the existing local Unix-socket trigger remain supported.
All three sources use the same lock and state transitions, so simultaneous
commands cannot race.

The operator command remains:

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b
```

No machine, ROS, robot, or Docker restart is required after deployment. The
currently running recorder process must be restarted once to load the new
code.

## Failure and shutdown behavior

- If the pedal path is absent or unreadable, the recorder prints a warning and
  continues with terminal and socket triggers.
- If the device disconnects, the listener closes the stale descriptor and
  retries the same stable path at a bounded interval; it never changes to an
  arbitrary event node.
- Releases, repeats, non-`KEY_B` keys, and non-key events are ignored.
- Listener shutdown is driven by an event, closes the descriptor, and joins
  with a bounded timeout during recorder cleanup.
- The disabled machine-101 relay is not started and is not required.

## Safe operator stop

The `s` hotkey means stop without saving, unwind the recorder, run the
existing sleep cleanup, and exit. It no longer sets the skip-sleep event.
The `r` hotkey remains the explicit save-and-skip-sleep operation.

Stopping has two phases:

1. a first direct `Ctrl+C` sets the no-save event and allows loops to leave
   normally;
2. a second `Ctrl+C` raises `KeyboardInterrupt` so a blocked main thread
   unwinds through `capture_one_episode()`'s existing `finally` block.

Because `s` is read by a helper thread, it first sets the no-save event and
then schedules the same escalated main-thread interrupt. The top-level entry
point suppresses the resulting `KeyboardInterrupt` only after the capture
cleanup and sleep path have run. This prevents an unresponsive native or ROS
wait from swallowing an unlimited number of stop requests.

Sleep remains owned by the existing capture `finally` block and therefore
runs at most once. Emergency external termination is not part of normal
operation.

## Testing

Unit tests use binary `input_event` records and fake descriptors to verify:

- a `KEY_B` press emits exactly one command;
- release, repeat, other keys, and other event types are ignored;
- fragmented reads are reassembled correctly;
- missing and disconnected devices retry without stopping recording;
- listener shutdown is bounded.

Integration tests verify that pedal, terminal, and socket commands share the
same recording-state controller. Final physical acceptance on machine 103 is:

1. restart `record_episodes_copy.py`;
2. press the pedal once and observe the start transition;
3. press it again and observe the stop/save transition;
4. verify the expected episode file was created.
