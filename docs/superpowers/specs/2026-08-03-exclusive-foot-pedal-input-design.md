# Exclusive Foot-Pedal Input Design

## Problem

The PCsensor foot switch identifies as a Linux USB keyboard and emits
`KEY_B`. On machine 103, both Xorg and the recorder open the same
`/dev/input/event3` device. The recorder receives the pedal press through
`FootPedalListener`, while Xorg independently forwards the same `b` to the
currently focused desktop field. This disrupts the 103 operator during data
collection.

The current behavior is not synthetic key injection: no xdotool, ydotool, or
desktop automation service is involved. It is shared consumption of one
kernel input device.

## Goals

- During recorder operation, pedal presses reach only the recorder and never
  the desktop session.
- Preserve manual `b` input from the recorder terminal as a backup trigger.
- Fail closed before robot runtime creation if the pedal cannot be opened and
  exclusively grabbed.
- If the pedal fails after startup, request the existing authoritative
  no-save safe-stop flow and exit.
- Release the exclusive grab on every normal, rollback, and process-exit path.
- Keep the current trigger controller, recording semantics, robot safety
  behavior, socket trigger, and debounce behavior unchanged.

## Non-Goals

- Do not install a host foot-pedal daemon or inject keys into a background
  terminal.
- Do not add a permanent `LIBINPUT_IGNORE_DEVICE` udev policy.
- Do not change the physical pedal firmware or remap its `KEY_B` code.
- Do not change episode start/stop semantics, robot motion, or safe-sleep
  targets.
- Do not restart the currently running recorder as part of code deployment.

## Selected Approach

Use Linux `EVIOCGRAB` inside `FootPedalListener` for the lifetime of the
recorder. The listener opens only the configured pedal event path, obtains an
exclusive grab synchronously, and then starts its reader thread.

Alternative approaches were rejected:

- A udev `LIBINPUT_IGNORE_DEVICE=1` rule permanently hides the pedal from the
  desktop but requires privileged host deployment and device re-enumeration.
- A dedicated host relay daemon adds systemd, SSH/container transport, and
  reconnection lifecycle without benefit for a pedal physically attached to
  the recorder host.

## Architecture and Data Flow

Startup becomes:

```text
record_episodes_copy.py
  -> FootPedalListener.__enter__
  -> open configured event path (nonblocking, read-only)
  -> EVIOCGRAB(1)
  -> start reader thread using the already-grabbed descriptor
  -> create recorder runtime and enter the continuous session
```

Successful pedal input becomes:

```text
PCsensor KEY_B
  -> exclusively grabbed event descriptor
  -> FootPedalEventDecoder
  -> _handle_b_trigger("foot-pedal")
  -> existing RecorderCommandCoordinator
```

Xorg keeps its existing open descriptor but does not receive events while the
grab is active. The terminal keyboard uses a separate PTY and remains fully
functional, including manual `b` and safety keys.

## Component Changes

### `aloha/local_pedal.py`

- Add a focused `FootPedalUnavailable` exception.
- Make initial device open and grab synchronous in `start()` so context entry
  can fail before robot runtime creation.
- Keep the grabbed descriptor as listener-owned state and give the reader
  thread that descriptor instead of opening independently.
- Inject open/read/close/wait and grab/release operations so device-free tests
  never issue a real ioctl.
- Invoke a supplied fatal-error callback at most once for post-start read,
  disconnect, or device integrity failures.
- Do not retry or reopen after a runtime failure. A fresh recorder process is
  required after the device is repaired.
- Explicitly release the grab before closing the descriptor. Closing remains
  the kernel fallback if explicit release fails.
- Make repeated `close()` calls harmless.

### `aloha/safe_stop.py` and `aloha/command_coordinator.py`

- Add a source-labelled, authoritative no-save request that reuses the
  existing event mutation, main-thread wakeup, sleep recovery, and
  `UNSAFE_HOLD` behavior.
- Preserve `request_from_s()` as a compatibility wrapper so terminal `s`
  behavior and existing callers do not change.
- Keep all robot APIs on the existing main-thread cleanup path. The pedal
  thread only requests a stop.

### `scripts/record_episodes_copy.py`

- Pass a fatal-error callback to `FootPedalListener`.
- On a runtime pedal failure, log the device error once and request the
  source-labelled no-save safe stop.
- Keep the pedal context outside the continuous session so the grab remains
  active throughout robot cleanup and `UNSAFE_HOLD`, and releases only after
  the safety flow finishes.
- Preserve the keyboard listener and Unix trigger socket unchanged.

## Failure Behavior

### Startup failure

If open or `EVIOCGRAB(1)` fails, the listener closes any acquired descriptor
and raises `FootPedalUnavailable` with the configured path and operating-system
cause. The recorder exits nonzero before creating a robot runtime. It must not
continue in shared-input mode.

### Runtime failure

EOF, read error, wait error, or another terminal device failure invokes the
fatal callback once. The recorder requests a no-save safe stop, returns every
required arm to its verified sleep state, verifies torque off, and exits. If
recovery cannot be verified, existing `UNSAFE_HOLD` behavior remains
authoritative.

### Cleanup failure

Explicit ungrab errors are logged, but descriptor close is always attempted.
The kernel releases an exclusive grab when the owning descriptor or process
closes. Cleanup errors must not bypass robot safe-stop verification.

## Logging

Operator-visible messages distinguish lifecycle stages:

```text
[foot-pedal] exclusive device acquired: PATH
[foot-pedal] exclusive device unavailable; refusing recorder startup: REASON
[foot-pedal] runtime device failure; requesting no-save safe stop: REASON
[foot-pedal] exclusive device released: PATH
```

No raw input events or user desktop contents are logged.

## Testing

All automated tests are device-free and dependency-injected.

Unit tests cover:

- synchronous open and grab before `start()` returns;
- no reader thread when initial open or grab fails;
- descriptor rollback when grab fails;
- decoder and debounce behavior remains unchanged;
- explicit ungrab and close on normal shutdown;
- close remains idempotent;
- runtime EOF/read/wait failures invoke the fatal callback exactly once;
- no reopen or background retry follows a runtime failure;
- existing terminal `s` behavior delegates to the generic no-save request;
- a pedal failure uses the same no-save event and main-thread wakeup path;
- recorder source wiring retains manual keyboard `b` and the trigger socket.

Regression runs the complete formal `tests/` suite inside the existing
device-free Docker test environment, with the repository mounted read-only.

## Deployment and Acceptance

The change is committed to `hxz` only after device-free tests pass. The active
recorder process keeps its already imported code and is not restarted during
deployment.

Real acceptance requires a separately confirmed safe recorder stop and fresh
start. Acceptance checks:

1. Recorder logs successful exclusive acquisition.
2. With an unrelated desktop text field focused, pressing the pedal does not
   insert `b`.
3. The recorder receives exactly one trigger per debounced pedal press.
4. Manual keyboard `b` in the recorder terminal still works.
5. Recorder exit releases the grab and leaves no stale listener process.
6. A controlled startup test with the pedal unavailable fails before robot
   runtime creation.

Real-device acceptance must not be performed while an episode is being
recorded or without operator confirmation that the robot is safe to stop.
