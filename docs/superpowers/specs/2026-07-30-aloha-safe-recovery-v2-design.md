# ALOHA Safe Recovery v2 Design

## Scope

This change hardens the ALOHA recorder and standalone sleep command after the
July 30 recovery incident on machine 103. It addresses five observed failure
modes:

1. a second `Ctrl+C` invalidated the recorder's ROS context before safe-sleep;
2. `s` retried recovery with the same invalid runtime;
3. standalone sleep required gravity-compensation services that were not
   launched;
4. follower sleep targets were outside the driver-reported joint limits;
5. multiple recovery processes overwrote one unowned safety-state file.

The implementation must not change recording, teleoperation, camera, episode
storage, or start-pose behavior.

## Confirmed Incident Evidence

- The recorder remained alive in `UNSAFE_HOLD`, but every in-process retry
  raised `RCLError` while creating ROS clients or timers.
- ROS 2 Humble on machine 103 supports
  `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`.
- The Interbotix helper forwards the same keyword arguments to both
  `rclpy.init()` and the Node constructor. Therefore signal options must be
  supplied by an explicit `rclpy.init()` call before creating the Interbotix
  node.
- Bringup used its default `use_gravity_compensation=false`, so neither leader
  exposed a `gravity_compensation_enable` service.
- Machine 103 does not use gravity compensation in the current collection
  workflow. Normal recorder cleanup and standalone sleep must therefore skip
  gravity-compensation service creation entirely.
- Both followers reported the same configured sleep pose and joint limits:

  | Joint | Sleep target | Driver limit |
  | --- | ---: | ---: |
  | shoulder | -2.05 | lower -1.850 |
  | elbow | 1.70 | upper 1.606 |
  | wrist_angle | -2.00 | lower -1.868 |

- The physically accepted folded follower pose observed on both arms was near
  `[0, -1.85, 1.61, 0, -1.684, 0]`.
- Three recovery-capable processes simultaneously wrote
  `/tmp/aloha_recorder_safety.json`.

## Approaches Considered

### A. Keep in-process recovery and add a fresh-process fallback

The recorder owns SIGINT/SIGTERM, preserves its ROS context during normal
cleanup, and continues to use the existing per-arm recovery code. If the
context is invalid, it refuses to reuse the runtime and delegates recovery to
a fresh process.

This is the selected approach. It fixes the observed fault with the smallest
change to the working recorder path and keeps independent recovery available.

### B. Always perform recovery in a child process

This provides stronger isolation, but it requires forwarding retry input,
coordinating recorder and child lifetimes, and proving that the recorder has
stopped every command source before the child takes ownership. It is a larger
behavioral change than required for this incident.

### C. Add a permanent recovery daemon

A daemon could own all safe-sleep operations independently of the recorder.
It would be the strongest long-term architecture, but introduces service
management, authentication, deployment, and compatibility work outside the
current scope.

## Architecture

### ROS signal ownership

Both `record_episodes_copy.py` and `sleep.py` initialize rclpy explicitly:

```python
if not rclpy.ok():
    rclpy.init(
        signal_handler_options=SignalHandlerOptions.NO,
    )
node = create_interbotix_global_node("aloha")
```

Only the application-installed Python handlers process SIGINT and SIGTERM.
The first interrupt requests a no-save safe stop. A second interrupt may
unblock the main thread, but must not call `rclpy.shutdown()`. Shutdown occurs
only after every required arm has reached a verified, torque-off safe state.

Before every in-process recovery and every `s` retry, the finalizer checks the
runtime context. An invalid context is a terminal condition for that runtime;
the code must never call Interbotix APIs with it.

### Fresh-process fallback

When the recorder reaches cleanup with an invalid context, it:

1. publishes `EXTERNAL_RECOVERY_REQUIRED`;
2. relinquishes the recovery lease;
3. starts one unbuffered `sleep.py` child with the same robot configuration
   and the known gravity-compensation state;
4. waits without shutting down the container;
5. accepts success only from the child recovery ID.

If the child reaches `UNSAFE_HOLD`, operator retry is sent to the child using
SIGUSR1. The parent recorder must not retry its old runtime.

The fallback launcher is dependency-injected so subprocess behavior is tested
without hardware.

### Single recovery lease

A new focused module owns an advisory lock at
`/tmp/aloha-safe-sleep.lock`. The lease contains:

- a generated `recovery_id`;
- owner PID;
- source (`recorder` or `standalone`);
- robot configuration;
- start wall-clock time.

Recorder recovery and standalone sleep must acquire the exclusive,
non-blocking lease before changing modes, torque, or positions. A second
recovery process fails closed and reports the current owner. The recorder
releases its lease before launching the external fallback.

### Structured safety state

The existing atomic replace behavior remains, but the payload becomes:

```json
{
  "schema_version": 2,
  "state": "UNSAFE_HOLD",
  "safe_to_stop": false,
  "recovery_id": "...",
  "owner_pid": 123,
  "source": "standalone",
  "context_ok": true,
  "updated_wall_time": "...",
  "updated_monotonic": 123.4,
  "robots": {
    "follower_left": {
      "status": "failed",
      "phase": "verify_sleep_pose",
      "reason": "...",
      "max_error_rad": 0.316,
      "torque_off_verified": false
    }
  }
}
```

Legacy top-level fields remain readable by the host wrapper during migration,
but `safe_stop_container.sh` requires schema v2, a live owner, matching
recovery ID, and `safe_to_stop=true` before stopping a container.

### Gravity-compensation behavior

Recovery receives an explicit `gravity_compensation_active` boolean.

- Recorder cleanup uses the recorder's existing CLI/config value.
- Standalone sleep defaults to `False` for machine 103.
- `--gravity-compensation-active` explicitly declares that the service must
  exist and be disabled.
- The existing `--skip-gravity-compensation` remains as a deprecated alias for
  the disabled state.

There is no auto-detection path. If gravity compensation is inactive, no
client is created, no service is awaited, and service absence is not an error.
If it is explicitly declared active, a missing or failed service keeps that
leader unsafe.

### Machine-specific safe sleep poses

Project robot configuration becomes the source of truth for safety poses.
Each arm may define a joint-name mapping under `safe_sleep_positions`.

For the two 103 followers, the initial calibrated target is the visually
accepted folded pose rounded inward from the observed hard-limit result:

```yaml
safe_sleep_positions:
  follower_left:
    waist: 0.0
    shoulder: -1.84
    elbow: 1.59
    forearm_roll: 0.0
    wrist_angle: -1.68
    wrist_rotate: 0.0
  follower_right:
    waist: 0.0
    shoulder: -1.84
    elbow: 1.59
    forearm_roll: 0.0
    wrist_angle: -1.68
    wrist_rotate: 0.0
```

Leaders may continue to use their model-provided sleep pose if it passes
validation.

Targets are resolved by joint name and validated before torque or motion:

- names must exactly match the arm group;
- every value must be finite;
- every value must lie inside the driver-reported limits with a 0.01 radian
  margin;
- pose length and joint ordering are derived from `group_info`.

Invalid targets produce a detailed per-joint failure before motion. The code
must not silently clamp targets.

### Verified torque-off

For each responsive arm, recovery performs:

1. bounded preparation and torque-on;
2. guarded move to HOME;
3. guarded move to the validated sleep target;
4. three fresh samples within the pose tolerance;
5. bounded torque-off for the arm group;
6. a 0.5 second settle window;
7. three additional fresh samples within a configurable settle tolerance.

Only then is the result `SLEPT_VERIFIED` with
`torque_off_verified=true`. If the arm drifts after torque-off, recovery marks
it failed and remains in `UNSAFE_HOLD`.

Recovery remains leader-first, then follower, with failures isolated per arm.

### Logging

Safety state transitions and per-arm results use unbuffered output or
`flush=True`. Standalone recovery also writes a bounded structured log at:

```text
/tmp/aloha-safe-sleep-<recovery_id>.log
```

The state JSON, not terminal output, is authoritative.

## Components and File Responsibilities

- `aloha/recovery_lease.py`: exclusive recovery ownership and metadata.
- `aloha/safety_state.py`: schema-v2 state serialization and compatibility
  parsing.
- `aloha/safe_sleep.py`: pose resolution, limit validation, guarded motion,
  torque-off, settle verification, and per-arm result phases.
- `aloha/safe_stop.py`: interrupt state machine and unsafe-hold retry routing.
- `aloha/interbotix_service.py`: bounded mode, torque, and optional
  gravity-compensation transitions.
- `scripts/record_episodes_copy.py`: explicit rclpy initialization, context
  gate, gravity state propagation, and external recovery fallback.
- `scripts/sleep.py`: lease ownership, explicit gravity state, unbuffered
  recovery, and SIGUSR1 retry.
- `scripts/safe_stop_container.sh`: schema-v2 ownership checks.
- `config/robot/aloha_stationary.yaml`: machine-specific named sleep poses.

## Error Handling

- An invalid ROS context never reaches an Interbotix operation.
- Failure to acquire the recovery lease performs no robot action.
- Missing feedback marks only that arm unresponsive.
- Invalid pose configuration fails before torque or motion for that arm.
- Missing gravity service fails only when gravity compensation is declared
  active.
- Service timeout, guarded-motion fault, pose error, torque-off failure, or
  post-torque drift leaves the arm unresolved.
- Any unresolved arm keeps `safe_to_stop=false`.
- Signals during recovery or unsafe hold cannot terminate the recovery owner.

## Tests

### Unit tests

- explicit rclpy initialization uses `SignalHandlerOptions.NO`;
- two SIGINT events do not invalidate a real rclpy context;
- invalid context prevents in-process retry;
- external fallback launches once with a unique recovery ID;
- inactive gravity compensation skips service creation;
- active gravity compensation requires the service;
- named poses resolve in group joint order;
- missing, extra, non-finite, and out-of-limit targets fail before motion;
- only one recovery lease can be held;
- state schema contains owner, recovery ID, reasons, phases, and torque state;
- torque-off and settle verification are required for success;
- drift after torque-off fails closed;
- later arms are still attempted after one arm fails.

### Integration tests

- subprocess double-SIGINT test with a real device-free rclpy context;
- recorder invalid-context fallback with a fake child recovery;
- standalone retry through SIGUSR1;
- container wrapper rejects stale, mismatched, legacy, or unsafe state;
- all existing `tests/` continue to pass.

### Hardware acceptance

Hardware acceptance is performed only after device-free tests pass and all
arms are physically supported:

1. normal four-arm safe stop;
2. double Ctrl+C while the recorder is blocked;
3. `s` retry while the context remains valid;
4. simulated invalid-context external fallback;
5. gravity disabled: verify that no gravity client or service wait occurs;
6. one disconnected arm while the other arms recover;
7. torque-off settle verification for every arm;
8. container stop only after schema-v2 `SAFE_TO_STOP`.

## Deployment

Implementation is developed in an isolated worktree from `hxz`. It is not
hot-applied while the current recorder, bringup, or recovery processes are
running. Deployment requires:

1. clean device-free test suite;
2. shell syntax validation;
3. fast-forward integration into `hxz`;
4. controlled shutdown of the old runtime with physical support;
5. container recreation if required;
6. staged hardware acceptance before resuming collection.
