# Camera Executor Isolation and Leader Freshness Design

## Problem

`episode_114` captured a reproducible follower stutter immediately after the
recorder had remained frozen for several minutes and current-pose rearm was
accepted. The saved episode ran at about 48--50 recorder frames per second, but
both leader actions changed only once every 16--17 frames, or about 3 Hz. The
follower positions changed at the same cadence.

The external leader joint-state topics remained near 100 Hz. While the recorder
was waiting, its process used about 107% CPU and one executor thread used about
90% CPU. The current runtime places four image subscriptions, all robot
interfaces, and the joint-state health subscriptions on one global ROS node and
one `MultiThreadedExecutor`. Each image callback performs a CvBridge
conversion, and each image subscription retains 20 samples.

The previous callback-group change permits callbacks to overlap, but it does
not isolate executor scheduling, the Python thread-pool submission path, or the
GIL. The independent save process is also outside this failure path because the
stutter begins before an episode is saved and the save child is nearly idle.

## Goals

1. Prevent camera traffic and conversion from starving robot joint-state
   callbacks.
2. Drop stale camera samples and retain only the newest image per camera.
3. Refuse to rearm or continue teleoperation when leader joint-state samples
   are stale, rather than repeatedly commanding an old leader pose.
4. Preserve the current dataset schema, camera names, frame alignment, control
   frequency, independent save process, current-pose rearm gesture, and safe
   shutdown behavior.
5. Make startup failure and shutdown deterministic: no camera executor thread
   or node may leak after partial initialization.
6. Provide automated tests that reproduce the scheduling boundary without
   connecting to physical robots.

## Non-goals

- This change does not alter DYNAMIXEL modes, gains, current limits, USB
  topology, camera firmware settings, FFmpeg, HDF5, or episode serialization.
- It does not put image arrays through an inter-process queue.
- It does not change the 50 Hz recorder control target.
- It does not restart the currently running recorder until the implementation
  and automated tests have passed and the operator explicitly approves the
  robot-process restart.
- The separate follower-right register-read anomaly is tracked independently;
  it cannot explain the synchronous 3 Hz leader actions in `episode_114`.

## Alternatives considered

### Only change image QoS to depth 1

This is the smallest patch and removes the DDS-side 20-frame stale-image
window. It is insufficient because camera conversion and ready-callback
dispatch would still share the robot executor. A continuously ready image
subscription could still consume executor and GIL capacity.

### Depth-1 image QoS plus a dedicated camera node and executor

Selected. A separate node can belong to a separate executor, which removes
camera entities from the robot executor's wait set and submission loop.
Depth 1 bounds each camera's pending middleware work and makes overload discard
old images rather than replay them. No image IPC or dataset-format change is
required.

### Dedicated camera process

This gives the strongest Python/GIL isolation, but transferring four full-rate
image streams back to the recorder requires shared-memory ownership,
synchronization, crash recovery, and additional latency controls. It is a
reasonable escalation only if executor isolation does not pass the frozen-wake
acceptance test.

## Architecture

### 1. Latest-frame image QoS

`ImageRecorder` will construct an explicit ROS QoS profile with:

- history `KEEP_LAST`;
- depth `1`;
- reliability `BEST_EFFORT`;
- durability `VOLATILE`.

This matches sensor-stream semantics: the recorder needs the newest image, not
delivery of every historical frame. The QoS profile is retained by the
recorder and asserted in unit tests.

Each callback converts the incoming image before taking a short lock, then
atomically replaces that camera's image and timestamp snapshot. `get_images`
copies the camera-to-array mapping under the same lock and returns the array
references. Replaced CvBridge arrays remain valid for a caller that already
holds a reference.

### 2. Dedicated camera runtime

Add `aloha/camera_runtime.py` with a small `CameraRuntime` owner. It creates:

- one ordinary `rclpy.node.Node` in the existing ROS context;
- one `ImageRecorder` attached only to that node;
- one `SingleThreadedExecutor` attached only to the camera node;
- one named daemon thread running that executor.

A single camera executor thread is intentional. With depth 1, overload causes
old frames to be dropped, and conversion work cannot multiply across a large
thread pool. Robot callbacks remain on the Interbotix global node and its
existing executor.

`CameraRuntime.close()` shuts down the executor, joins its thread with a
bounded timeout, removes and destroys the node, and is idempotent. Constructor
failure rolls back every resource already created. A thread that does not stop
raises an explicit error.

### 3. RealEnv dependency injection

`RealEnv` will accept an optional `image_recorder`. Production recorder startup
must provide the recorder owned by `CameraRuntime`. The existing fallback that
creates `ImageRecorder(node=node, config=config)` remains only for compatibility
with other scripts and tests, so this focused change does not silently alter
unrelated entry points.

`RecorderRuntime` gains a `camera_runtime` field. Runtime creation constructs
the camera runtime after ROS context initialization and before camera readiness
checks. Startup rollback closes it before shutting down the Interbotix runtime.
Final cleanup closes it before `robot_shutdown`, while the ROS context is still
valid.

### 4. Leader freshness gate

The existing `RobotHealthMonitor` remains the single source of joint-state
arrival age. Camera isolation makes its subscriptions share only the robot
executor, not the image executor.

Before a current-pose rearm may restore teleoperation, the recorder requires
new valid samples from both leaders and both followers using the existing
`wait_for_fresh` gate. The gate must observe samples that arrive after gate
entry; cached samples from before a long pause are not sufficient.

During both the pre-recording teleoperation wait and active episode collection,
the recorder checks leader snapshots before reading `get_action`. Every leader
must be valid and no older than a configurable constant. The initial value is
`0.10 s`, ten times the normal 100 Hz period and short enough to prevent the
observed 330 ms repeated-target step.

If a leader is stale:

1. do not read or publish another action from the stale cache;
2. raise `RobotHealthUnavailable` with robot name, phase, and measured age;
3. let the recorder's existing fail-safe cleanup stop saving the active
   attempt and recover all robots to verified sleep.

The freshness check is synchronous in the 50 Hz loop; the background watchdog
remains responsible for motion scopes and global malformed-message faults.

### 5. Diagnostics

At camera-runtime startup, log the executor isolation and effective QoS. On a
freshness refusal, log the phase and sample age through the existing exception
path. No per-frame logging is added.

The manual validation monitor records:

- external left/right leader topic frequency;
- recorder action distinct-update frequency;
- follower command distinct-update frequency;
- recorder CPU and per-thread CPU;
- any freshness refusal.

## Lifecycle and error handling

Runtime creation ownership order is:

1. create Interbotix global node and ROS context;
2. create and start `CameraRuntime`;
3. construct `RealEnv` with the isolated `ImageRecorder`;
4. start the Interbotix robot executor;
5. attach and start joint-state health monitoring.

Rollback runs in reverse order. Normal finalization stops health monitoring,
closes camera runtime while ROS remains valid, performs the existing verified
robot shutdown path, and then shuts down the Interbotix node/context. A camera
cleanup failure is reported but must not skip robot safe recovery.

## Testing strategy

### QoS and snapshot unit tests

- assert every image subscription receives a depth-1, best-effort, volatile
  `KEEP_LAST` profile;
- assert separate callbacks replace, rather than queue, the latest frame;
- assert `get_images` sees a consistent mapping while callbacks update it.

### Camera runtime lifecycle tests

- assert the camera node is added only to its dedicated executor;
- assert startup starts exactly one executor thread;
- assert close shuts down, joins, removes, and destroys in order;
- assert close is idempotent;
- assert partial construction failure rolls back created resources.

### Recorder freshness tests

- assert current-pose rearm waits for post-entry samples from both leaders and
  both followers before restoring modes;
- assert 50 Hz pre-recording following refuses a leader sample older than
  `0.10 s` before calling `env.step`;
- assert active collection refuses a stale leader before appending an action;
- assert fresh leaders preserve the existing wait and collection behavior;
- assert runtime startup/finalization owns the camera runtime exactly once.

### Regression and integration tests

- run the focused tests in both host and ROS container environments;
- run the full existing ROS container suite;
- start the new recorder only after explicit approval to restart the current
  process;
- record a normal short episode;
- freeze at the supported stop/current-pose hold for at least five minutes;
- rearm and operate both leaders for five seconds while the live monitor runs;
- accept only if moving leader actions update near the recorder rate, no
  repeated-target plateau approaches 100 ms, follower commands remain smooth,
  and no unbounded recorder CPU/thread growth appears.

## Acceptance criteria

1. Camera subscriptions use best-effort, volatile, depth-1 `KEEP_LAST` QoS.
2. No camera subscription belongs to the Interbotix global node or robot
   executor in the production recorder.
3. A stale leader prevents another follower command within one 50 Hz control
   iteration and produces a diagnostic containing the leader and sample age.
4. All focused and full container tests pass.
5. After a five-minute freeze and current-pose rearm, a five-second monitored
   movement shows smooth follower motion and leader-action updates close to
   50 Hz, with no approximately 330 ms staircase.
