# Follower Callback Isolation Design

## Problem

During live ALOHA teleoperation on machine 103, both follower arms move in
visible steps while both leader arms remain smooth. A 60-second read-only trace
captured four arm joint-state topics and both follower arm-command topics.
During the operator-marked 4.97-second motion window:

- both leader joint-state topics remained at 100 Hz with no gap above 11 ms;
- both follower command topics remained near 48.5 Hz with no gap above 36 ms;
- 95% of follower command messages repeated an unchanged arm target;
- the leader pose used by the recorder was 332-360 ms old at the median,
  522-610 ms old at p95, and up to 816 ms old;
- a left wrist-angle target jumped 0.321 rad in one command update while the
  corresponding leader topic remained smooth.

There was no active FFmpeg process, episode save, USB reset, serial disconnect,
or DYNAMIXEL error during this trace. The current continuous stutter therefore
precedes and is independent of the separate save-time load problem.

The recorder creates four image subscriptions, robot API subscriptions, and
health subscriptions on one Interbotix node. None supplies a callback group.
ROS 2 Humble rclpy consequently assigns all entities to the node's default
`MutuallyExclusiveCallbackGroup`. Interbotix uses a
`MultiThreadedExecutor`, but the shared mutually-exclusive group still permits
only one of these callbacks to execute at a time. Four 60 Hz image callbacks
performing CvBridge conversion can therefore starve cached leader joint-state
updates.

## Goals

1. Prevent image conversion callbacks from blocking robot and health
   joint-state callbacks.
2. Preserve one-at-a-time processing for each individual camera.
3. Allow different cameras and robot callbacks to execute concurrently under
   the existing `MultiThreadedExecutor`.
4. Add a deterministic regression test that demonstrates robot callbacks can
   run while an image callback is blocked.
5. Preserve camera topic names, image conversion, public `ImageRecorder` API,
   recording data format, robot configuration, and shutdown behavior.

## Non-goals

- This phase does not change the background episode saver or video encoder.
- It does not alter DYNAMIXEL modes, rates, gains, limits, or firmware.
- It does not restart the active recorder or command a robot as part of code
  installation.
- It does not introduce callback priorities, real-time scheduling, or a second
  ROS context.

The independent save-process change remains a second implementation phase
after this control-path fix passes automated tests and a controlled live
reproduction. Keeping the phases separate makes any change in follower
smoothness attributable to callback isolation.

## Design

### Image callback groups

`ImageRecorder` will create one `MutuallyExclusiveCallbackGroup` per configured
camera and pass that group to the corresponding `Node.create_subscription`
call.

The recorder will retain the callback-group objects for its lifetime. A
per-camera mutually-exclusive group has two useful properties:

- callbacks for one camera cannot overlap and race while assigning that
  camera's image and timestamp fields;
- callbacks for different cameras can execute concurrently, and none belongs
  to the node's default group used by robot interfaces.

No callback becomes reentrant, so the change does not require adding locks to
the existing image attributes.

### Robot callback path

Robot API and health subscriptions remain in the default callback group in
this phase. Their callbacks are small and may serialize with one another, but
they no longer serialize behind CvBridge image conversion. This is the
smallest change that addresses the observed starvation without modifying
third-party Interbotix interfaces.

### Lifecycle

`ImageRecorder` will keep both subscriptions and callback groups in explicit
collections. The existing node/executor continues to own ROS entity execution.
There is no extra executor thread and no new shutdown ordering.

## Error handling

Callback-group creation has no expected runtime failure beyond normal Python
allocation failure. Subscription creation remains fail-fast as before.
CvBridge exceptions continue to propagate through the executor as before; this
change does not hide camera errors.

If a camera callback blocks indefinitely, only that camera's group is blocked.
Robot callbacks and other camera groups remain eligible to execute.

## Testing

### Unit contract

A fake node records `create_subscription` arguments for multiple cameras.
The test verifies:

- every camera subscription receives a callback group;
- each group is a `MutuallyExclusiveCallbackGroup`;
- groups are distinct per camera;
- groups are retained by `ImageRecorder`;
- topic names and QoS depth remain unchanged.

The test injects or bypasses the constructor's existing half-second readiness
sleep so the suite remains fast.

### Executor regression

An rclpy integration test creates:

- a slow callback in a camera-style mutually-exclusive group;
- a robot callback in the node's default group;
- a `MultiThreadedExecutor` with at least two worker threads.

The slow callback signals that it has started and waits on an event. While it
is still blocked, the test publishes a robot message and requires the robot
callback to run. The old shared-default-group arrangement fails this condition;
the isolated-group arrangement passes.

All events have bounded timeouts and the executor is shut down in `finally`.

### Regression suite

Run the focused image-recorder and callback-isolation tests first, followed by
the complete repository pytest suite inside the current ALOHA container.

## Live verification

Applying the commit to the active 103 checkout does not affect the already
running Python process. Restarting the recorder and interacting with the robot
requires separate operator confirmation under the project's robot-operation
safety rules.

After confirmation, repeat the same 60-second monitor and five-second operator
motion. Acceptance criteria are:

- follower commands remain near the configured 50 Hz;
- command values update continuously while the leader moves;
- estimated leader-source age is below 50 ms at p95;
- no single command jump is inconsistent with the leader topic trajectory;
- both followers are visually smooth;
- no new kernel USB/serial or DYNAMIXEL errors appear.

## Follow-up: independent save process

Once this phase is verified, the save-path phase will receive its own design
and implementation plan. It must avoid sending complete image payloads through
a multiprocessing queue, because pickling hundreds of MiB in the parent would
reintroduce GIL and memory-copy stalls. The intended direction is a
file-backed/memory-mapped episode spool with a pre-started `spawn` worker, so
the parent sends only small descriptors and the child owns encoding,
validation, and publication.
