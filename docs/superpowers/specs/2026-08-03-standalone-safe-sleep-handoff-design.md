# Standalone Safe-Sleep Handoff Design

## Context

The recorder currently performs shutdown recovery with the ROS runtime that
was used for the whole collection session. After a long or degraded session,
that runtime can retain stale joint-state timestamps even while independent
`ros2 topic hz` probes still observe all four arms at approximately 100 Hz.
Pressing `s` in `UNSAFE_HOLD` then retries with the same node, subscriptions,
health monitor, and robot interfaces, so the retry can repeat the same stale
failure indefinitely.

The proven recovery path on machine 103 is different: stop the old recorder,
start `scripts/sleep.py` in a fresh Python process, create a new ROS context and
new subscriptions, and require every arm to report `slept_verified` with
torque-off verification. This design makes that isolated path authoritative
for every recorder exit that requires sleep.

## Goals

- Never move an arm toward sleep from the recorder's session ROS runtime.
- Use a fresh standalone process for all required sleep recovery.
- Preserve fail-closed behavior: the collection launcher must not finish until
  all configured arms are verified safe.
- Preserve exact data semantics for discard, save, and failure exits.
- Keep keyboard `s` available as an explicit retry while recovery is unsafe.
- Provide operator-visible acknowledgement at every handoff stage.

## Non-goals

- Changing sleep poses, motion limits, or torque-off verification criteria.
- Changing the ROS bringup container lifecycle.
- Automatically restarting data collection after recovery.
- Making `SIGUSR1` a recorder signal. It remains private to a verified
  standalone recovery child.

## Architecture

The recorder remains the top-level safety supervisor, but it stops being a
robot-motion recovery process. The handoff has three stages.

### 1. Resolve data disposition

The recorder first latches exactly one terminal outcome.

- `s` or `Ctrl+C`: stop collection, clean the current attempt/staging area, and
  discard the unfinished episode.
- `m`: finish and publish the requested episode. A save failure is remembered
  as the final recorder error, but must not prevent safe sleep.
- `r`: retain the project's existing fail-closed policy. Even though the key
  historically requested exit without sleep, shutdown still requires verified
  sleep.
- Internal collection failure: clean incomplete data and require sleep.

No standalone recovery starts until the current attempt has a deterministic
data result. For `m`, the asynchronous save result must be collected before
the recovery handoff so that heavy save work cannot overlap recovery and the
operator receives an unambiguous save result.

### 2. Quiesce the recorder ROS runtime

Before starting recovery, the recorder must permanently stop using its session
runtime:

1. stop camera acquisition and its executor;
2. stop the session health watchdog and discard its subscriptions;
3. destroy the Interbotix node and shut down the recorder's ROS context;
4. never issue another motion, mode, or torque command from recorder objects.

The installed Interbotix `robot_shutdown(node)` implementation only destroys
the node, shuts down `rclpy`, and joins its execution thread; it does not send
motor position or torque commands. It is therefore suitable for quiescing the
old software runtime before the standalone child takes ownership.

The recorder Python process and keyboard listener remain alive after ROS
shutdown. They supervise the child using process identity, the recovery lease,
and the safety-state file.

### 3. Run and supervise standalone recovery

The supervisor launches `scripts/sleep.py --all --robot <config>` with stdin
detached. The child creates a fresh Python/ROS runtime and exclusively owns the
safe-sleep recovery lease.

The parent accepts success only when all of the following match the expected
child invocation:

- safety-state schema version is supported;
- `recovery_id` matches the ID assigned for this handoff;
- `source` is `standalone`;
- `owner_pid` matches the live child PID;
- state is `SAFE_TO_STOP` and `safe_to_stop` is true;
- every configured arm is `slept_verified` and has
  `torque_off_verified=true`.

Only after that proof may the recorder and `collect.sh` return success. The ROS
bringup container remains running for the next collection session.

## Retry and Failure Behavior

During normal child motion the parent reports `RECOVERY_IN_PROGRESS` and
ignores repeated termination requests that would abandon supervision.

If the child reaches `UNSAFE_HOLD`, pressing `s` in the original collection
terminal sets a retry event in the parent. The parent verifies that the child
PID, recovery ID, and state still match, then forwards `SIGUSR1` to that child.
The recorder itself never installs or receives `SIGUSR1`.

If the child exits before proving `SAFE_TO_STOP`, cannot initialize, or leaves
an invalid/mismatched state payload, the parent remains alive in
`UNSAFE_HOLD`. The next `s` starts a completely new standalone child with a new
PID and recovery ID. It must not reuse the failed child or the old recorder
runtime.

`Ctrl+C` and `SIGTERM` while the parent is supervising recovery do not exit the
program. They print the unresolved arms and instruct the operator to restore
feedback and press `s`.

## Operator Feedback

The terminal must print one line for each authoritative transition:

- `[s] 已收到：停止采集并丢弃当前未完成 episode。`
- `[m] episode_<n> 已保存完成，开始独立 safe-sleep。`
- `[handoff] recorder ROS runtime 已关闭。`
- `[handoff] 已启动独立 safe-sleep: pid=<pid> recovery_id=<id>.`
- one result line per arm;
- `[SAFE_TO_STOP] 四臂均已归位并验证扭矩关闭。`

If the keyboard listener is unavailable because stdin is not a TTY, the
launcher must say so before recording starts. No prompt should tell the user
to press `s` when keyboard input is disabled.

## Ownership and Cleanup Invariants

- At most one recovery lease owner exists.
- At most one standalone sleep child is live.
- No child PID is signalled without matching command identity, recovery ID, and
  safety-state ownership.
- Incomplete attempt and staging cleanup happens before ROS handoff.
- A fully published historical episode is never deleted by shutdown recovery.
- Save errors and sleep errors are tracked independently; sleep still runs
  after a save error, and the final exit remains non-zero after the arms are
  safe.
- Parent cleanup is idempotent so Python exceptions and repeated stop requests
  cannot run ROS teardown or spawn recovery twice.

## Code Boundaries

- `scripts/record_episodes_copy.py`: resolve the session outcome and quiesce
  recorder-owned ROS resources; remove in-process sleep motion.
- `aloha/continuous_recorder.py`: expose a deterministic outcome before final
  recovery so data disposition can finish before handoff.
- `aloha/external_recovery.py`: supervise fresh child lifecycles, validate state
  ownership, forward retry only to a verified child, and respawn after a child
  failure.
- `aloha/safe_stop.py`: retain fail-closed input coordination and distinguish
  retry-current-child from respawn-child requests.
- `scripts/sleep.py`: remain the only process that performs shutdown motion and
  accepts recovery `SIGUSR1`.
- `scripts/collect.sh`: continue to own the collection lock and propagate the
  supervised recorder result; it must not independently race to start a second
  sleep process.

## Testing

Unit and integration tests must cover:

1. `s` discards an unfinished attempt before starting external recovery.
2. `m` waits for a successful save result before starting external recovery.
3. save failure still performs safe sleep and returns a final failure status.
4. no recorder-runtime recovery function issues motion during final cleanup.
5. stale recorder health cannot prevent a fresh child from receiving current
   joint feedback.
6. a verified child `UNSAFE_HOLD` receives exactly one forwarded `SIGUSR1` for
   one `s` request.
7. a child that exits early leaves the parent in `UNSAFE_HOLD`; the next `s`
   spawns a new child.
8. PID, recovery-ID, source, or owner mismatches fail closed without signalling
   an unrelated process.
9. repeated `Ctrl+C` cannot terminate supervision before `SAFE_TO_STOP`.
10. all four arms and torque-off flags are required for success.
11. existing episode storage, keyboard, pedal, and continuous-session tests
    remain green.

After automated tests pass, machine 103 validation must be staged:

1. dry-run and no-hardware process/state tests;
2. a short discard exit using `s`;
3. a short save exit using `m`;
4. a controlled stale-recorder scenario proving the fresh child still sleeps
   all four arms;
5. final checks for zero recorder/save/sleep processes, free locks, no
   incomplete artifacts, and `SAFE_TO_STOP` from the standalone child.

Real-arm validation requires an operator present and explicit confirmation
immediately before motion.
