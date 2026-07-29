# Foot Pedal Debounce and Leader Hold Policy Design

## Problem

The continuous recorder has two independent failure modes:

1. The local PCsensor listener accepts every Linux `EV_KEY`, `KEY_B`,
   `value=1` record. It has no press/release state or minimum interval, so one
   physical pedal action can transition the recorder from waiting to recording
   and immediately from recording to stopping.
2. The current-pose stop path calls the Interbotix high-level
   `set_joint_positions(current_positions)`. The SDK rejects NaN values,
   positions outside its ordinary joint limits, and goals that exceed velocity
   limits. Extended continuous-joint representations can therefore be rejected
   even when the physical pose is usable. The recorder currently treats that
   rejection as a mandatory no-save exit.

The camera topic failure is already fixed and is outside this change.

## Goals

- Accept at most one recording trigger for one physical pedal action.
- Preserve keyboard and Unix socket trigger behavior.
- Make Leader current-pose holding policy explicit and configurable.
- Default to saving an accepted episode when Leader holding is rejected.
- Provide an explicit mode that completely skips Leader holding.
- Preserve the legacy fail-closed behavior as an opt-in mode.
- Keep the existing HOME compatibility workflow unchanged.
- Record enough diagnostics to identify the rejected Leader pose.
- Update the project README and the Obsidian runbook after implementation.

## Non-goals

- Do not bypass Interbotix joint-limit checks with a direct low-level position
  command.
- Do not normalize extended joint angles by adding or subtracting `2*pi`.
- Do not change follower torque, camera settings, video encoding, episode
  serialization, or S3 behavior.
- Do not start ROS, enable torque, or move the real robot during automated
  verification.

## Foot pedal input design

Add stateful filtering to the local pedal path:

- Decode `EV_KEY`, `KEY_B` records including their Linux input timestamps.
- Accept `value=1` only when the key is not already pressed and the event is
  outside the configured debounce interval.
- Treat `value=0` as release and re-arm the physical edge detector.
- Ignore `value=2` key-repeat records.
- Ignore a second press/release macro sequence inside the debounce interval.
- Log accepted presses and dropped duplicate presses without logging unrelated
  input events.

Add the CLI option:

```text
--pedal-debounce-seconds 1.0
```

The default is `1.0` seconds. The value must be non-negative. It affects only
the local PCsensor listener; keyboard and Unix socket triggers remain
unchanged.

## Leader hold policy

Add the CLI option:

```text
--leader-hold-policy strict|best-effort|off
```

The default is `best-effort`.

### `strict`

- Attempt the existing current-pose Leader hold.
- If the SDK rejects the current position or another hold operation fails,
  force no-save and enter the existing safety cleanup path.
- This preserves the previous fail-closed behavior.

### `best-effort`

- Attempt the existing current-pose Leader hold.
- If it succeeds, keep the current behavior.
- If it fails, log a prominent warning with the Leader name and measured arm
  positions.
- Do not call `force_no_save`.
- Leave the Leader arm free if it could not be held.
- Stop attempt diagnostics and continue handing the accepted episode to the
  background save worker.
- The follower receives no new teleoperation commands and remains at its last
  commanded pose until re-arm or another explicit workflow transition.

### `off`

- Do not call the Leader current-pose hold function.
- Log that Leader holding was deliberately skipped.
- Leave Leader arms free.
- Stop attempt diagnostics and continue handing the accepted episode to the
  background save worker.

The explicit strict-lock bypass is:

```text
--leader-hold-policy off
```

`--return-home-between-episodes` continues to use the existing HOME return path
and does not invoke current-pose Leader holding.

## Error handling and diagnostics

- A rejected current-position goal must include the Leader name and the six
  measured arm positions in the exception text.
- `best-effort` and `off` must print that the episode will still be saved and
  that the Leader is not mechanically held.
- Background save failures remain fatal and continue to propagate through the
  existing save worker.
- Invalid policy or negative debounce values are rejected by CLI parsing or
  constructor validation before recording starts.

## Automated verification

Use test-driven development:

1. Add failing local-pedal tests for press/release state, duplicate press,
   key-repeat, a second macro sequence inside the debounce window, and a valid
   later pedal press.
2. Add failing current-pose stop tests for `strict`, `best-effort`, and `off`.
3. Add failing CLI/source-wiring tests for the new defaults and argument
   propagation.
4. Implement only the behavior required to make those tests pass.
5. Run the focused suites.
6. Run the complete `tests/` suite in a disposable container with no `/dev`,
   host network, privileged mode, or robot access.

No automated test may invoke real torque, serial ports, or robot motion.

## Documentation and rollout

Update:

- `README.md`
- `10_Runbooks/103 ALOHA 数据采集、检查与上传操作手册_2026-07-27.md`
  in the Obsidian vault
  `/home/eii/Documents/Notes/openpi0.5-rtc-reward-learning`

The recommended command will explicitly show:

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b \
  --video-encoder nvenc \
  --leader-hold-policy best-effort \
  --pedal-debounce-seconds 1.0
```

The runbook will also document:

- `--leader-hold-policy off` as the full bypass;
- the safety meaning of an unlocked Leader;
- the unchanged HOME compatibility command;
- expected accepted/dropped pedal logs;
- the exact automated validation evidence;
- that a human operator must perform the final real-robot test.

Implementation will not restart the currently running container, bringup, or
recorder. After code and documentation verification, the user will be notified
to run the real-robot acceptance test.
