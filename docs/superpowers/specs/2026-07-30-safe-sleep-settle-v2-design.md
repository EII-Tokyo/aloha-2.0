# ALOHA Safe-Sleep Settle V2 Design

## Context

The safe-recovery implementation currently rejects the official leader sleep
pose before motion because it applies a `0.010 rad` inner-limit margin to every
target. The official leader shoulder target is `-1.880 rad`, while the model
lower limit is `-1.885 rad`, so the target is physically in range but only
`0.005 rad` from the limit.

After torque is disabled, ALOHA arms without brakes can also settle under
gravity. The current verifier compares every powerless sample with the powered
sleep target. That treats a stable, supported arm as unsafe solely because it
moved after torque-off. The observed follower displacement of `0.198 rad` and
`0.276 rad` is therefore rejected even when the arms have stopped moving.

Safe recovery currently shares the recorder's `4.0 s` opening HOME floor. The
required behavior is a `2.0 s` minimum for each safe-sleep motion segment
(HOME and sleep), while preserving the normal recorder opening HOME minimum of
`4.0 s`.

## Goals

1. Accept finite official model sleep poses that lie inside the model's true
   joint limits, including positions closer than `0.010 rad` to a limit.
2. Keep strict joint-name matching and the `0.010 rad` inner-limit margin for
   operator-configured safe-sleep poses.
3. Require the powered arm to reach the sleep target before torque-off.
4. After torque-off, verify that fresh joint-state feedback becomes stable
   instead of requiring it to remain at the powered target.
5. Use a `2.0 s` minimum for both safe-recovery HOME and sleep segments while
   retaining the `0.4 rad/s` maximum planned joint speed.
6. Keep normal recorder startup/opening HOME behavior at a `4.0 s` minimum.
7. Preserve fail-closed shutdown behavior: any unresponsive, invalid, moving,
   or unverifiable arm keeps `safe_to_stop` false.

## Non-Goals

- Gravity compensation is not enabled or required. Machine 103 continues to
  use `gravity_compensation_active=False` by default.
- This change does not alter normal teleoperation, episode capture, camera
  handling, or the opening ceremony.
- This change does not calibrate per-arm gravity displacement limits.
- This change does not make `--fast-sleep` select a less safe execution path;
  the deprecated flag remains compatibility-only.

## Design

### 1. Sleep-target provenance controls the limit policy

`resolve_safe_sleep_target()` will distinguish the target source:

- If no per-robot configured pose exists, use
  `group_info.joint_sleep_positions` and validate each finite target against
  the inclusive true range `lower <= target <= upper`.
- If a configured pose exists, continue requiring its joint names to match the
  model exactly and validate each finite target inside
  `[lower + 0.010, upper - 0.010]`.

Limit metadata must be finite and ordered (`lower <= upper`) in both paths.
Model pose length, limit lengths, and joint-name length must still match.
Invalid metadata or targets fail before robot preparation or motion.

The official model target is trusted only as model metadata; it is not allowed
outside the physical limits. The configured target remains more conservative
because it is an operator override.

### 2. Powered sleep-pose verification remains target-relative

Before torque-off, safe recovery will continue to require three fresh samples.
Every sample must:

- have the expected joint count;
- contain only finite values;
- remain within `0.100 rad` of the powered sleep target; and
- arrive through the existing bounded health gate.

Any failure retains torque and returns a failed `RobotSleepResult` in the
`verify_sleep_pose` phase.

### 3. Post-torque verification becomes stability-relative

After the torque-off command and the existing initial settle delay, recovery
will read fresh samples through a dedicated bounded stability verifier. The
first valid sample establishes the baseline. Recovery succeeds only after
three consecutive fresh transitions whose maximum per-joint,
sample-to-sample delta is at most `0.020 rad`.

The consecutive count resets when a valid transition exceeds the threshold.
The verifier continues only within the existing bounded verification timeout.
It fails closed when:

- feedback becomes stale or the health scope faults;
- a sample has the wrong length or a non-finite value;
- the stop request is raised; or
- three stable transitions are not observed before the timeout.

Total displacement from the powered sleep target will be retained in the
result reason as diagnostic information, but it will not by itself cause
failure. This separates the two safety claims:

1. the powered arm reached the intended sleep pose; and
2. the powerless arm has stopped moving on its support.

On success, `torque_off_verified=True` and `safe_to_stop` may become true only
if every configured robot independently succeeds. A moving arm, even if its
current position is near the old target, remains unsafe.

### 4. Motion timing is caller-specific

`plan_motion_duration()` will accept any positive finite
`minimum_seconds`. Its default remains `4.0 s` so callers that omit the value
keep their existing behavior. The duration remains:

`max(minimum_seconds, maximum_joint_delta / max_joint_speed)`.

Safe-sleep will define a dedicated `2.0 s` minimum and use it for both:

- current pose to HOME; and
- HOME to sleep.

The `0.4 rad/s` speed cap is unchanged, so a large joint displacement can
still make either segment longer than two seconds.

The recorder's `_OPENING_HOME_MIN_SECONDS` remains `4.0`. Runtime recovery
will stop reusing that opening constant and will pass the dedicated
safe-sleep minimum. The standalone `scripts/sleep.py` path will pass the same
`2.0 s` value. CLI help will no longer claim that safe recovery always enforces
a four-second floor.

## Component Changes

### `aloha/safe_sleep.py`

- Define the safe-sleep minimum and post-torque stability threshold.
- Apply provenance-aware target validation.
- Keep `_verify_pose_samples()` for powered target verification.
- Add a bounded helper for consecutive post-torque stability verification.
- Return diagnostic target displacement without weakening
  `torque_off_verified`.

### `aloha/safe_motion.py`

- Replace the hard-coded `minimum_seconds >= 4.0` rule with positive, finite
  validation.
- Preserve the `4.0 s` function default and speed-derived duration expansion.

### `scripts/record_episodes_copy.py`

- Keep opening HOME at `4.0 s`.
- Pass the dedicated `2.0 s` value to `_recover_runtime_to_sleep()`.
- Keep gravity compensation inactive unless explicitly declared active.

### `scripts/sleep.py` and `aloha/safe_sleep_runtime.py`

- Use the dedicated `2.0 s` safe-sleep minimum.
- Update compatibility help text without giving `--fast-sleep` new behavior.

### Tests

Tests will cover:

1. an official model target inside true limits but inside the old margin is
   accepted;
2. an operator-configured target at the same position is rejected;
3. out-of-limit, non-finite, length-mismatched, and unordered metadata fail;
4. a large one-time torque-off displacement followed by three stable
   transitions succeeds;
5. continued movement, stale feedback, invalid samples, and timeout fail;
6. the powered three-sample target gate is unchanged;
7. a `2.0 s` floor is accepted and a large move still expands under the
   `0.4 rad/s` cap;
8. recorder and standalone recovery use `2.0 s`;
9. recorder opening HOME remains `4.0 s`; and
10. gravity compensation remains inactive by default.

## Compatibility and Reporting

The existing `SafeSleepReport.safe_to_stop` contract and status enum remain
unchanged. No recovery-state schema bump is required. Existing callers may
continue supplying the current `settle_error_rad` argument; its meaning will
be clarified as the maximum post-torque sample-to-sample stability delta.

`RobotSleepResult.max_error_rad` will continue to contain the maximum error
relevant to the final verification phase. For a successful post-torque
verification, it represents the maximum accepted sample-to-sample delta, not
the total gravity-settle displacement. The human-readable reason will report
both stability delta and total target displacement for diagnosis.

## Acceptance Criteria

- Both leader model sleep poses resolve successfully on the current model
  limits without weakening validation of configured overrides.
- Every safe-recovery HOME and sleep segment is planned for at least `2.0 s`
  and never exceeds the `0.4 rad/s` configured speed.
- Normal opening HOME remains at least `4.0 s`.
- A torque-off arm that settles substantially and then becomes stable can be
  verified.
- An arm that continues moving or loses valid fresh feedback cannot be
  verified and keeps shutdown blocked.
- Focused unit and integration tests pass.
- The complete device-free ROS/Interbotix container regression passes on the
  exact candidate commit before any hardware acceptance test.
