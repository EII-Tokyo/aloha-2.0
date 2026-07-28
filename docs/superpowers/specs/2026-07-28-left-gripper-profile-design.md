# Left Follower Gripper Profile Design

## Goal

Reduce the startup and mode-transition chatter of `follower_left` without
changing any right-gripper behavior.

## Scope

The first phase changes only the runtime operating-mode request for the left
follower gripper:

- mode: `current_based_position`
- profile type: `velocity`
- profile velocity: `50`
- profile acceleration: `10`
- current limit: unchanged at `300`

`follower_right` remains:

- mode: `current_based_position`
- profile type: `velocity`
- profile velocity: `0`
- profile acceleration: `0`
- current limit: unchanged at `550`

This phase does not change either follower mode YAML, command filtering,
deadband, PID gains, or current limits.

## Architecture

Add a focused `aloha.gripper_control` module that owns the name-to-profile
decision. It returns the left-only `50/10` profile, returns the existing `0/0`
profile for the right follower, and rejects unknown follower names.

Expose one bounded left-gripper configuration callback from
`scripts/record_episodes_copy.py`. The left follower uses that callback in all
runtime transitions:

1. opening ceremony;
2. return-to-start preparation;
3. teleoperation restoration after the opening ceremony;
4. teleoperation restoration after a discarded attempt.

The opening ceremony keeps the existing direct SDK call for
`follower_right`. Return and restore helpers keep the right follower on their
existing bounded path with the same `velocity/0/0` request.

The existing bounded service wrapper is extended with optional profile
arguments whose defaults preserve its current behavior.

## Safety

- No service call is made during automated tests.
- A profile-setting timeout propagates and prevents the transition from being
  reported as successful.
- Unknown follower names fail closed.
- The right follower lifecycle request is asserted field by field as
  `current_based_position/velocity/0/0`.
- The opening ceremony retains its pre-existing direct right-follower call.
- The implementation does not restart the recorder or apply the new profile to
  powered hardware. Hardware application occurs only when the user later
  restarts the collection process for an explicitly approved test.

## Verification

Automated tests cover:

- left profile selection (`50/10`);
- right profile preservation (`0/0`);
- rejection of unknown follower names;
- propagation through return-mode preparation;
- propagation through teleoperation restoration;
- construction of the bounded Interbotix request with explicit profile fields.

After automated verification, the real-hardware acceptance test is:

1. restart the collection process under user control;
2. read both gripper operating-mode and profile registers;
3. confirm left `50/10`, right `0/0`;
4. perform three empty-gripper startups, observing each for 30 seconds;
5. confirm right-gripper behavior is unchanged and left control latency remains
   acceptable.
