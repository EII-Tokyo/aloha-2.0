# Left Gripper Deterministic Idle State Design

## Goal

Keep `follower_left` in the approved `current_based_position` mode with one
deterministic finite trajectory profile from bringup through recorder shutdown,
while restoring the leader grippers to their configured torque-off idle state.

## Evidence

The live `follower_left` gripper was in operating mode `5`
(`current_based_position`) with `Current_Limit=300`, but its profile registers
were `0/0` instead of the intended `50/10`. Its fixed goal was `2848` while the
present position alternated between `2847` and `2849` with small alternating
PWM. The live `leader_left` gripper had torque enabled even though its bringup
YAML specifies torque disabled.

The repository currently has two competing sources of truth:

- `config/follower_modes_left.yaml` starts the left gripper in ordinary
  `position` mode with `500/0/0`;
- recorder runtime code changes it to
  `current_based_position/300/50/10`.

## Approved Scope

### Bringup

Change only the left follower gripper entry in
`config/follower_modes_left.yaml`:

- operating mode: `current_based_position`;
- profile type: `velocity`;
- profile velocity: `50`;
- profile acceleration: `10`;
- current limit: `300`;
- torque enabled: unchanged.

`config/follower_modes_right.yaml` remains byte-for-byte unchanged.

### Recorder shutdown

Immediately before recorder ROS shutdown, apply a best-effort idle cleanup:

- every `leader_*` gripper is torque-disabled;
- every `follower_*` gripper is restored through the existing named profile
  policy and remains torque-enabled.

The cleanup runs after optional sleep motion and also when sleep is skipped.
One robot failure is logged and does not prevent cleanup of the other robots.
No arm mode, arm torque, gripper goal, PID gain, or right-gripper profile value
is changed.

### Deferred tuning

Do not change `Position_P_Gain=800` in this phase. A lower gain can reduce
holding chatter but can also reduce grasp stiffness. Gain tuning requires a
separate hardware experiment only if deterministic `50/10` initialization
still chatters.

## Safety

- Automated tests use fakes and make no ROS or hardware calls.
- The running container is not restarted during implementation.
- No live register is written during implementation.
- Cleanup is best-effort and preserves the primary shutdown path.
- Unknown robot names are ignored by idle cleanup.
- Right follower behavior remains `current_based_position/velocity/0/0`.

## Verification

Automated verification covers:

- exact left YAML values;
- byte-for-byte preservation of the right YAML;
- leader torque-off cleanup;
- follower named-profile restoration and torque-on cleanup;
- continuation after a per-robot cleanup failure;
- recorder finalization wiring;
- full repository test suite and Python compilation.

Hardware acceptance after restart:

1. confirm left mode/profile/current registers are `5/50/10/300`;
2. confirm right registers remain `5/0/0/550`;
3. confirm both leader grippers are torque-disabled after recorder exit;
4. observe left follower initialization for 30 seconds;
5. run three empty open/close cycles and one grasp-hold cycle.
