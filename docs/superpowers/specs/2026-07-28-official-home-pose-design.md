# Official ALOHA Home Pose Restoration Design

## Goal

Restore the active recorder's start/return pose to the official ALOHA 2.0
six-joint pose for both left and right arms:

```text
[0.0, -0.96, 1.16, 0.0, -0.3, 0.0]
```

## Problem

`scripts/record_episodes_copy.py` currently maintains a positional two-element
list. Index zero is treated as `left_arm`, but contains a historical custom
pose with `forearm_roll=1.57` and `wrist_rotate=-1.57`. Index one is treated as
`right_arm`. This differs from both Tony Zhao's original ALOHA definition and
the Trossen ALOHA 2.0 definition, and preserves a historical left/right ordering
hazard.

## Design

- Use `aloha.robot_utils.START_ARM_POSE[:6]` as the single canonical source.
- Represent recorder defaults with explicit `left_arm` and `right_arm` keys.
- Map both keys to independent lists containing the official six-joint pose.
- Update every recorder fallback, opening, retry, and return lookup to use named
  keys instead of numeric indices.
- Do not modify sleep positions, motor modes, gripper behavior, random gripper
  selection, saved episode schema, or any robot YAML.
- Do not start bringup, create robot processes, or send movement commands.

## Verification

- A regression test imports the recorder without invoking `main()` and confirms
  that both named defaults equal the canonical official pose.
- The same test calls the disabled-randomization path and confirms the returned
  left and right arm targets are official.
- A source-scope check confirms no positional
  `DEFAULT_START_ARM_POSE[0 or 1]` access remains.
- Run the full `tests/` suite and Python compilation in the existing container,
  after asserting that no bringup, SDK, or recorder process is active.
