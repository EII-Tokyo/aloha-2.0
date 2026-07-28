# Right Acquisition Home Pose Design

## Goal

Keep the left arm at the official ALOHA 2.0 start pose while restoring the
developer-confirmed acquisition pose for the right arm.

## Coordinate convention

Left and right are defined from the operator position at the leader arms,
facing the table and follower arms:

- `leader_left` and `follower_left` are on the operator's left, world `y=+0.25`.
- `leader_right` and `follower_right` are on the operator's right, world `y=-0.25`.
- Looking back from the follower side visually reverses left and right but does
  not change robot names.

## Approved targets

```python
left_arm = [0.0, -0.96, 1.16, 0.0, -0.3, 0.0]
right_arm = [0.0, -0.96, 1.16, 1.57, 0.0, -1.57]
```

The right target is the prior configured acquisition target, not an
instantaneous `Present_Position` sample. The left target derives from
`aloha.robot_utils.START_ARM_POSE[:6]`.

## Implementation and scope

- Preserve the explicit `left_arm` and `right_arm` dictionary.
- Add a clearly named `RIGHT_ACQUISITION_START_ARM_QPOS` constant.
- Derive only `left_arm` from the official ALOHA constant.
- Assign only `right_arm` to the acquisition constant.
- Do not change sleep, grippers, motor modes, YAML, dataset schema, or random
  gripper behavior.
- Replace the immediately preceding left-acquisition design documents, which
  encoded the sides in reverse.

## Verification

- The regression test must first fail against the reversed implementation.
- Verify both the default dictionary and disabled-randomization selection path.
- Run all tests and compilation in a temporary container with no network,
  devices, or privileged access.
- Confirm no robot container or robot process is started.
