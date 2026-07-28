# Left Acquisition Home Pose Design

## Goal

Use the developer-confirmed acquisition pose for the left arm while keeping the
right arm at the official ALOHA 2.0 start pose.

## Coordinate convention

Left and right are defined from the operator position at the leader arms,
facing the table and follower arms:

- `leader_left` and `follower_left` are on the operator's left, world `y=+0.25`.
- `leader_right` and `follower_right` are on the operator's right, world `y=-0.25`.
- Looking back from the opposite side visually reverses left and right but does
  not change robot names.

## Approved targets

```python
left_arm = [0.0, -0.96, 1.16, 1.57, 0.0, -1.57]
right_arm = [0.0, -0.96, 1.16, 0.0, -0.3, 0.0]
```

The left target is the prior configured acquisition target, not a captured
instantaneous `Present_Position` sample. The right target continues to derive
from `aloha.robot_utils.START_ARM_POSE[:6]`.

## Implementation

- Preserve the explicit `left_arm` and `right_arm` dictionary introduced to
  prevent order-based side inversion.
- Add a clearly named `LEFT_ACQUISITION_START_ARM_QPOS` constant.
- Set only `DEFAULT_START_ARM_POSE["left_arm"]` to the acquisition constant.
- Keep `DEFAULT_START_ARM_POSE["right_arm"]` derived from the official constant.
- Do not change sleep, grippers, motor modes, YAML, dataset schema, or random
  gripper behavior.

## Verification

- Update the existing regression test first so it fails against the both-official
  implementation.
- Verify the default dictionary and the disabled-randomization selection path.
- Run all tests and compilation in a temporary container with no network,
  devices, or privileged access.
- Confirm no robot container or robot process is started.
