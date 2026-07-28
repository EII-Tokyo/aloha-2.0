# Left Gripper Deterministic Idle State Implementation Plan

**Goal:** Make the approved left follower gripper configuration deterministic
at bringup and restore safe gripper idle states when the recorder exits.

**Architecture:** Keep the existing name-to-profile policy as the single
runtime source. Add a small best-effort post-session cleanup helper and call it
from recorder finalization. Align only the left bringup YAML with that policy.

**Tech Stack:** Python 3, pytest, YAML, ROS 2 Interbotix configuration.

---

### Task 1: Lock the desired behavior with failing tests

**Files:**

- Modify: `tests/test_gripper_control.py`
- Create: `tests/test_gripper_mode_configs.py`
- Modify: `tests/test_safe_stop.py`

1. Add tests for leader torque-off, follower profile restoration, follower
   torque-on, and per-robot error isolation.
2. Add a YAML regression test asserting exact left values and preserving exact
   right values.
3. Add a recorder wiring test requiring post-session cleanup before
   `robot_shutdown()`.
4. Run the focused tests and confirm they fail for the missing behavior.

### Task 2: Implement deterministic configuration and cleanup

**Files:**

- Modify: `config/follower_modes_left.yaml`
- Modify: `aloha/gripper_control.py`
- Modify: `scripts/record_episodes_copy.py`

1. Change only the left gripper YAML values to
   `current_based_position/velocity/50/10/300`.
2. Add a best-effort helper that torque-disables leader grippers and restores
   named follower profiles before enabling follower gripper torque.
3. Invoke it from recorder finalization after optional sleep and before ROS
   shutdown.
4. Run focused tests and confirm they pass.

### Task 3: Verify and commit

1. Run the full test suite in an isolated, networkless container with the
   repository mounted read-only.
2. Compile the modified Python modules.
3. Run `git diff --check`, inspect the complete diff, and assert the right YAML
   is unchanged.
4. Commit locally on `hxz`; do not push or restart hardware.
