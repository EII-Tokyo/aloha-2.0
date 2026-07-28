# Official ALOHA Home Pose Restoration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Restore both recorder arms to the official ALOHA 2.0 start pose and prevent future left/right index inversion.

**Architecture:** Keep `aloha.robot_utils.START_ARM_POSE` as the canonical official constant. Derive an explicit `left_arm`/`right_arm` mapping in the active recorder and consume that mapping by name in every opening and return path.

**Tech Stack:** Python 3, pytest, ROS 2 ALOHA source code, Git

---

### Task 1: Specify official bimanual defaults

**Files:**
- Create: `tests/test_start_pose.py`

- [ ] **Step 1: Write the failing behavioral test**

```python
import importlib.util
from pathlib import Path

from aloha.robot_utils import START_ARM_POSE


ROOT = Path(__file__).resolve().parents[1]
RECORDER = ROOT / "scripts" / "record_episodes_copy.py"


def load_recorder():
    spec = importlib.util.spec_from_file_location("record_episodes_copy", RECORDER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_default_start_pose_is_named_and_official_for_both_arms():
    recorder = load_recorder()
    official = [float(value) for value in START_ARM_POSE[:6]]

    assert recorder.DEFAULT_START_ARM_POSE == {
        "left_arm": official,
        "right_arm": official,
    }

    selected = recorder._choose_episode_start_arm_pose()
    assert selected["left_arm"] == official
    assert selected["right_arm"] == official
```

- [ ] **Step 2: Verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_start_pose.py::test_default_start_pose_is_named_and_official_for_both_arms
```

Expected: fail because the current default is a positional list and the left
pose contains `1.57` and `-1.57`.

### Task 2: Restore and name the official defaults

**Files:**
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Replace the positional custom constant**

```python
OFFICIAL_START_ARM_QPOS = [float(value) for value in START_ARM_POSE[:6]]
DEFAULT_START_ARM_POSE = {
    "left_arm": list(OFFICIAL_START_ARM_QPOS),
    "right_arm": list(OFFICIAL_START_ARM_QPOS),
}
```

- [ ] **Step 2: Replace every numeric lookup**

Replace `DEFAULT_START_ARM_POSE[0][:6]` and
`DEFAULT_START_ARM_POSE[1][:6]` with:

```python
DEFAULT_START_ARM_POSE["left_arm"][:6]
DEFAULT_START_ARM_POSE["right_arm"][:6]
```

- [ ] **Step 3: Verify GREEN**

Run the focused test from Task 1.

Expected: `1 passed`.

### Task 3: Verify and commit

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Create: `tests/test_start_pose.py`
- Create: `docs/superpowers/specs/2026-07-28-official-home-pose-design.md`
- Create: `docs/superpowers/plans/2026-07-28-official-home-pose.md`

- [ ] **Step 1: Check lookup scope**

```bash
! rg -n 'DEFAULT_START_ARM_POSE\[[01]\]' scripts/record_episodes_copy.py
```

Expected: no matches.

- [ ] **Step 2: Run verification**

```bash
python3 -m pytest -q tests
python3 -m py_compile scripts/record_episodes_copy.py tests/test_start_pose.py
git diff --check
```

Expected: all tests and compilation pass; diff check is empty.

- [ ] **Step 3: Commit**

```bash
git add \
  scripts/record_episodes_copy.py \
  tests/test_start_pose.py \
  docs/superpowers/specs/2026-07-28-official-home-pose-design.md \
  docs/superpowers/plans/2026-07-28-official-home-pose.md
git commit -m "fix: restore official ALOHA home pose"
```

- [ ] **Step 4: Confirm robot remains inactive**

Verify that no `aloha_bringup`, `xs_sdk`, or `record_episodes_copy.py` process
was started during implementation.
