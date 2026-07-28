# Left Acquisition Home Pose Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Restore the left arm's developer-confirmed acquisition HOME while retaining the official right-arm HOME and explicit side naming.

**Architecture:** Keep the official six-joint pose as the right-arm source of truth. Introduce one named left-only acquisition constant and populate the existing `left_arm`/`right_arm` dictionary without positional indexing.

**Tech Stack:** Python 3, pytest, Docker, Git

---

### Task 1: Revise the HOME contract

**Files:**
- Modify: `tests/test_start_pose.py`

- [ ] **Step 1: Change the expected targets before production code**

```python
LEFT_ACQUISITION_HOME = [0.0, -0.96, 1.16, 1.57, 0.0, -1.57]


def test_default_start_pose_uses_left_acquisition_and_official_right():
    recorder = load_recorder()
    official = [float(value) for value in START_ARM_POSE[:6]]

    assert recorder.DEFAULT_START_ARM_POSE == {
        "left_arm": LEFT_ACQUISITION_HOME,
        "right_arm": official,
    }

    selected = recorder._choose_episode_start_arm_pose()
    assert selected["left_arm"] == LEFT_ACQUISITION_HOME
    assert selected["right_arm"] == official
```

- [ ] **Step 2: Verify RED**

Run the focused test in a temporary non-privileged container.

Expected: fail because the current left target still equals the official target.

### Task 2: Restore only the left acquisition target

**Files:**
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Add the named left target**

```python
LEFT_ACQUISITION_START_ARM_QPOS = [
    0.0,
    -0.96,
    1.16,
    1.57,
    0.0,
    -1.57,
]
DEFAULT_START_ARM_POSE = {
    "left_arm": list(LEFT_ACQUISITION_START_ARM_QPOS),
    "right_arm": list(OFFICIAL_START_ARM_QPOS),
}
```

- [ ] **Step 2: Verify GREEN**

Run the focused test.

Expected: `1 passed`.

### Task 3: Verify and commit

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_start_pose.py`
- Create: `docs/superpowers/specs/2026-07-28-left-acquisition-home-pose-design.md`
- Create: `docs/superpowers/plans/2026-07-28-left-acquisition-home-pose.md`

- [ ] **Step 1: Run full verification**

```bash
python3 -m pytest -q tests
python3 -m py_compile scripts/record_episodes_copy.py tests/test_start_pose.py
git diff --check
```

- [ ] **Step 2: Audit target values and process state**

Confirm the exact named left/right targets, a clean staged diff, and no robot
container or robot process.

- [ ] **Step 3: Commit**

```bash
git commit -m "fix: restore left acquisition home pose"
```
