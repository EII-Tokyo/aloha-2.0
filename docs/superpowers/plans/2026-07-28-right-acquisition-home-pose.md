# Right Acquisition Home Pose Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep the left arm at the official HOME and restore the right arm's developer-confirmed acquisition HOME.

**Architecture:** Use explicit side names. Derive `left_arm` from the official six-joint constant and assign `right_arm` to one named acquisition constant.

**Tech Stack:** Python 3, pytest, Docker, Git

---

### Task 1: Correct the regression contract

**Files:**
- Modify: `tests/test_start_pose.py`

- [ ] Expect:

```python
{
    "left_arm": [0.0, -0.96, 1.16, 0.0, -0.3, 0.0],
    "right_arm": [0.0, -0.96, 1.16, 1.57, 0.0, -1.57],
}
```

- [ ] Run the focused test before implementation.

Expected: fail with both named sides reversed.

### Task 2: Correct the named mapping

**Files:**
- Modify: `scripts/record_episodes_copy.py`

- [ ] Rename the acquisition constant to
  `RIGHT_ACQUISITION_START_ARM_QPOS`.
- [ ] Map `left_arm` to `OFFICIAL_START_ARM_QPOS`.
- [ ] Map `right_arm` to `RIGHT_ACQUISITION_START_ARM_QPOS`.
- [ ] Run the focused test.

Expected: `1 passed`.

### Task 3: Replace reversed documentation and verify

**Files:**
- Delete: `docs/superpowers/specs/2026-07-28-left-acquisition-home-pose-design.md`
- Delete: `docs/superpowers/plans/2026-07-28-left-acquisition-home-pose.md`
- Create: `docs/superpowers/specs/2026-07-28-right-acquisition-home-pose-design.md`
- Create: `docs/superpowers/plans/2026-07-28-right-acquisition-home-pose.md`

- [ ] Run:

```bash
python3 -m pytest -q tests
python3 -m py_compile scripts/record_episodes_copy.py tests/test_start_pose.py
git diff --check
```

- [ ] Confirm no `aloha2-collect` container exists.
- [ ] Commit with `fix: correct right acquisition home pose`.
