# Safe-sleep Post-prepare Health Gate Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prevent normal Interbotix preparation pauses from being misclassified as motion-time joint-state failures while retaining fail-closed checks before and during motion.

**Architecture:** Execute bounded mode/torque preparation before arming the motion watchdog. Require three new valid joint-state messages after preparation, then enter the existing per-arm watchdog scope for HOME, sleep, pose verification, torque-off, and settle verification.

**Tech Stack:** Python 3.10, pytest, ROS 2 Humble interfaces, existing `RobotHealthMonitor` and safe-sleep policy.

---

### Task 1: Specify the post-prepare gate

**Files:**
- Modify: `tests/test_safe_sleep.py`
- Test: `tests/test_safe_sleep.py`

- [ ] **Step 1: Write a failing ordering test**

Add a test whose fake health object records `prepare`, the first `wait_for_fresh`, scope entry, and the first position read. Assert this strict order:

```python
assert events.index("prepare") < events.index("post_prepare_fresh")
assert events.index("post_prepare_fresh") < events.index("scope_enter")
assert events.index("scope_enter") < events.index("read_positions")
```

The first gate must receive `consecutive=3`, `max_age=0.30`, and the configured `gate_timeout`.

- [ ] **Step 2: Write a failing fail-closed test**

Use a health fake whose first `wait_for_fresh` raises `RuntimeError("feedback did not recover")`. Assert the result is `FAILED`, the reason contains that message, and neither `arm_scope`, position reads, nor movement are reached.

- [ ] **Step 3: Verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_sleep.py::test_safe_sleep_prepares_then_requires_fresh_feedback_before_scope \
  tests/test_safe_sleep.py::test_safe_sleep_does_not_move_when_post_prepare_feedback_fails
```

Expected: both tests fail because preparation currently occurs after scope entry and no post-prepare gate exists.

- [ ] **Step 4: Commit the tests**

```bash
git add tests/test_safe_sleep.py
git commit -m "test: specify post-prepare safe-sleep health gate"
```

### Task 2: Move preparation ahead of the motion watchdog

**Files:**
- Modify: `aloha/safe_sleep.py:221-230`
- Test: `tests/test_safe_sleep.py`

- [ ] **Step 1: Implement the minimal ordering change**

Change `_sleep_one_robot` to execute:

```python
prepare_robot(robot_name, robot)
health.wait_for_fresh(
    {robot_name},
    consecutive=3,
    max_age=moving_timeout,
    timeout=gate_timeout,
    stop_requested=stop_requested,
)

with health.arm_scope(
    {robot_name},
    phase=f"safe_sleep:{robot_name}",
    max_age=moving_timeout,
    latch_global=False,
) as scope:
    scope.raise_if_faulted()
```

Keep every existing motion, verification, torque-off, and settle step inside the scope unchanged.

- [ ] **Step 2: Verify GREEN**

Run the two focused tests from Task 1. Expected: `2 passed`.

- [ ] **Step 3: Run the complete safe-sleep module tests**

```bash
python3 -m pytest -q tests/test_safe_sleep.py tests/test_sleep_cli.py
```

Expected: all selected tests pass.

- [ ] **Step 4: Commit the implementation**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py
git commit -m "fix: gate safe sleep after robot preparation"
```

### Task 3: Verify, integrate, and deploy

**Files:**
- Verify: `aloha/safe_sleep.py`
- Verify: `tests/test_safe_sleep.py`

- [ ] **Step 1: Run the full project test suite**

```bash
python3 -m pytest -q tests
```

Expected: all tests pass with zero failures.

- [ ] **Step 2: Inspect repository integrity**

```bash
git diff --check hxz...HEAD
git status --short
git log --oneline hxz..HEAD
```

Expected: no whitespace errors, clean worktree, and only the design, plan, regression test, and implementation commits.

- [ ] **Step 3: Fast-forward `hxz` and rebuild the production image**

First verify `hxz` has not advanced since the worktree base. Fast-forward it to the feature branch, then run the repository's normal image build without starting robot processes.

- [ ] **Step 4: Perform physical safe-sleep acceptance**

Verify no recorder owns recovery, all four arms have valid joint-state feedback, and the operator-cleared workspace remains safe. Start the supported safe-sleep runtime and monitor each arm through HOME, sleep, pose verification, torque-off, and settle verification. Accept only four `slept_verified` results with `torque_off_verified=true`.
