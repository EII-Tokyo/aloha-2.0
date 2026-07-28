# Left Follower Gripper Profile Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Apply a finite `50/10` velocity profile only to `follower_left` while preserving the existing right-gripper `0/0` request through every recorder mode transition.

**Architecture:** A small pure policy module maps follower names to mode-profile requests. Recorder lifecycle helpers accept a named gripper-configurator callback so return and retry paths cannot silently reset the left profile; the opening ceremony applies the callback only to the left follower and preserves the existing direct right-follower call.

**Tech Stack:** Python 3, pytest, ROS 2 Interbotix service request wrappers.

---

### Task 1: Document the approved left-only behavior

**Files:**
- Create: `docs/superpowers/specs/2026-07-28-left-gripper-profile-design.md`
- Create: `docs/superpowers/plans/2026-07-28-left-gripper-profile.md`

- [ ] **Step 1: Add the design and plan documents**

Record the exact left `50/10` and right `0/0` values, all lifecycle paths, and
the requirement not to restart or control hardware during automated testing.

- [ ] **Step 2: Verify documents contain no placeholders**

Run:

```bash
rg -n 'T''BD|T''ODO|implement ''later|fill ''in' \
  docs/superpowers/specs/2026-07-28-left-gripper-profile-design.md \
  docs/superpowers/plans/2026-07-28-left-gripper-profile.md
```

Expected: no matches.

- [ ] **Step 3: Commit**

```bash
git add docs/superpowers/specs/2026-07-28-left-gripper-profile-design.md \
  docs/superpowers/plans/2026-07-28-left-gripper-profile.md
git commit -m "docs: design left gripper profile"
```

### Task 2: Add failing profile-policy tests

**Files:**
- Create: `tests/test_gripper_control.py`
- Create: `aloha/gripper_control.py`

- [ ] **Step 1: Write the failing tests**

```python
import pytest

from aloha.gripper_control import configure_follower_gripper_mode


def _capture(name):
    calls = []
    configure_follower_gripper_mode(
        name,
        object(),
        set_operating_modes=lambda *args, **kwargs: calls.append((args, kwargs)),
    )
    return calls


def test_left_follower_uses_finite_profile():
    calls = _capture("follower_left")
    assert calls[0][1] == {
        "profile_type": "velocity",
        "profile_velocity": 50,
        "profile_acceleration": 10,
    }


def test_right_follower_preserves_zero_profile():
    calls = _capture("follower_right")
    assert calls[0][1] == {
        "profile_type": "velocity",
        "profile_velocity": 0,
        "profile_acceleration": 0,
    }


def test_unknown_follower_is_rejected():
    with pytest.raises(ValueError, match="unsupported follower"):
        _capture("follower_center")
```

- [ ] **Step 2: Run the tests and verify RED**

Run:

```bash
pytest -q tests/test_gripper_control.py
```

Expected: collection fails because `aloha.gripper_control` does not exist.

- [ ] **Step 3: Add the minimal policy module**

```python
from collections.abc import Callable
from typing import Any

_FOLLOWER_PROFILES = {
    "follower_left": ("velocity", 50, 10),
    "follower_right": ("velocity", 0, 0),
}


def configure_follower_gripper_mode(
    follower_name: str,
    follower: Any,
    *,
    set_operating_modes: Callable[..., None],
) -> None:
    try:
        profile_type, profile_velocity, profile_acceleration = (
            _FOLLOWER_PROFILES[follower_name]
        )
    except KeyError as exc:
        raise ValueError(f"unsupported follower: {follower_name}") from exc
    set_operating_modes(
        follower,
        "single",
        "gripper",
        "current_based_position",
        profile_type=profile_type,
        profile_velocity=profile_velocity,
        profile_acceleration=profile_acceleration,
    )
```

- [ ] **Step 4: Run the tests and verify GREEN**

Run:

```bash
pytest -q tests/test_gripper_control.py
```

Expected: 3 tests pass.

### Task 3: Route every lifecycle transition through the policy

**Files:**
- Modify: `aloha/episode_attempt.py`
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_attempt_loop.py`
- Modify: `tests/test_interbotix_service.py`

- [ ] **Step 1: Add failing lifecycle tests**

Update the return and restore tests to pass a
`configure_follower_gripper(name, bot)` callback and assert calls for both
`follower_left` and `follower_right`. Add explicit service-wrapper assertions
for `profile_type`, `profile_velocity`, and `profile_acceleration`.

- [ ] **Step 2: Run focused tests and verify RED**

Run:

```bash
pytest -q tests/test_attempt_loop.py tests/test_interbotix_service.py
```

Expected: failures because lifecycle helpers do not accept the configurator and
the recorder bounded wrapper does not forward profile values.

- [ ] **Step 3: Implement the minimal lifecycle routing**

Change return/restore follower loops from `.values()` to `.items()` and replace
their direct follower-gripper mode calls with:

```python
configure_follower_gripper(follower_name, follower)
```

Extend `_set_operating_modes_bounded` with defaulted profile arguments and
forward them to `set_operating_modes_with_timeout`. Define one recorder callback
that binds the pure policy to this bounded wrapper. Apply it to the left follower
in opening and pass it to return/restore helpers. Keep opening's existing direct
SDK call for the right follower.

- [ ] **Step 4: Run focused tests and verify GREEN**

Run:

```bash
pytest -q tests/test_gripper_control.py \
  tests/test_attempt_loop.py \
  tests/test_interbotix_service.py
```

Expected: all focused tests pass.

### Task 4: Verify integration and repository state

**Files:**
- Verify all modified files.

- [ ] **Step 1: Run the full test suite**

Run:

```bash
pytest -q
```

Expected: all tests pass with zero failures.

- [ ] **Step 2: Compile modified Python**

Run:

```bash
python3 -m py_compile \
  aloha/gripper_control.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py
```

Expected: exit status 0 and no output.

- [ ] **Step 3: Inspect the diff and assert scope**

Run:

```bash
git diff --check
git diff --stat
git diff -- \
  aloha/gripper_control.py \
  aloha/episode_attempt.py \
  scripts/record_episodes_copy.py \
  tests/test_gripper_control.py \
  tests/test_attempt_loop.py \
  tests/test_interbotix_service.py
```

Expected: no YAML changes, no current-limit changes, and no command-filtering
changes.

- [ ] **Step 4: Commit**

```bash
git add aloha/gripper_control.py aloha/episode_attempt.py \
  scripts/record_episodes_copy.py tests/test_gripper_control.py \
  tests/test_attempt_loop.py tests/test_interbotix_service.py
git commit -m "fix: limit left gripper correction profile"
```
