# ALOHA Safe-Sleep Settle V2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make ALOHA safe recovery accept official in-limit sleep poses, verify post-torque stability instead of powered-target retention, and plan both safe-sleep motion segments with a two-second minimum.

**Architecture:** Keep powered target validation and post-torque stability as two separate safety gates inside `aloha.safe_sleep`. Select physical-limit margin by target provenance, make `plan_motion_duration` caller-configurable, and pass a dedicated safe-sleep timing constant through both recovery entry points without changing the recorder opening ceremony.

**Tech Stack:** Python 3, ROS 2 Humble/Interbotix runtime interfaces, pytest, Git, device-free Docker regression.

---

## File Map

- `aloha/safe_motion.py`: validate caller-selected positive motion floors while
  preserving speed-derived expansion and the existing four-second default.
- `aloha/safe_sleep.py`: own safe-sleep defaults, provenance-aware target
  validation, powered pose verification, and bounded post-torque stability
  verification.
- `aloha/safe_sleep_runtime.py`: keep the deprecated CLI compatibility flag
  but remove the incorrect four-second guarantee from its help.
- `scripts/sleep.py`: pass the dedicated safe-sleep floor to standalone
  recovery.
- `scripts/record_episodes_copy.py`: pass the dedicated safe-sleep floor to
  recorder recovery while retaining the opening HOME constant.
- `tests/test_safe_motion.py`: cover two-second and invalid motion floors.
- `tests/test_safe_sleep.py`: cover target provenance, stable settling,
  continued movement, invalid feedback, and per-segment timing.
- `tests/test_sleep_cli.py`: cover standalone timing wiring and CLI wording.
- `tests/test_current_pose_recorder_integration.py`: cover recorder recovery
  timing separately from opening timing.

## Baseline

The isolated branch starts at safe-recovery commit `b25b8ec` plus the approved
design and plan documents. On the local Python environment:

```text
python3 -m pytest -q \
  tests/test_safe_motion.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py

39 passed
```

`tests/test_current_pose_recorder_integration.py` cannot import locally because
`dm_env` is absent. Run that file and the complete suite in the approved
device-free ROS/Interbotix container; do not install host dependencies or
attach robot devices to make it pass locally.

### Task 1: Permit a caller-selected two-second motion floor

**Files:**

- Modify: `tests/test_safe_motion.py:19-50`
- Modify: `aloha/safe_motion.py:14-44`

- [ ] **Step 1: Replace the old hard-floor tests with caller-floor tests**

Replace the three duration tests at the top of
`tests/test_safe_motion.py` with:

```python
def test_duration_uses_caller_selected_two_second_floor():
    assert plan_motion_duration(
        current=[0.0, 0.0],
        target=[0.1, 0.2],
        minimum_seconds=2.0,
        max_joint_speed=0.4,
    ) == 2.0


def test_duration_default_remains_four_seconds():
    assert plan_motion_duration(
        current=[0.0],
        target=[0.1],
    ) == 4.0


def test_duration_expands_for_large_joint_delta():
    assert plan_motion_duration(
        current=[0.0],
        target=[2.0],
        minimum_seconds=2.0,
        max_joint_speed=0.4,
    ) == 5.0


@pytest.mark.parametrize(
    "minimum_seconds",
    [0.0, -0.1, float("nan"), float("inf"), True],
)
def test_duration_rejects_invalid_minimum(minimum_seconds):
    with pytest.raises(ValueError, match="minimum_seconds"):
        plan_motion_duration(
            [0.0],
            [0.1],
            minimum_seconds=minimum_seconds,
        )


def test_duration_rejects_invalid_speed_and_pose_lengths():
    with pytest.raises(ValueError, match="max_joint_speed"):
        plan_motion_duration([0.0], [0.1], max_joint_speed=0.0)
    with pytest.raises(ValueError, match="same non-zero length"):
        plan_motion_duration([0.0], [0.1, 0.2])
```

- [ ] **Step 2: Run the new tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_motion.py::test_duration_uses_caller_selected_two_second_floor \
  tests/test_safe_motion.py::test_duration_default_remains_four_seconds \
  tests/test_safe_motion.py::test_duration_expands_for_large_joint_delta \
  tests/test_safe_motion.py::test_duration_rejects_invalid_minimum \
  tests/test_safe_motion.py::test_duration_rejects_invalid_speed_and_pose_lengths
```

Expected: the two-second and invalid-minimum cases fail because the current
implementation enforces `minimum_seconds >= 4.0` and does not consistently
reject all invalid types.

- [ ] **Step 3: Replace the hard-coded four-second validation**

In `plan_motion_duration()`, replace the first validation block with:

```python
    if (
        isinstance(minimum_seconds, bool)
        or not isinstance(minimum_seconds, (int, float))
        or minimum_seconds <= 0
        or not math.isfinite(minimum_seconds)
    ):
        raise ValueError("minimum_seconds must be positive and finite")
```

Keep the signature default `minimum_seconds: float = 4.0` and keep the return
formula unchanged:

```python
    return max(
        float(minimum_seconds),
        max_delta / float(max_joint_speed),
    )
```

- [ ] **Step 4: Run the motion tests and verify GREEN**

Run:

```bash
python3 -m pytest -q tests/test_safe_motion.py
```

Expected: all `test_safe_motion.py` tests pass; two seconds is accepted, the
default stays four seconds, and a two-radian move at `0.4 rad/s` takes five
seconds.

- [ ] **Step 5: Commit the motion-floor change**

```bash
git add aloha/safe_motion.py tests/test_safe_motion.py
git commit -m "fix: allow caller selected safe motion floor"
```

### Task 2: Apply limit margin only to configured sleep overrides

**Files:**

- Modify: `tests/test_safe_sleep.py:75-135`
- Modify: `aloha/safe_sleep.py:406-470`

- [ ] **Step 1: Add target-provenance and metadata tests**

Add after `test_model_pose_is_used_when_no_machine_override_exists()`:

```python
def test_model_pose_inside_true_limit_but_inside_margin_is_accepted():
    info = group_info(
        names=("shoulder",),
        sleep=(-1.880,),
        lower=(-1.885,),
        upper=(1.990,),
    )

    assert resolve_safe_sleep_target(
        "leader_left",
        info,
        {},
        limit_margin_rad=0.010,
    ) == (-1.880,)


def test_configured_pose_inside_margin_is_rejected():
    info = group_info(
        names=("shoulder",),
        sleep=(-1.880,),
        lower=(-1.885,),
        upper=(1.990,),
    )

    with pytest.raises(ValueError, match="inside limits"):
        resolve_safe_sleep_target(
            "leader_left",
            info,
            {"leader_left": {"shoulder": -1.880}},
            limit_margin_rad=0.010,
        )


@pytest.mark.parametrize(
    "lower,upper,sleep,match",
    [
        ((1.0,), (-1.0,), (0.0,), "ordered"),
        ((float("nan"),), (1.0,), (0.0,), "finite"),
        ((-1.0,), (float("inf"),), (0.0,), "finite"),
        ((-1.0,), (1.0,), (1.1,), "inside limits"),
    ],
)
def test_invalid_model_limit_metadata_or_pose_is_rejected(
    lower,
    upper,
    sleep,
    match,
):
    info = group_info(
        names=("shoulder",),
        sleep=sleep,
        lower=lower,
        upper=upper,
    )

    with pytest.raises(ValueError, match=match):
        resolve_safe_sleep_target("leader_left", info, {})
```

- [ ] **Step 2: Run the new target tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_sleep.py::test_model_pose_inside_true_limit_but_inside_margin_is_accepted \
  tests/test_safe_sleep.py::test_configured_pose_inside_margin_is_rejected \
  tests/test_safe_sleep.py::test_invalid_model_limit_metadata_or_pose_is_rejected
```

Expected: the official shoulder pose is rejected by the old margin logic, and
unordered limits do not produce the required metadata error.

- [ ] **Step 3: Make target validation provenance-aware**

In `resolve_safe_sleep_target()`, validate the public margin argument before
target selection:

```python
    if (
        isinstance(limit_margin_rad, bool)
        or not isinstance(limit_margin_rad, (int, float))
        or not math.isfinite(limit_margin_rad)
        or limit_margin_rad < 0
    ):
        raise ValueError(
            "limit_margin_rad must be non-negative and finite"
        )
```

Resolve the target and active margin with:

```python
    configured_pose = configured.get(robot_name)
    if configured_pose is None:
        target = model_sleep
        active_margin = 0.0
    else:
        if set(configured_pose) != set(names):
            missing = sorted(set(names) - set(configured_pose))
            extra = sorted(set(configured_pose) - set(names))
            raise ValueError(
                f"{robot_name} safe pose joint names do not exactly match; "
                f"missing={missing}, extra={extra}"
            )
        target = tuple(float(configured_pose[name]) for name in names)
        active_margin = float(limit_margin_rad)
```

Replace the per-joint validation loop with:

```python
    for name, value, lower, upper in zip(
        names,
        target,
        lower_limits,
        upper_limits,
    ):
        if not all(math.isfinite(item) for item in (value, lower, upper)):
            raise ValueError(
                f"{robot_name}.{name} target and limits must be finite"
            )
        if lower > upper:
            raise ValueError(
                f"{robot_name}.{name} limits must be ordered "
                f"[{lower:.3f}, {upper:.3f}]"
            )
        if value < lower + active_margin or value > upper - active_margin:
            raise ValueError(
                f"{robot_name}.{name} target {value:.3f} must remain "
                f"inside limits [{lower:.3f}, {upper:.3f}] by "
                f"{active_margin:.3f} rad"
            )
    return target
```

Delete the old unconditional margin validation and loop so there is one target
validation path.

- [ ] **Step 4: Run all safe-sleep target tests and verify GREEN**

Run:

```bash
python3 -m pytest -q tests/test_safe_sleep.py -k \
  "pose or target or limit"
```

Expected: official in-limit poses pass with no inner margin; configured poses
still require exact names and `0.010 rad`; invalid metadata fails before
preparation.

- [ ] **Step 5: Commit the target-policy change**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py
git commit -m "fix: trust in-limit model sleep poses"
```

### Task 3: Verify post-torque stability within one bounded window

**Files:**

- Modify: `tests/test_safe_sleep.py:180-520`
- Modify: `aloha/safe_sleep.py:14-393`

- [ ] **Step 1: Update the successful recovery fixture for a baseline plus three transitions**

In `test_default_sleep_uses_independent_scope_and_verifies_target()`, use nine
position reads:

```python
    positions = iter(
        [
            [0.0, 0.0],
            [0.1, 0.1],
            [0.2, 0.3],
            [0.2, 0.3],
            [0.2, 0.3],
            [0.45, 0.55],
            [0.46, 0.54],
            [0.45, 0.55],
            [0.46, 0.54],
        ]
    )
```

Change the fresh-sample assertion and add diagnostics assertions:

```python
    assert calls.count(("fresh", {"leader_left"}, 1)) == 7
    result = report.results["leader_left"]
    assert result.max_error_rad == 0.01
    assert "target displacement=0.260 rad" in result.reason
```

- [ ] **Step 2: Replace the old target-drift failure with stability behavior tests**

Replace `test_post_torque_drift_fails_closed()` with:

```python
def test_large_torque_off_displacement_then_stability_is_verified():
    robot = robot_with_group(
        names=("waist",),
        sleep=(0.2,),
        lower=(-2.0,),
        upper=(2.0,),
    )

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, names, **_kwargs):
            return {name: snapshot(name) for name in names}

    positions = iter(
        [
            [0.0],
            [0.1],
            [0.2],
            [0.2],
            [0.2],
            [0.55],
            [0.56],
            [0.55],
            [0.56],
        ]
    )
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: None,
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 2.0,
        settle_error_rad=0.02,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.SLEPT_VERIFIED
    assert result.torque_off_verified
    assert result.max_error_rad == 0.01
    assert "target displacement=0.360 rad" in result.reason
    assert report.safe_to_stop
```

Add a deterministic timeout case:

```python
def test_continued_post_torque_motion_fails_after_one_window():
    robot = robot_with_group(
        names=("waist",),
        sleep=(0.2,),
        lower=(-2.0,),
        upper=(2.0,),
    )

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, names, **_kwargs):
            return {name: snapshot(name) for name in names}

    clock_values = iter([0.0, 0.0, 0.25, 0.50, 0.75, 1.10])
    positions = iter(
        [
            [0.0],
            [0.1],
            [0.2],
            [0.2],
            [0.2],
            [0.35],
            [0.40],
            [0.45],
            [0.50],
        ]
    )
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: None,
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 2.0,
        settle_error_rad=0.02,
        gate_timeout=1.0,
        verification_clock=lambda: next(clock_values),
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "verify_settle"
    assert not result.torque_off_verified
    assert result.max_error_rad == 0.05
    assert "did not stabilize" in result.reason
    assert not report.safe_to_stop
```

Add invalid powerless feedback coverage:

```python
def test_non_finite_post_torque_sample_fails_closed():
    robot = robot_with_group(
        names=("waist",),
        sleep=(0.2,),
        lower=(-2.0,),
        upper=(2.0,),
    )

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, names, **_kwargs):
            return {name: snapshot(name) for name in names}

    positions = iter(
        [
            [0.0],
            [0.1],
            [0.2],
            [0.2],
            [0.2],
            [0.4],
            [float("nan")],
        ]
    )
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: None,
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 2.0,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "verify_settle"
    assert not result.torque_off_verified
    assert "finite" in result.reason
```

- [ ] **Step 3: Run the stability tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_sleep.py::test_default_sleep_uses_independent_scope_and_verifies_target \
  tests/test_safe_sleep.py::test_large_torque_off_displacement_then_stability_is_verified \
  tests/test_safe_sleep.py::test_continued_post_torque_motion_fails_after_one_window \
  tests/test_safe_sleep.py::test_non_finite_post_torque_sample_fails_closed
```

Expected: the old verifier rejects the large stable displacement, lacks
`verification_clock`, and cannot produce the stability diagnostics.

- [ ] **Step 4: Add constants and thread a monotonic clock into recovery**

Below `SAFE_HOME_POSITIONS` in `aloha/safe_sleep.py`, add:

```python
SAFE_SLEEP_MIN_SECONDS = 2.0
POST_TORQUE_STABILITY_RAD = 0.02
```

Change the relevant `recover_robots_to_sleep()` defaults to:

```python
    minimum_seconds: float = SAFE_SLEEP_MIN_SECONDS,
    settle_error_rad: float = POST_TORQUE_STABILITY_RAD,
    verification_clock: Callable[[], float] = time.monotonic,
```

Add `verification_clock` to `_sleep_one_robot()`:

```python
    verification_clock: Callable[[], float],
```

Pass it from the nested `sleep_one()` call:

```python
                verification_clock=verification_clock,
```

- [ ] **Step 5: Implement the bounded stability verifier**

Add below `_verify_pose_samples()`:

```python
def _verify_stable_samples(
    *,
    robot_name: str,
    robot,
    health,
    scope,
    read_positions: Callable[[object], Sequence[float]],
    target: Sequence[float],
    required_transitions: int,
    max_age: float,
    timeout: float,
    stop_requested: Callable[[], bool],
    tolerance: float,
    clock: Callable[[], float],
) -> tuple[float | None, float | None, str | None]:
    deadline = clock() + timeout
    previous: tuple[float, ...] | None = None
    stable_transitions = 0
    maximum_stable_delta = 0.0
    maximum_observed_delta = 0.0
    maximum_target_displacement = 0.0
    sample_index = 0

    while stable_transitions < required_transitions:
        remaining = deadline - clock()
        if remaining <= 0:
            return (
                maximum_observed_delta,
                maximum_target_displacement,
                "post-torque stability did not stabilize for "
                f"{required_transitions} consecutive transitions within "
                f"{timeout:.3f}s; max step="
                f"{maximum_observed_delta:.3f} rad; target displacement="
                f"{maximum_target_displacement:.3f} rad",
            )

        health.wait_for_fresh(
            {robot_name},
            consecutive=1,
            max_age=max_age,
            timeout=remaining,
            stop_requested=stop_requested,
        )
        scope.raise_if_faulted()
        sample_index += 1
        try:
            positions = tuple(
                float(value) for value in read_positions(robot)
            )
            target_displacement = _maximum_joint_error(
                positions,
                target,
            )
            if previous is None:
                delta = None
            else:
                delta = _maximum_joint_error(positions, previous)
        except (TypeError, ValueError) as exc:
            return (
                None,
                None,
                f"post-torque stability sample {sample_index} "
                f"is invalid: {exc}",
            )

        maximum_target_displacement = max(
            maximum_target_displacement,
            target_displacement,
        )
        if delta is not None:
            maximum_observed_delta = max(
                maximum_observed_delta,
                delta,
            )
            if delta <= tolerance:
                stable_transitions += 1
                maximum_stable_delta = max(
                    maximum_stable_delta,
                    delta,
                )
            else:
                stable_transitions = 0
                maximum_stable_delta = 0.0
        previous = positions

    return (
        maximum_stable_delta,
        maximum_target_displacement,
        None,
    )
```

This loop passes the remaining overall deadline to each health wait; it does
not grant a fresh full timeout per sample.

- [ ] **Step 6: Replace post-torque target verification with stability verification**

Replace the post-`settle_sleep()` `_verify_pose_samples()` call with:

```python
        (
            settle_error,
            target_displacement,
            verification_error,
        ) = _verify_stable_samples(
            robot_name=robot_name,
            robot=robot,
            health=health,
            scope=scope,
            read_positions=read_positions,
            target=target_sleep,
            required_transitions=verification_samples,
            max_age=idle_timeout,
            timeout=gate_timeout,
            stop_requested=stop_requested,
            tolerance=settle_error_rad,
            clock=verification_clock,
        )
```

Keep the existing failed result shape:

```python
        if verification_error is not None:
            return RobotSleepResult(
                robot_name=robot_name,
                status=SleepStatus.FAILED,
                max_error_rad=settle_error,
                reason=verification_error,
                phase="verify_settle",
                torque_off_verified=False,
            )
```

Replace the successful result with:

```python
    return RobotSleepResult(
        robot_name=robot_name,
        status=SleepStatus.SLEPT_VERIFIED,
        max_error_rad=settle_error,
        reason=(
            "sleep pose and torque-off stability verified; "
            f"max step={settle_error:.3f} rad; "
            f"target displacement={target_displacement:.3f} rad"
        ),
        phase="complete",
        torque_off_verified=True,
    )
```

- [ ] **Step 7: Run safe-sleep tests and verify GREEN**

Run:

```bash
python3 -m pytest -q tests/test_safe_sleep.py
```

Expected: all tests pass. Powered feedback still requires three target-relative
samples; powerless feedback requires a baseline and three stable transitions;
continued movement and invalid feedback keep `safe_to_stop` false.

- [ ] **Step 8: Commit the stability-gate change**

```bash
git add aloha/safe_sleep.py tests/test_safe_sleep.py
git commit -m "fix: verify post torque arm stability"
```

### Task 4: Wire two-second safe-sleep timing without changing opening HOME

**Files:**

- Modify: `tests/test_safe_sleep.py`
- Modify: `tests/test_sleep_cli.py`
- Modify: `tests/test_current_pose_recorder_integration.py:160-170,438-475`
- Modify: `aloha/safe_sleep_runtime.py:50-65`
- Modify: `scripts/sleep.py:24-26,301-318`
- Modify: `scripts/record_episodes_copy.py:89-95,203-204,1725-1752`

- [ ] **Step 1: Add a unit test proving both recovery segments receive two seconds**

Add to `tests/test_safe_sleep.py`:

```python
def test_safe_sleep_default_plans_home_and_sleep_with_two_seconds():
    robot = robot_with_group(
        names=("waist",),
        sleep=(0.2,),
        lower=(-2.0,),
        upper=(2.0,),
    )
    planned = []

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, names, **_kwargs):
            return {name: snapshot(name) for name in names}

    positions = iter(
        [
            [0.0],
            [0.1],
            [0.2],
            [0.2],
            [0.2],
            [0.3],
            [0.3],
            [0.3],
            [0.3],
        ]
    )

    def plan_duration(_current, _target, **kwargs):
        planned.append(
            (
                kwargs["minimum_seconds"],
                kwargs["max_joint_speed"],
            )
        )
        return kwargs["minimum_seconds"]

    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: None,
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=plan_duration,
    )

    assert report.safe_to_stop
    assert planned == [(2.0, 0.4), (2.0, 0.4)]
```

- [ ] **Step 2: Add standalone CLI and source wiring tests**

Add to `tests/test_sleep_cli.py`:

```python
def test_fast_sleep_help_does_not_claim_a_four_second_floor(capsys):
    with pytest.raises(SystemExit) as exc_info:
        parse_sleep_args(["--help"])

    assert exc_info.value.code == 0
    assert "4 second safety floor" not in capsys.readouterr().out


def test_manual_sleep_uses_dedicated_safe_sleep_floor():
    source = (
        Path(__file__).resolve().parents[1] / "scripts" / "sleep.py"
    ).read_text(encoding="utf-8")

    assert "SAFE_SLEEP_MIN_SECONDS" in source
    assert "minimum_seconds=SAFE_SLEEP_MIN_SECONDS" in source
```

- [ ] **Step 3: Add recorder recovery timing coverage**

Add beside
`test_opening_defaults_preserve_official_floor_and_speed_limit()` in
`tests/test_current_pose_recorder_integration.py`:

```python
def test_recorder_recovery_uses_two_seconds_but_opening_stays_four(
    monkeypatch,
):
    recorder = load_recorder()
    captured = {}
    expected_report = SafeSleepReport(results={})
    monkeypatch.setattr(
        recorder,
        "recover_robots_to_sleep",
        lambda **kwargs: captured.update(kwargs) or expected_report,
    )
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=SimpleNamespace(robots={}),
        health=object(),
        health_subscriptions=[],
        dt=0.02,
    )

    report = recorder._recover_runtime_to_sleep(runtime=runtime)

    assert report is expected_report
    assert captured["minimum_seconds"] == 2.0
    assert captured["max_joint_speed"] == 0.4
    assert recorder._OPENING_HOME_MIN_SECONDS == 4.0
```

Keep the existing gravity-inactive test unchanged.

- [ ] **Step 4: Run the host-capable new tests and verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_safe_sleep.py::test_safe_sleep_default_plans_home_and_sleep_with_two_seconds \
  tests/test_sleep_cli.py::test_fast_sleep_help_does_not_claim_a_four_second_floor \
  tests/test_sleep_cli.py::test_manual_sleep_uses_dedicated_safe_sleep_floor
```

Expected: recovery still defaults to four seconds, the help still claims a
four-second floor, and `scripts/sleep.py` does not import the dedicated
constant.

Run the recorder test only inside the device-free ROS/Interbotix container:

```bash
python3 -m pytest -q \
  tests/test_current_pose_recorder_integration.py::test_recorder_recovery_uses_two_seconds_but_opening_stays_four
```

Expected before implementation: failure because runtime recovery passes
`_OPENING_HOME_MIN_SECONDS`.

- [ ] **Step 5: Wire the dedicated constant through standalone recovery**

Change the `scripts/sleep.py` import to:

```python
from aloha.safe_sleep import (
    SAFE_SLEEP_MIN_SECONDS,
    recover_robots_to_sleep,
)
```

Change the recovery argument to:

```python
                    minimum_seconds=SAFE_SLEEP_MIN_SECONDS,
```

In `parse_sleep_args()`, replace the `--fast-sleep` help with:

```python
        help=(
            "Deprecated compatibility flag; safe-recovery timing "
            "is unchanged."
        ),
```

Do not make `args.fast_sleep` alter recovery behavior.

- [ ] **Step 6: Wire the dedicated constant through recorder recovery**

Change the recorder import to:

```python
from aloha.safe_sleep import (
    SAFE_SLEEP_MIN_SECONDS,
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
    recover_robots_to_sleep,
)
```

Change only `_recover_runtime_to_sleep()`:

```python
        minimum_seconds=SAFE_SLEEP_MIN_SECONDS,
```

Keep these opening constants unchanged:

```python
_OPENING_HOME_MIN_SECONDS = 4.0
_OPENING_MAX_JOINT_SPEED = 0.4
```

- [ ] **Step 7: Run timing and gravity tests and verify GREEN**

On the host, run:

```bash
python3 -m pytest -q \
  tests/test_safe_motion.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py
```

Expected: all tests pass, including the two-second recovery timing assertions
and default-inactive gravity tests.

Inside the approved device-free ROS/Interbotix container, run:

```bash
python3 -m pytest -p no:cacheprovider -q \
  tests/test_current_pose_recorder_integration.py
```

Expected: all recorder integration tests pass; recovery uses two seconds,
opening stays four seconds, and inactive gravity never calls the gravity
service.

- [ ] **Step 8: Commit the entry-point wiring**

```bash
git add \
  aloha/safe_sleep_runtime.py \
  scripts/sleep.py \
  scripts/record_episodes_copy.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py \
  tests/test_current_pose_recorder_integration.py
git commit -m "fix: use two second safe sleep segments"
```

### Task 5: Complete device-free verification and review

**Files:**

- Verify: all files changed in Tasks 1-4
- Verify: `docs/superpowers/specs/2026-07-30-safe-sleep-settle-v2-design.md`

- [ ] **Step 1: Run formatting and diff checks**

Run:

```bash
git diff --check b25b8ecee7be73f45e14c336c1ba0a519fbd87ab...HEAD
python3 -m compileall -q \
  aloha/safe_motion.py \
  aloha/safe_sleep.py \
  aloha/safe_sleep_runtime.py \
  scripts/sleep.py \
  scripts/record_episodes_copy.py
```

Expected: both commands exit zero with no whitespace or syntax errors.

- [ ] **Step 2: Run the complete host-capable focused suite**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -p no:cacheprovider -q \
  tests/test_safe_motion.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py
```

Expected: all tests pass. The only permitted output besides the pass summary is
the existing pytest-asyncio deprecation warning.

- [ ] **Step 3: Run the complete suite in the approved no-device container**

The container must retain the previously approved constraints:

```text
Privileged=false
NetworkMode=none
Runtime=runc
Devices=[]
CapDrop=["ALL"]
SecurityOpt=["no-new-privileges"]
ReadonlyRootfs=true
source bind: candidate worktree -> /root/interbotix_ws/src/aloha (read-only)
```

Inside that container, run:

```bash
source /opt/ros/humble/setup.bash
source /root/interbotix_ws/install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest \
  -p no:cacheprovider -q tests
```

Expected: the complete device-free suite passes. No `/dev/ttyUSB*`,
`/dev/serial/*`, host networking, privileged mode, or robot device is attached.

- [ ] **Step 4: Review the final diff against every acceptance criterion**

Run:

```bash
git diff --stat b25b8ecee7be73f45e14c336c1ba0a519fbd87ab...HEAD
git diff -- \
  aloha/safe_motion.py \
  aloha/safe_sleep.py \
  aloha/safe_sleep_runtime.py \
  scripts/sleep.py \
  scripts/record_episodes_copy.py \
  tests/test_safe_motion.py \
  tests/test_safe_sleep.py \
  tests/test_sleep_cli.py \
  tests/test_current_pose_recorder_integration.py
```

Confirm from the diff and test evidence:

1. official model poses use true physical limits;
2. configured poses retain exact names and `0.010 rad` margin;
3. powered verification still requires three fresh target-relative samples;
4. powerless verification requires three stable transitions within one
   deadline;
5. invalid, stale, continuously moving, or unverifiable arms remain failed;
6. safe-sleep HOME and sleep both receive `2.0 s` and `0.4 rad/s`;
7. recorder opening HOME remains `4.0 s`;
8. gravity compensation remains inactive by default; and
9. `SafeSleepReport.safe_to_stop` remains fail-closed.

- [ ] **Step 5: Record verification evidence without deploying**

Run:

```bash
git status --short --branch
git log --oneline \
  b25b8ecee7be73f45e14c336c1ba0a519fbd87ab..HEAD
```

Expected: only planned commits appear and the worktree is clean. Stop before
merging to 103, restarting a container, or moving any robot. Deployment and
hardware acceptance require a separate explicit authorization.
