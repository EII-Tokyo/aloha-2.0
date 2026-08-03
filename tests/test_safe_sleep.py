from types import SimpleNamespace
from pathlib import Path

import pytest

from aloha.robot_health import RobotHealthSnapshot
from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
    recover_robots_to_sleep,
    resolve_safe_sleep_target,
)


ROOT = Path(__file__).resolve().parents[1]
SLEEP_SCRIPT = ROOT / "scripts" / "sleep.py"


def snapshot(name, *, valid=True, age=0.01):
    return RobotHealthSnapshot(
        robot_name=name,
        sequence=10,
        consecutive_valid=10 if valid else 0,
        message_age=age,
        valid=valid,
        reason=None if valid else "joint_state_stale",
    )


class SnapshotHealth:
    def __init__(self, snapshots):
        self.snapshots = snapshots

    def snapshot(self, name):
        return self.snapshots[name]


def four_robots():
    return {
        "follower_right": object(),
        "leader_right": object(),
        "follower_left": object(),
        "leader_left": object(),
    }


def slept(name):
    return RobotSleepResult(
        robot_name=name,
        status=SleepStatus.SLEPT_VERIFIED,
        max_error_rad=0.01,
        reason="verified",
        phase="complete",
        torque_off_verified=True,
    )


def group_info(
    *,
    names=("waist", "shoulder"),
    sleep=(0.2, -1.0),
    lower=(-2.0, -1.85),
    upper=(2.0, 1.85),
):
    return SimpleNamespace(
        joint_names=list(names),
        joint_sleep_positions=list(sleep),
        joint_lower_limits=list(lower),
        joint_upper_limits=list(upper),
    )


def robot_with_group(**kwargs):
    return SimpleNamespace(
        arm=SimpleNamespace(group_info=group_info(**kwargs))
    )


def test_named_pose_is_resolved_in_group_joint_order():
    assert resolve_safe_sleep_target(
        "follower_left",
        group_info(),
        {
            "follower_left": {
                "shoulder": -1.84,
                "waist": 0.0,
            }
        },
        limit_margin_rad=0.01,
    ) == (0.0, -1.84)


def test_model_pose_is_used_when_no_machine_override_exists():
    assert resolve_safe_sleep_target(
        "leader_left",
        group_info(),
        {},
        limit_margin_rad=0.01,
    ) == (0.2, -1.0)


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


@pytest.mark.parametrize(
    "configured,match",
    [
        ({"waist": 0.0}, "joint names"),
        (
            {"waist": 0.0, "shoulder": -1.0, "extra": 0.0},
            "joint names",
        ),
        (
            {"waist": 0.0, "shoulder": float("nan")},
            "finite",
        ),
        (
            {"waist": 0.0, "shoulder": -1.85},
            "inside limits",
        ),
    ],
)
def test_invalid_named_pose_fails_before_prepare(configured, match):
    calls = []
    report = recover_robots_to_sleep(
        robots={"follower_left": robot_with_group()},
        health=SnapshotHealth(
            {"follower_left": snapshot("follower_left")}
        ),
        safe_sleep_positions={"follower_left": configured},
        prepare_robot=lambda *_args: calls.append("prepare"),
        read_positions=lambda _robot: [0.0, 0.0],
        home_positions=[0.0, 0.0],
    )

    result = report.results["follower_left"]
    assert result.status is SleepStatus.FAILED
    assert match in result.reason
    assert calls == []


def test_unresponsive_robot_does_not_block_other_sleep_attempts():
    robots = four_robots()
    health = SnapshotHealth(
        {
            name: snapshot(
                name,
                valid=name != "leader_left",
                age=1.0 if name == "leader_left" else 0.01,
            )
            for name in robots
        }
    )
    attempted = []

    def sleep_one(name, _robot):
        attempted.append(name)
        return slept(name)

    report = recover_robots_to_sleep(
        robots=robots,
        health=health,
        sleep_one=sleep_one,
    )

    assert (
        report.results["leader_left"].status
        is SleepStatus.UNRESPONSIVE
    )
    assert attempted == [
        "leader_right",
        "follower_left",
        "follower_right",
    ]


def test_one_sleep_failure_does_not_block_later_robots():
    robots = four_robots()
    health = SnapshotHealth(
        {name: snapshot(name) for name in robots}
    )
    attempted = []

    def sleep_one(name, _robot):
        attempted.append(name)
        if name == "leader_right":
            raise RuntimeError("injected motion failure")
        return slept(name)

    report = recover_robots_to_sleep(
        robots=robots,
        health=health,
        sleep_one=sleep_one,
    )

    assert attempted == [
        "leader_left",
        "leader_right",
        "follower_left",
        "follower_right",
    ]
    assert (
        report.results["leader_right"].status
        is SleepStatus.FAILED
    )
    assert (
        report.results["follower_right"].status
        is SleepStatus.SLEPT_VERIFIED
    )


def test_report_is_safe_only_when_every_robot_is_verified():
    partial_report = SafeSleepReport(
        results={
            "leader_left": slept("leader_left"),
            "leader_right": RobotSleepResult(
                robot_name="leader_right",
                status=SleepStatus.UNRESPONSIVE,
                max_error_rad=None,
                reason="stale",
            ),
        }
    )
    complete_report = SafeSleepReport(
        results={
            "leader_left": slept("leader_left"),
            "leader_right": slept("leader_right"),
        }
    )

    assert not partial_report.safe_to_stop
    assert complete_report.safe_to_stop
    assert not SafeSleepReport(results={}).safe_to_stop


@pytest.mark.parametrize(
    "kwargs,match",
    [
        ({"max_error_rad": float("nan")}, "max_error_rad"),
        ({"settle_error_rad": 0.0}, "settle_error_rad"),
        ({"settle_seconds": -0.1}, "settle_seconds"),
        ({"verification_samples": 0}, "verification_samples"),
    ],
)
def test_invalid_verification_limits_are_rejected(kwargs, match):
    with pytest.raises(ValueError, match=match):
        recover_robots_to_sleep(
            robots={"leader_left": object()},
            health=object(),
            sleep_one=lambda *_args: slept("leader_left"),
            **kwargs,
        )


def test_default_sleep_uses_independent_scope_and_verifies_target():
    calls = []
    robot = SimpleNamespace(
        arm=SimpleNamespace(
            group_info=group_info(
                sleep=(0.2, 0.3),
            ),
        )
    )

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            calls.append("scope_enter")
            return self

        def __exit__(self, *_args):
            calls.append("scope_exit")

        def raise_if_faulted(self):
            calls.append("health_check")

    class Health(SnapshotHealth):
        def arm_scope(self, names, *, phase, max_age, latch_global):
            calls.append(
                ("scope", names, phase, max_age, latch_global)
            )
            return Scope()

        def wait_for_fresh(self, names, **kwargs):
            calls.append(("fresh", names, kwargs["consecutive"]))
            return {name: snapshot(name) for name in names}

    health = Health({"leader_left": snapshot("leader_left")})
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

    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=health,
        prepare_robot=lambda name, _robot: calls.append(
            ("prepare", name)
        ),
        torque_off_robot=lambda name, _robot: calls.append(
            ("torque_off", name)
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1, 0.1],
        settle_sleep=lambda seconds: calls.append(
            ("settle", seconds)
        ),
        move_guarded=lambda **kwargs: calls.append(
            ("move", tuple(kwargs["targets"]["leader_left"]))
        ),
        plan_duration=lambda *_args, **_kwargs: 4.0,
    )

    assert report.safe_to_stop
    assert (
        "scope",
        {"leader_left"},
        "safe_sleep:leader_left",
        0.3,
        False,
    ) in calls
    assert ("move", (0.1, 0.1)) in calls
    assert ("move", (0.2, 0.3)) in calls
    assert calls.count(("fresh", {"leader_left"}, 1)) == 7
    assert ("torque_off", "leader_left") in calls
    assert ("settle", 0.5) in calls
    result = report.results["leader_left"]
    assert result.torque_off_verified
    assert result.phase == "complete"
    assert result.max_error_rad == 0.01
    assert "target displacement=0.260 rad" in result.reason


def test_safe_sleep_prepares_then_requires_fresh_feedback_before_scope():
    events = []
    robot = robot_with_group(sleep=(0.2, 0.3))

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            events.append("scope_enter")
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, names, **kwargs):
            events.append(
                (
                    "fresh",
                    names,
                    kwargs["consecutive"],
                    kwargs["max_age"],
                    kwargs["timeout"],
                )
            )
            return {name: snapshot(name) for name in names}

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

    def read_positions(_robot):
        events.append("read_positions")
        return next(positions)

    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: events.append("prepare"),
        torque_off_robot=lambda *_args: None,
        read_positions=read_positions,
        home_positions=[0.1, 0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 2.0,
    )

    post_prepare_gate = ("fresh", {"leader_left"}, 3, 0.3, 2.0)
    assert report.safe_to_stop
    assert events.index("prepare") < events.index(post_prepare_gate)
    assert events.index(post_prepare_gate) < events.index("scope_enter")
    assert events.index("scope_enter") < events.index("read_positions")


def test_safe_sleep_does_not_move_when_post_prepare_feedback_fails():
    calls = []

    class Scope:
        def __init__(self):
            import threading

            self.fault_event = threading.Event()

        def __enter__(self):
            calls.append("scope_enter")
            return self

        def __exit__(self, *_args):
            return None

        def raise_if_faulted(self):
            return None

    class Health(SnapshotHealth):
        def arm_scope(self, *_args, **_kwargs):
            return Scope()

        def wait_for_fresh(self, _names, **kwargs):
            assert kwargs["consecutive"] == 3
            raise RuntimeError("feedback did not recover")

    report = recover_robots_to_sleep(
        robots={"leader_left": robot_with_group()},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: calls.append("prepare"),
        torque_off_robot=lambda *_args: pytest.fail(
            "torque-off verification must not run"
        ),
        read_positions=lambda _robot: pytest.fail(
            "positions must not be read without fresh feedback"
        ),
        home_positions=[0.0, 0.0],
        move_guarded=lambda **_kwargs: pytest.fail(
            "motion must not start without fresh feedback"
        ),
    )

    result = report.results["leader_left"]
    assert calls == ["prepare"]
    assert result.status is SleepStatus.FAILED
    assert "feedback did not recover" in result.reason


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


def test_default_sleep_rejects_position_outside_tolerance():
    robot = SimpleNamespace(
        arm=SimpleNamespace(
            group_info=group_info(
                names=("waist",),
                sleep=(0.2,),
                lower=(-2.0,),
                upper=(2.0,),
            ),
        )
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

    positions = iter([[0.0], [0.1], [0.35]])
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: pytest.fail(
            "out-of-tolerance pose must retain torque"
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 4.0,
        max_error_rad=0.10,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.max_error_rad == 0.15
    assert not report.safe_to_stop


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


def test_middle_pre_torque_sample_outside_tolerance_fails_closed():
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

    positions = iter([[0.0], [0.1], [0.2], [0.35], [0.2]])
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: pytest.fail(
            "one bad sample must retain torque"
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 4.0,
        max_error_rad=0.10,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "verify_sleep_pose"
    assert result.max_error_rad == 0.15


def test_non_finite_pose_sample_fails_closed():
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

    positions = iter([[0.0], [0.1], [float("nan")]])
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: pytest.fail(
            "non-finite sample must retain torque"
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 4.0,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "verify_sleep_pose"
    assert "finite" in result.reason


def test_torque_off_failure_is_reported_and_not_verified():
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
        [[0.0], [0.1], [0.2], [0.2], [0.2]]
    )
    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=Health({"leader_left": snapshot("leader_left")}),
        prepare_robot=lambda *_args: None,
        torque_off_robot=lambda *_args: (_ for _ in ()).throw(
            RuntimeError("torque service failed")
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1],
        settle_sleep=lambda _seconds: None,
        move_guarded=lambda **_kwargs: None,
        plan_duration=lambda *_args, **_kwargs: 4.0,
    )

    result = report.results["leader_left"]
    assert result.status is SleepStatus.FAILED
    assert result.phase == "torque_off"
    assert not result.torque_off_verified
    assert "torque service failed" in result.reason


def test_manual_sleep_uses_isolated_recovery_and_fails_closed():
    source = SLEEP_SCRIPT.read_text(encoding="utf-8")

    assert "initialize_ros_context(" in source
    assert "SignalHandlerOptions.NO" in source
    assert "RecoveryLease.acquire(" in source
    assert "RecoveryIdentity(" in source
    assert "initialize_robots_independently(" in source
    assert "merge_initialization_failures(" in source
    assert "retry_failed_initializations(" in source
    assert "gravity_compensation_active=" in source
    assert '"safe_sleep_positions"' in source
    assert "torque_off_robot=" in source
    assert "restore_gripper_idle_modes(" in source
    assert "def configure_follower_gripper(" in source
    set_mode_adapter = source[
        source.index("def set_gripper_operating_modes("):
        source.index("def configure_follower_gripper(")
    ]
    assert "set_operating_modes_with_timeout(" in set_mode_adapter
    assert "timeout_sec=SERVICE_TIMEOUT_SECONDS" in set_mode_adapter
    assert "**profile_kwargs" in set_mode_adapter
    configure_adapter = source[
        source.index("def configure_follower_gripper("):
        source.index("def torque_gripper(")
    ]
    assert "configure_follower_gripper_mode(" in configure_adapter
    assert (
        "set_operating_modes=set_gripper_operating_modes"
        in configure_adapter
    )
    torque_adapter = source[
        source.index("def torque_gripper("):
        source.index("recovery_attempt = 0")
    ]
    assert "torque_enable_with_timeout(" in torque_adapter
    assert "timeout_sec=SERVICE_TIMEOUT_SECONDS" in torque_adapter
    restore_idle = source.index("restore_gripper_idle_modes(")
    safe_publish = source.index('publish_state("SAFE_TO_STOP"')
    restore_block = source[restore_idle:safe_publish]
    assert (
        "configure_follower_gripper=configure_follower_gripper"
        in restore_block
    )
    assert "torque_enable=torque_gripper" in restore_block
    owner_grace = source.index(
        "SAFE_STATE_OWNER_GRACE_SECONDS",
        safe_publish,
    )
    shutdown = source.index("robot_shutdown(node)", owner_grace)
    assert restore_idle < safe_publish < owner_grace < shutdown
    assert "recover_robots_to_sleep" in source
    assert "sleep_arms" not in source
    assert "for robot_name, result in report.results.items()" in source
    assert "if not report.safe_to_stop:" in source
    assert "UNSAFE_HOLD" in source
    assert "robot_shutdown" in source
