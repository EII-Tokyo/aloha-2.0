from types import SimpleNamespace
from pathlib import Path

from aloha.robot_health import RobotHealthSnapshot
from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
    recover_robots_to_sleep,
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
    )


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


def test_default_sleep_uses_independent_scope_and_verifies_target():
    calls = []
    robot = SimpleNamespace(
        arm=SimpleNamespace(
            group_info=SimpleNamespace(
                joint_sleep_positions=[0.2, 0.3],
            )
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
        ]
    )

    report = recover_robots_to_sleep(
        robots={"leader_left": robot},
        health=health,
        prepare_robot=lambda name, _robot: calls.append(
            ("prepare", name)
        ),
        read_positions=lambda _robot: next(positions),
        home_positions=[0.1, 0.1],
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
    assert ("fresh", {"leader_left"}, 3) in calls


def test_default_sleep_rejects_position_outside_tolerance():
    robot = SimpleNamespace(
        arm=SimpleNamespace(
            group_info=SimpleNamespace(
                joint_sleep_positions=[0.2],
            )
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


def test_manual_sleep_uses_isolated_recovery_and_fails_closed():
    source = SLEEP_SCRIPT.read_text(encoding="utf-8")

    assert "recover_robots_to_sleep" in source
    assert "sleep_arms" not in source
    assert "for robot_name, result in report.results.items()" in source
    assert "if not report.safe_to_stop:" in source
    assert "UNSAFE_HOLD" in source
    assert "robot_shutdown" in source
