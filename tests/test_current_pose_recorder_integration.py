import importlib.util
from pathlib import Path
from types import SimpleNamespace
import threading

import pytest

from aloha.episode_attempt import AttemptDecision
from aloha.safe_motion import GuardedMotionAborted
from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
)


ROOT = Path(__file__).resolve().parents[1]
RECORDER = ROOT / "scripts" / "record_episodes_copy.py"


def load_recorder():
    spec = importlib.util.spec_from_file_location(
        "record_episodes_current_pose_test",
        RECORDER,
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeHealthScope:
    def __init__(self):
        self.fault_event = threading.Event()

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return None

    def raise_if_faulted(self):
        if self.fault_event.is_set():
            raise RuntimeError("faulted")


class FakeOpeningHealth:
    def arm_scope(self, *_args, **_kwargs):
        return FakeHealthScope()


def fake_opening_robot(name, positions=(0.0,) * 6):
    return SimpleNamespace(
        core=SimpleNamespace(robot_name=name),
        arm=SimpleNamespace(
            get_joint_positions=lambda: list(positions),
        ),
    )


def test_opening_requires_fresh_samples_before_mode_torque_and_motion(
    monkeypatch,
):
    recorder = load_recorder()
    calls = []
    leader = fake_opening_robot("leader_left")
    follower = fake_opening_robot("follower_left")

    monkeypatch.setattr(
        recorder,
        "_wait_for_health_gate",
        lambda *_args, phase, **_kwargs: calls.append(f"fresh:{phase}"),
    )
    monkeypatch.setattr(
        recorder,
        "_configure_opening_pair_modes",
        lambda *_args, **_kwargs: calls.append("set_mode"),
    )
    monkeypatch.setattr(
        recorder,
        "_torque_on_opening_pair",
        lambda *_args, **_kwargs: calls.append("torque_on"),
    )
    monkeypatch.setattr(
        recorder,
        "move_robots_guarded",
        lambda **_kwargs: calls.append("guarded_home"),
    )
    monkeypatch.setattr(recorder, "move_grippers", lambda *_args, **_kwargs: None)

    recorder._prepare_opening_pair(
        suffix="left",
        leader_bot=leader,
        follower_bot=follower,
        health=FakeOpeningHealth(),
        dt=0.02,
        start_arm_qpos=[0.0] * 6,
        leader_gripper_qpos=0.1,
        follower_gripper_qpos=0.2,
        continuous_roll_joints=True,
        opening_home_min_seconds=4.0,
        opening_max_joint_speed=0.4,
        joint_state_idle_timeout=0.75,
        joint_state_moving_timeout=0.30,
        stop_requested=lambda: False,
    )

    assert calls == [
        "fresh:pre_mode:left",
        "set_mode",
        "fresh:post_mode:left",
        "torque_on",
        "fresh:post_torque:left",
        "guarded_home",
    ]


def test_opening_fault_propagates_before_a_second_pair_can_start(monkeypatch):
    recorder = load_recorder()
    calls = []

    def prepare_pair(*, suffix, **_kwargs):
        calls.append(suffix)
        if suffix == "left":
            raise GuardedMotionAborted("injected left fault")

    monkeypatch.setattr(recorder, "_prepare_opening_pair", prepare_pair)

    with pytest.raises(GuardedMotionAborted):
        recorder._prepare_opening_pairs(
            pairs=[
                (
                    "left",
                    fake_opening_robot("leader_left"),
                    fake_opening_robot("follower_left"),
                ),
                (
                    "right",
                    fake_opening_robot("leader_right"),
                    fake_opening_robot("follower_right"),
                ),
            ],
            health=FakeOpeningHealth(),
            dt=0.02,
            selected_start_pose={
                "left_arm": [0.0] * 6,
                "right_arm": [0.0] * 6,
                "left_gripper": 0.5,
                "right_gripper": 0.5,
            },
            continuous_roll_joints=True,
            opening_home_min_seconds=4.0,
            opening_max_joint_speed=0.4,
            joint_state_idle_timeout=0.75,
            joint_state_moving_timeout=0.30,
            stop_requested=lambda: False,
        )

    assert calls == ["left"]


def test_opening_defaults_preserve_official_floor_and_speed_limit():
    recorder = load_recorder()

    assert recorder._OPENING_HOME_MIN_SECONDS == 4.0
    assert recorder._OPENING_MAX_JOINT_SPEED == 0.4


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


def test_opening_gate_rejects_a_previously_latched_health_fault():
    recorder = load_recorder()
    health = SimpleNamespace(
        fault_event=SimpleNamespace(is_set=lambda: True),
        first_fault=SimpleNamespace(
            robot_name="leader_left",
            phase="joint_state_callback",
            reason="invalid_all_minus_pi",
        ),
        wait_for_fresh=lambda *_args, **_kwargs: pytest.fail(
            "latched fault must fail before waiting"
        ),
    )

    with pytest.raises(
        recorder.RobotHealthUnavailable,
        match="invalid_all_minus_pi",
    ):
        recorder._wait_for_health_gate(
            health,
            {"leader_left"},
            phase="pre_mode:left",
            max_age=0.75,
            stop_requested=lambda: False,
        )


def test_health_expected_names_come_from_initialized_robot_interfaces():
    recorder = load_recorder()
    robot = SimpleNamespace(
        core=SimpleNamespace(robot_name="leader_left"),
        arm=SimpleNamespace(
            group_info=SimpleNamespace(
                joint_names=["waist", "shoulder"],
            )
        ),
        gripper=SimpleNamespace(
            gripper_info=SimpleNamespace(
                joint_names=["left_finger"],
            )
        ),
    )

    assert recorder._expected_joint_state_names(robot) == {
        "waist",
        "shoulder",
        "left_finger",
    }


def sleep_report(*, safe):
    status = (
        SleepStatus.SLEPT_VERIFIED
        if safe
        else SleepStatus.UNRESPONSIVE
    )
    return SafeSleepReport(
        results={
            "leader_left": RobotSleepResult(
                robot_name="leader_left",
                status=status,
                max_error_rad=0.01 if safe else None,
                reason="test",
                phase="complete" if safe else "health_gate",
                torque_off_verified=safe,
            )
        }
    )


def fake_finalizer_runtime():
    class Health:
        def __init__(self):
            self.stopped = False

        def stop(self):
            self.stopped = True

    return SimpleNamespace(
        env=SimpleNamespace(robots={"leader_left": object()}),
        health=Health(),
        camera_runtime=None,
        dt=0.02,
    )


def test_runtime_creation_injects_isolated_image_recorder(monkeypatch):
    recorder = load_recorder()
    calls = []
    node = SimpleNamespace(context=object())
    camera = SimpleNamespace(
        image_recorder=object(),
        close=lambda: calls.append("camera_close"),
    )
    robot = SimpleNamespace(
        core=SimpleNamespace(robot_name="leader_left"),
        arm=SimpleNamespace(
            group_info=SimpleNamespace(joint_names=["waist"]),
        ),
        gripper=SimpleNamespace(
            gripper_info=SimpleNamespace(joint_names=["gripper"]),
        ),
    )
    env = SimpleNamespace(robots={"leader_left": robot})

    class Health:
        fault_event = threading.Event()
        first_fault = None

        def start(self):
            calls.append("health_start")

        def stop(self):
            calls.append("health_stop")

    monkeypatch.setattr(
        recorder,
        "create_interbotix_global_node",
        lambda name: calls.append(("create_node", name)) or node,
    )
    monkeypatch.setattr(
        recorder,
        "CameraRuntime",
        SimpleNamespace(
            create=lambda **kwargs: (
                calls.append(("camera_create", kwargs)) or camera
            ),
        ),
        raising=False,
    )
    captured = {}
    monkeypatch.setattr(
        recorder,
        "make_real_env",
        lambda **kwargs: captured.update(kwargs) or env,
    )
    monkeypatch.setattr(
        recorder,
        "robot_startup",
        lambda value: calls.append(("robot_startup", value)),
    )
    monkeypatch.setattr(
        recorder,
        "RobotHealthMonitor",
        lambda **_kwargs: Health(),
    )
    monkeypatch.setattr(
        recorder,
        "attach_joint_state_subscriptions",
        lambda *_args, **_kwargs: [],
    )
    monkeypatch.setattr(
        recorder,
        "publish_safety_state",
        lambda *_args, **_kwargs: None,
    )

    runtime = recorder.create_recorder_runtime(
        config={"fps": 50, "base": False},
        torque_base=False,
        continuous_roll_joints=True,
    )

    assert captured["image_recorder"] is camera.image_recorder
    assert runtime.camera_runtime is camera
    assert ("camera_create", {
        "config": {"fps": 50, "base": False},
        "context": node.context,
    }) in calls


def test_finalizer_closes_camera_after_health_before_robot_shutdown(
    monkeypatch,
):
    recorder = load_recorder()
    calls = []
    runtime = fake_finalizer_runtime()
    runtime.health.stop = lambda: calls.append("health_stop")
    runtime.camera_runtime = SimpleNamespace(
        close=lambda: calls.append("camera_close"),
    )
    monkeypatch.setattr(
        recorder,
        "_SAFE_STOP_CONTROLLER",
        SimpleNamespace(begin_cleanup=lambda: None),
    )
    monkeypatch.setattr(
        recorder,
        "_restore_post_session_gripper_idle_modes",
        lambda _robots: None,
    )
    monkeypatch.setattr(
        recorder,
        "robot_shutdown",
        lambda: calls.append("robot_shutdown"),
    )

    recorder.finalize_recorder_runtime(
        runtime,
        sleep_required=True,
        recover_to_sleep=lambda **_kwargs: sleep_report(safe=True),
        publish_state=lambda *_args, **_kwargs: None,
        context_ok=lambda: True,
        owner_grace_sleep=lambda _seconds: None,
    )

    assert calls[-3:] == [
        "health_stop",
        "camera_close",
        "robot_shutdown",
    ]


def test_finalizer_still_shuts_robot_down_when_camera_close_fails(
    monkeypatch,
):
    recorder = load_recorder()
    calls = []
    runtime = fake_finalizer_runtime()

    def fail_camera_close():
        calls.append("camera_close")
        raise RuntimeError("camera close failed")

    runtime.camera_runtime = SimpleNamespace(close=fail_camera_close)
    monkeypatch.setattr(
        recorder,
        "_SAFE_STOP_CONTROLLER",
        SimpleNamespace(begin_cleanup=lambda: None),
    )
    monkeypatch.setattr(
        recorder,
        "_restore_post_session_gripper_idle_modes",
        lambda _robots: None,
    )
    monkeypatch.setattr(
        recorder,
        "robot_shutdown",
        lambda: calls.append("robot_shutdown"),
    )

    with pytest.raises(RuntimeError, match="camera close failed"):
        recorder.finalize_recorder_runtime(
            runtime,
            sleep_required=True,
            recover_to_sleep=lambda **_kwargs: sleep_report(safe=True),
            publish_state=lambda *_args, **_kwargs: None,
            context_ok=lambda: True,
            owner_grace_sleep=lambda _seconds: None,
        )

    assert calls[-2:] == ["camera_close", "robot_shutdown"]


def test_finalizer_sleeps_responsive_robots_after_opening_failure(
    monkeypatch,
):
    recorder = load_recorder()
    runtime = fake_finalizer_runtime()
    calls = []
    monkeypatch.setattr(
        recorder,
        "_SAFE_STOP_CONTROLLER",
        SimpleNamespace(
            begin_cleanup=lambda: calls.append("begin_cleanup"),
        ),
    )
    monkeypatch.setattr(
        recorder,
        "_restore_post_session_gripper_idle_modes",
        lambda _robots: None,
    )
    monkeypatch.setattr(
        recorder,
        "robot_shutdown",
        lambda: calls.append("robot_shutdown"),
    )

    recorder.finalize_recorder_runtime(
        runtime,
        sleep_required=True,
        recover_to_sleep=lambda **_kwargs: (
            calls.append("recover_to_sleep") or sleep_report(safe=True)
        ),
        publish_state=lambda *_args, **_kwargs: None,
        context_ok=lambda: True,
        owner_grace_sleep=lambda _seconds: None,
    )

    assert calls[:2] == ["begin_cleanup", "recover_to_sleep"]


def test_finalizer_calls_shutdown_only_after_complete_verified_report(
    monkeypatch,
):
    recorder = load_recorder()

    def run(report):
        runtime = fake_finalizer_runtime()
        calls = []
        monkeypatch.setattr(
            recorder,
            "_SAFE_STOP_CONTROLLER",
            SimpleNamespace(begin_cleanup=lambda: None),
        )
        monkeypatch.setattr(
            recorder,
            "_restore_post_session_gripper_idle_modes",
            lambda _robots: None,
        )
        monkeypatch.setattr(
            recorder,
            "robot_shutdown",
            lambda: calls.append("robot_shutdown"),
        )
        recorder.finalize_recorder_runtime(
            runtime,
            sleep_required=True,
                recover_to_sleep=lambda **_kwargs: report,
                publish_state=lambda *_args, **_kwargs: None,
                unsafe_hold=lambda **_kwargs: None,
                context_ok=lambda: True,
                owner_grace_sleep=lambda _seconds: None,
        )
        return runtime, calls

    safe_runtime, safe_calls = run(sleep_report(safe=True))
    unsafe_runtime, unsafe_calls = run(sleep_report(safe=False))

    assert "robot_shutdown" in safe_calls
    assert safe_runtime.health.stopped
    assert "robot_shutdown" not in unsafe_calls
    assert not unsafe_runtime.health.stopped


def test_unsafe_report_enters_latched_hold_and_keeps_monitor_alive(
    monkeypatch,
):
    recorder = load_recorder()
    runtime = fake_finalizer_runtime()
    states = []
    hold_reports = []
    monkeypatch.setattr(
        recorder,
        "_SAFE_STOP_CONTROLLER",
        SimpleNamespace(begin_cleanup=lambda: None),
    )
    monkeypatch.setattr(
        recorder,
        "robot_shutdown",
        lambda: pytest.fail("unsafe report must not shut down"),
    )

    recorder.finalize_recorder_runtime(
        runtime,
        sleep_required=True,
        recover_to_sleep=lambda **_kwargs: sleep_report(safe=False),
        publish_state=lambda state, report=None, **_kwargs: states.append(
            state
        ),
        unsafe_hold=lambda **kwargs: hold_reports.append(
            kwargs["report"]
        ),
        context_ok=lambda: True,
        owner_grace_sleep=lambda _seconds: None,
    )

    assert states[-1] == "UNSAFE_HOLD"
    assert hold_reports
    assert not runtime.health.stopped


def test_invalid_context_uses_external_recovery_without_parent_robot_calls(
    monkeypatch,
):
    recorder = load_recorder()
    runtime = fake_finalizer_runtime()
    calls = []
    runtime.camera_runtime = SimpleNamespace(
        close=lambda: calls.append("camera_close"),
    )

    class Lease:
        metadata = SimpleNamespace(
            recovery_id="fallback-1",
            owner_pid=123,
            source="recorder",
        )

        def release(self):
            calls.append("release")

    monkeypatch.setattr(
        recorder,
        "_SAFE_STOP_CONTROLLER",
        SimpleNamespace(
            begin_cleanup=lambda: calls.append("begin_cleanup"),
            enter_unsafe_hold=lambda: calls.append("enter_external"),
            leave_unsafe_hold=lambda: calls.append("leave_external"),
        ),
    )
    monkeypatch.setattr(
        recorder,
        "robot_shutdown",
        lambda: pytest.fail(
            "invalid parent context must not call robot_shutdown"
        ),
    )

    report = recorder.finalize_recorder_runtime(
        runtime,
        sleep_required=True,
        robot_name="aloha_stationary",
        gravity_compensation_active=False,
        context_ok=lambda: False,
        lease_factory=lambda **_kwargs: Lease(),
        recover_to_sleep=lambda **_kwargs: pytest.fail(
            "invalid context must not run in-process recovery"
        ),
        external_recovery=lambda **kwargs: (
            calls.append(("external", kwargs))
            or sleep_report(safe=True)
        ),
        publish_state=lambda state, **kwargs: calls.append(
            ("state", state, kwargs["context_ok"])
        ),
    )

    assert report.safe_to_stop
    assert (
        "external",
        {
            "robot_name": "aloha_stationary",
            "recovery_id": "fallback-1",
            "gravity_compensation_active": False,
        },
    ) in calls
    assert ("state", "EXTERNAL_RECOVERY_REQUIRED", False) in calls
    assert calls.count("release") == 2
    assert calls.count("camera_close") == 1
    assert not runtime.health.stopped


def test_recorder_safe_sleep_skips_gravity_service_when_inactive(
    monkeypatch,
):
    recorder = load_recorder()
    calls = []
    monkeypatch.setattr(
        recorder,
        "_disable_gravity_compensation_bounded",
        lambda _robot: pytest.fail(
            "inactive gravity must not create or wait for a service"
        ),
    )
    monkeypatch.setattr(
        recorder,
        "_set_operating_modes_bounded",
        lambda *_args, **_kwargs: calls.append("mode"),
    )
    monkeypatch.setattr(
        recorder,
        "_torque_enable_bounded",
        lambda *_args, **_kwargs: calls.append("torque"),
    )

    recorder._prepare_robot_for_safe_sleep(
        "leader_left",
        object(),
        gravity_compensation_active=False,
    )

    assert calls == ["mode", "torque"]


def test_prepare_episode_start_moves_home_once_then_rearms_current_pose(
    monkeypatch,
):
    recorder = load_recorder()
    monkeypatch.setattr(
        recorder,
        "_wait_for_health_gate",
        lambda *_args, **_kwargs: None,
    )
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=object(),
        health=object(),
        health_subscriptions=[],
    )
    calls = []

    assert recorder.prepare_episode_start(
        runtime,
        robots={},
        gravity_compensation=False,
        dt=0.02,
        start_arm_pose={},
        continuous_roll_joints=True,
        return_home_between_episodes=False,
        opening=lambda **_kwargs: calls.append("home"),
        rearm=lambda **_kwargs: calls.append("rearm") or True,
    )
    assert recorder.prepare_episode_start(
        runtime,
        robots={},
        gravity_compensation=False,
        dt=0.02,
        start_arm_pose={},
        continuous_roll_joints=True,
        return_home_between_episodes=False,
        opening=lambda **_kwargs: calls.append("home"),
        rearm=lambda **_kwargs: calls.append("rearm") or True,
    )

    assert calls == ["home", "rearm"]
    assert runtime.home_initialized


def test_current_pose_rearm_requires_post_pause_joint_states(monkeypatch):
    recorder = load_recorder()
    robot_names = {
        "leader_left",
        "leader_right",
        "follower_left",
        "follower_right",
    }
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=SimpleNamespace(
            robots={name: object() for name in robot_names},
        ),
        health=object(),
        health_subscriptions=[],
        home_initialized=True,
    )
    calls = []
    monkeypatch.setattr(
        recorder,
        "_wait_for_health_gate",
        lambda health, names, **kwargs: calls.append(
            (
                "fresh",
                health,
                frozenset(names),
                kwargs["phase"],
                kwargs["max_age"],
            )
        ),
    )

    assert recorder.prepare_episode_start(
        runtime,
        robots=runtime.env.robots,
        gravity_compensation=False,
        dt=0.02,
        start_arm_pose={},
        continuous_roll_joints=True,
        return_home_between_episodes=False,
        rearm=lambda **_kwargs: calls.append(("rearm",)) or True,
    )

    assert calls == [
        (
            "fresh",
            runtime.health,
            frozenset(robot_names),
            "current_pose_rearm",
            recorder._TELEOP_LEADER_MAX_AGE_SECONDS,
        ),
        ("rearm",),
    ]


def test_require_fresh_leaders_uses_initialized_leader_interfaces():
    recorder = load_recorder()
    calls = []
    health = SimpleNamespace(
        require_fresh=lambda names, **kwargs: calls.append(
            (frozenset(names), kwargs)
        ),
    )
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=SimpleNamespace(
            robots={
                "leader_left": object(),
                "leader_right": object(),
                "follower_left": object(),
            },
        ),
        health=health,
        health_subscriptions=[],
    )

    recorder._require_fresh_leaders(
        runtime,
        phase="episode_collection",
    )

    assert calls == [
        (
            frozenset({"leader_left", "leader_right"}),
            {
                "max_age": recorder._TELEOP_LEADER_MAX_AGE_SECONDS,
                "phase": "episode_collection",
            },
        )
    ]


def test_wait_and_collection_loops_use_guarded_fresh_actions():
    source = RECORDER.read_text(encoding="utf-8")
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def get_auto_index(",
        1,
    )[0]
    wait_loop = capture.split(
        "def wait_for_attempt_start(",
        1,
    )[1].split("def stop_attempt_diagnostics(", 1)[0]
    collection_loop = capture.split(
        "def collect_attempt(",
        1,
    )[1].split("def return_attempt_to_start(", 1)[0]

    assert "guarded_teleop_step(" in wait_loop
    assert 'phase="teleop_wait"' in wait_loop
    assert "guarded_teleop_step(" in collection_loop
    assert 'phase="episode_collection"' in collection_loop


def test_compatibility_flag_returns_home_between_saved_episodes():
    recorder = load_recorder()
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=object(),
        health=object(),
        health_subscriptions=[],
        home_initialized=True,
    )
    calls = []

    recorder.prepare_episode_start(
        runtime,
        robots={},
        gravity_compensation=False,
        dt=0.02,
        start_arm_pose={},
        continuous_roll_joints=True,
        return_home_between_episodes=True,
        opening=lambda **_kwargs: calls.append("home"),
        rearm=lambda **_kwargs: calls.append("rearm") or True,
    )

    assert calls == ["home"]


def test_successful_save_holds_current_pose_by_default_but_discard_returns_home():
    recorder = load_recorder()

    assert not recorder.should_return_attempt_to_home(
        AttemptDecision.SAVE,
        return_home_between_episodes=False,
    )
    assert recorder.should_return_attempt_to_home(
        AttemptDecision.SAVE,
        return_home_between_episodes=True,
    )
    assert recorder.should_return_attempt_to_home(
        AttemptDecision.DISCARD,
        return_home_between_episodes=False,
    )


def test_save_handoff_queues_owned_payload_before_trigger_reset():
    recorder = load_recorder()
    calls = []
    queued = []

    class Worker:
        def submit(self, job):
            calls.append("submit")
            queued.append(job)

    class Trigger:
        def complete_save_handoff(self):
            calls.append("complete_handoff")
            return True

    payload = SimpleNamespace(dataset_name="episode_9")
    recorder.handoff_episode_save(
        Worker(),
        payload,
        Trigger(),
    )

    assert calls == ["submit", "complete_handoff"]
    assert queued[0].name == "episode_9"
    assert queued[0].payload is payload


def test_leader_hold_adapter_publishes_current_pose_before_arm_torque():
    recorder = load_recorder()
    calls = []

    class Arm:
        def set_joint_positions(self, positions, *, blocking):
            calls.append(("command", tuple(positions), blocking))
            return True

    leader = SimpleNamespace(arm=Arm())
    recorder.get_arm_joint_positions = lambda robot: (
        calls.append(("read", robot)) or [0.1, 0.2]
    )
    recorder._set_operating_modes_bounded = (
        lambda robot, cmd_type, name, mode: calls.append(
            ("mode", robot, cmd_type, name, mode)
        )
    )
    recorder._torque_enable_bounded = (
        lambda robot, cmd_type, name, enable: calls.append(
            ("torque", robot, cmd_type, name, enable)
        )
    )

    recorder.hold_leaders_for_current_pose_rearm(
        {"leader_left": leader},
        gravity_compensation=False,
    )

    assert calls == [
        ("read", leader),
        ("mode", leader, "group", "arm", "position"),
        ("command", (0.1, 0.2), False),
        ("torque", leader, "group", "arm", True),
        ("torque", leader, "single", "gripper", False),
    ]


def test_default_save_stop_holds_leaders_before_stopping_diagnostics():
    recorder = load_recorder()
    calls = []
    attempt = object()

    prepared = recorder.prepare_current_pose_save_stop(
        attempt,
        robots={"leader_left": object()},
        gravity_compensation=False,
        hold_leaders=lambda _robots, _gravity: calls.append("hold"),
        stop_diagnostics=lambda seen_attempt: calls.append(
            ("stop_diagnostics", seen_attempt)
        ),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert prepared
    assert calls[0] == "hold"
    assert calls[1] == ("stop_diagnostics", attempt)
    assert "保持当前位置" in calls[2][1]


def test_strict_hold_policy_fails_closed():
    recorder = load_recorder()
    calls = []

    def fail_hold(_robots, _gravity):
        raise RuntimeError("injected hold failure")

    prepared = recorder.prepare_current_pose_save_stop(
        object(),
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="strict",
        hold_leaders=fail_hold,
        stop_diagnostics=lambda _attempt: calls.append("stop_diagnostics"),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert not prepared
    assert "stop_diagnostics" not in calls
    assert ("force_no_save", "leader stop-pose hold failed") in calls
    assert any(
        item[0] == "log"
        and "strict" in item[1]
        and "injected hold failure" in item[1]
        for item in calls
    )


def test_best_effort_hold_policy_saves_after_hold_failure():
    recorder = load_recorder()
    calls = []
    attempt = object()

    def fail_hold(_robots, _gravity):
        raise RuntimeError("injected hold failure")

    prepared = recorder.prepare_current_pose_save_stop(
        attempt,
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="best-effort",
        hold_leaders=fail_hold,
        stop_diagnostics=lambda seen: calls.append(
            ("stop_diagnostics", seen)
        ),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert prepared
    assert ("stop_diagnostics", attempt) in calls
    assert not any(
        item[0] == "force_no_save"
        for item in calls
        if isinstance(item, tuple)
    )
    assert any(
        item[0] == "log"
        and "仍将保存" in item[1]
        and "未被机械锁定" in item[1]
        for item in calls
    )


def test_off_hold_policy_skips_hold_and_saves():
    recorder = load_recorder()
    calls = []
    attempt = object()

    prepared = recorder.prepare_current_pose_save_stop(
        attempt,
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="off",
        hold_leaders=lambda *_args: calls.append("hold"),
        stop_diagnostics=lambda seen: calls.append(
            ("stop_diagnostics", seen)
        ),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert prepared
    assert "hold" not in calls
    assert ("stop_diagnostics", attempt) in calls
    assert not any(
        item[0] == "force_no_save"
        for item in calls
        if isinstance(item, tuple)
    )
    assert any(
        item[0] == "log"
        and "off" in item[1]
        and "仍将保存" in item[1]
        for item in calls
    )


@pytest.mark.parametrize("policy", ["", "unknown", None])
def test_current_pose_save_stop_rejects_invalid_hold_policy(policy):
    recorder = load_recorder()

    with pytest.raises(ValueError, match="leader_hold_policy"):
        recorder.prepare_current_pose_save_stop(
            object(),
            robots={},
            gravity_compensation=False,
            leader_hold_policy=policy,
            force_no_save=lambda _reason: None,
        )


def test_default_b_stop_message_describes_current_pose_hold(capsys):
    recorder = load_recorder()
    recorder._RETURN_HOME_BETWEEN_EPISODES = False
    recorder._COMMAND_COORDINATOR = SimpleNamespace(
        handle_b=lambda: recorder.TriggerResult.STOPPED
    )

    recorder._handle_b_trigger("foot-pedal")

    output = capsys.readouterr().out
    assert "保持当前位置" in output
    assert "回到初始位置并保存" not in output


@pytest.mark.parametrize(
    ("result_name", "expected"),
    [
        ("NOT_READY", "尚未准备完成"),
        ("NO_SAMPLES", "首个数据时间步"),
    ],
)
def test_b_handler_explains_nonfatal_trigger_rejection(
    result_name,
    expected,
    capsys,
):
    recorder = load_recorder()
    recorder._COMMAND_COORDINATOR = SimpleNamespace(
        handle_b=lambda: getattr(recorder.TriggerResult, result_name)
    )

    recorder._handle_b_trigger("foot-pedal")

    assert expected in capsys.readouterr().out


def test_recorder_wires_leader_hold_policy_option():
    source = RECORDER.read_text(encoding="utf-8")

    assert '"--leader-hold-policy"' in source
    assert 'choices=("strict", "best-effort", "off")' in source
    assert 'args.get("leader_hold_policy", "best-effort")' in source
    assert "leader_hold_policy=leader_hold_policy" in source


def test_recorder_wires_positive_health_and_opening_motion_options():
    source = RECORDER.read_text(encoding="utf-8")

    for option in (
        "--opening-home-min-seconds",
        "--opening-max-joint-speed",
        "--joint-state-moving-timeout",
        "--joint-state-idle-timeout",
        "--health-watchdog-rate-hz",
    ):
        assert f'"{option}"' in source
    assert "opening_home_min_seconds must be at least 4.0" in source
    assert "opening_max_joint_speed must be positive" in source
    assert "joint_state_moving_timeout must be positive" in source
    assert "joint_state_idle_timeout must be positive" in source
    assert "health_watchdog_rate_hz must be positive" in source
