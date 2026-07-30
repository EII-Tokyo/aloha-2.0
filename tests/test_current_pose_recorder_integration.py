import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from aloha.episode_attempt import AttemptDecision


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


def test_prepare_episode_start_moves_home_once_then_rearms_current_pose():
    recorder = load_recorder()
    runtime = recorder.RecorderRuntime(node=object(), env=object())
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


def test_compatibility_flag_returns_home_between_saved_episodes():
    recorder = load_recorder()
    runtime = recorder.RecorderRuntime(
        node=object(),
        env=object(),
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
    saved = []

    recorder.handoff_episode_save(
        Worker(),
        payload,
        Trigger(),
        save_fn=lambda value: saved.append(value),
    )

    assert calls == ["submit", "complete_handoff"]
    assert queued[0].name == "episode_9"
    queued[0].run()
    assert saved == [payload]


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


def test_recorder_wires_leader_hold_policy_option():
    source = RECORDER.read_text(encoding="utf-8")

    assert '"--leader-hold-policy"' in source
    assert 'choices=("strict", "best-effort", "off")' in source
    assert 'args.get("leader_hold_policy", "best-effort")' in source
    assert "leader_hold_policy=leader_hold_policy" in source
