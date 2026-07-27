import subprocess
import sys
import textwrap
import threading
from pathlib import Path

import pytest

from aloha.record_trigger import RecordingPhase
from aloha.safe_stop import SafeStopController, should_defer_s_wakeup


ROOT = Path(__file__).resolve().parents[1]
RECORDER = ROOT / "scripts/record_episodes_copy.py"


def make_controller():
    stop_no_save = threading.Event()
    stop_and_save = threading.Event()
    skip_sleep = threading.Event()
    interrupts = []
    logs = []
    controller = SafeStopController(
        stop_no_save,
        stop_and_save,
        skip_sleep,
        interrupt_main=lambda: interrupts.append("interrupt"),
        logger=logs.append,
    )
    return controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs


def test_first_sigint_requests_no_save_and_sleep_without_raising():
    controller, stop_no_save, _, skip_sleep, interrupts, logs = make_controller()
    skip_sleep.set()

    controller.handle_sigint()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert any("安全停止" in message for message in logs)


def test_second_sigint_raises_keyboard_interrupt():
    controller, stop_no_save, _, skip_sleep, interrupts, logs = make_controller()
    controller.handle_sigint()

    with pytest.raises(KeyboardInterrupt):
        controller.handle_sigint()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert any("强制退出阻塞" in message for message in logs)


def test_s_requests_main_thread_interrupt_without_skipping_sleep():
    controller, stop_no_save, _, skip_sleep, interrupts, logs = make_controller()
    skip_sleep.set()

    controller.request_from_s()
    controller.request_from_s()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == ["interrupt"]
    assert any("[s]" in message for message in logs)


def test_s_cancels_a_pending_save_request():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, _ = make_controller()
    stop_and_save.set()
    skip_sleep.set()

    controller.request_from_s()

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == ["interrupt"]


def test_deferred_s_dominates_pending_save_without_interrupting_main():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs = make_controller()
    stop_and_save.set()
    skip_sleep.set()

    controller.request_from_s(wake_main=False)

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert any("安全停止" in message for message in logs)


def test_deferred_s_is_idempotent_and_later_calls_do_not_wake_main():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs = make_controller()

    controller.request_from_s(wake_main=False)
    controller.request_from_s(wake_main=False)
    controller.request_from_s()

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert sum("安全停止已在进行" in message for message in logs) == 2


@pytest.mark.parametrize(
    "phase",
    [
        RecordingPhase.RETURNING_TO_RETRY,
        RecordingPhase.RETURNING_TO_SAVE,
    ],
)
def test_s_during_either_return_phase_is_authoritative_without_interrupt(phase):
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, _ = make_controller()
    stop_and_save.set()
    skip_sleep.set()

    controller.request_from_s(wake_main=not should_defer_s_wakeup(phase))

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []


@pytest.mark.parametrize(
    "phase",
    [
        RecordingPhase.WAITING_FOR_B,
        RecordingPhase.RECORDING,
    ],
)
def test_s_outside_return_phase_still_wakes_main(phase):
    controller, stop_no_save, _, skip_sleep, interrupts, _ = make_controller()

    controller.request_from_s(wake_main=not should_defer_s_wakeup(phase))

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == ["interrupt"]


def test_save_commands_cannot_override_an_s_request():
    controller, _, stop_and_save, skip_sleep, _, _ = make_controller()
    controller.request_from_s()

    assert not controller.request_save(skip_sleep=True, source="r")
    assert not controller.request_save(skip_sleep=False, source="m")
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()


def test_force_no_save_during_cleanup_clears_save_and_skip_atomically():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs = make_controller()
    stop_and_save.set()
    skip_sleep.set()
    controller.begin_cleanup()

    controller.force_no_save("attempt cleanup failed")

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert any("attempt cleanup failed" in message for message in logs)


def test_s_during_cleanup_does_not_interrupt_sleep():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs = make_controller()
    stop_and_save.set()
    controller.begin_cleanup()

    controller.request_from_s()

    assert not stop_no_save.is_set()
    assert stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert any("清理阶段" in message for message in logs)


def test_cleanup_waits_until_authorized_s_wakeup_is_sent():
    interrupt_entered = threading.Event()
    allow_interrupt_to_finish = threading.Event()
    cleanup_finished = threading.Event()
    stop_no_save = threading.Event()
    stop_and_save = threading.Event()
    skip_sleep = threading.Event()

    def blocking_interrupt():
        interrupt_entered.set()
        allow_interrupt_to_finish.wait(timeout=1.0)

    controller = SafeStopController(
        stop_no_save,
        stop_and_save,
        skip_sleep,
        interrupt_main=blocking_interrupt,
        logger=lambda _: None,
    )
    request_thread = threading.Thread(target=controller.request_from_s)
    cleanup_thread = threading.Thread(
        target=lambda: (controller.begin_cleanup(), cleanup_finished.set())
    )

    request_thread.start()
    assert interrupt_entered.wait(timeout=1.0)
    cleanup_thread.start()

    assert not cleanup_finished.wait(timeout=0.1)

    allow_interrupt_to_finish.set()
    request_thread.join(timeout=1.0)
    cleanup_thread.join(timeout=1.0)
    assert cleanup_finished.is_set()


def test_recorder_routes_s_and_sigint_through_safe_stop_controller():
    source = RECORDER.read_text(encoding="utf-8")

    assert "from aloha.safe_stop import SafeStopController" in source
    s_handler = source.split("def _handle_s_trigger()", 1)[1].split(
        "def _handle_r_trigger()",
        1,
    )[0]
    r_handler = source.split("def _handle_r_trigger()", 1)[1].split(
        "def _handle_ignored_retry_key(",
        1,
    )[0]

    assert "_SAFE_STOP_CONTROLLER.handle_sigint()" in source
    assert "coordinator.request_no_save_from_s()" in s_handler
    assert "SKIP_SLEEP_EVENT.set()" not in s_handler
    assert "STOP_NO_SAVE_EVENT.set()" not in s_handler
    assert "coordinator.request_save(" in r_handler
    assert "except KeyboardInterrupt:" in source
    assert "[shutdown] 安全停止完成" in source
    assert "if STOP_NO_SAVE_EVENT.is_set():" in source
    assert "_SAFE_STOP_CONTROLLER.begin_cleanup()" in source


def test_keyboard_listener_stays_alive_until_program_exit():
    source = RECORDER.read_text(encoding="utf-8")
    handler = source.split("def _handle_keyboard_key(ch: str)", 1)[1].split(
        "def _keyboard_listener():",
        1,
    )[0]
    listener = source.split("def _keyboard_listener():", 1)[1].split(
        "def _return_to_start_position(",
        1,
    )[0]

    assert "PROGRAM_EXIT_EVENT = threading.Event()" in source
    assert "run_keyboard_listener(" in listener
    assert "PROGRAM_EXIT_EVENT" in listener
    assert "_handle_keyboard_key" in listener
    assert "router.handle(ch)" in handler
    assert "break" not in handler


def test_recorder_wires_discard_retry_event_and_keyboard_d():
    source = RECORDER.read_text(encoding="utf-8")

    assert "from aloha.keyboard_commands import RecorderKeyRouter" in source
    assert "DISCARD_AND_RETRY_EVENT = threading.Event()" in source
    assert "DISCARD_AND_RETRY_EVENT.clear()" in source
    assert "discard_and_retry=DISCARD_AND_RETRY_EVENT" in source
    assert "def _handle_d_trigger(source: str)" in source

    d_handler = source.split("def _handle_d_trigger(source: str)", 1)[1].split(
        "def _handle_remote_trigger(",
        1,
    )[0]
    keyboard_handler = source.split("def _handle_keyboard_key(ch: str)", 1)[1].split(
        "def _keyboard_listener():",
        1,
    )[0]

    assert "coordinator.handle_d()" in d_handler
    assert "TriggerResult.DISCARD_STARTED" in d_handler
    assert "TriggerResult.NOT_RECORDING" in d_handler
    assert "'d' 放弃当前 attempt" in keyboard_handler
    assert "router.handle(ch)" in keyboard_handler
    assert "RecorderKeyRouter(" in source


def test_main_stops_and_joins_keyboard_listener_on_program_exit():
    source = RECORDER.read_text(encoding="utf-8")
    main_source = source.split("def main(args:", 1)[1].split(
        'if __name__ == "__main__":',
        1,
    )[0]

    assert "PROGRAM_EXIT_EVENT.clear()" in main_source
    assert "finally:" in main_source
    assert "PROGRAM_EXIT_EVENT.set()" in main_source
    assert "kb_thread.join(" in main_source
    assert "kb_thread.is_alive()" in main_source


def test_capture_cleanup_blocks_new_s_before_attempt_cleanup_and_always_shutdowns():
    source = RECORDER.read_text(encoding="utf-8")
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def check_episode_index(",
        1,
    )[0]

    begin = capture.index("_SAFE_STOP_CONTROLLER.begin_cleanup()")
    attempt_cleanup = capture.index("discard_attempt(unfinished_attempt)", begin)
    sleep = capture.index("_run_sleep_pose()", attempt_cleanup)
    shutdown = capture.index("robot_shutdown()", sleep)

    assert begin < attempt_cleanup < sleep < shutdown
    assert "finally:" in capture[attempt_cleanup:shutdown]
    assert "_SAFE_STOP_CONTROLLER.force_no_save(" in capture[attempt_cleanup:sleep]
    pre_sleep_fallback = capture[attempt_cleanup:sleep]
    assert "robot_set_operating_modes" not in pre_sleep_fallback
    assert "_set_operating_modes_bounded(" in pre_sleep_fallback
    assert "_torque_on_bounded(" in pre_sleep_fallback


def test_main_wires_proceed_separately_from_confirmed_overwrite_authority():
    source = RECORDER.read_text(encoding="utf-8")
    main_source = source.split("def main(args:", 1)[1].split(
        'if __name__ == "__main__":',
        1,
    )[0]
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def get_auto_index(",
        1,
    )[0]

    assert "episode_decision = check_episode_index(" in main_source
    assert "if not episode_decision.proceed:" in main_source
    assert "allow_existing = episode_decision.allow_existing" in main_source
    assert "allow_existing=allow_existing" in main_source
    assert "allow_existing=episode_decision.allow_existing" not in main_source
    assert "allow_existing_destination=allow_existing" in capture
    assert "overwrite=overwrite" not in main_source


def test_capture_skips_sleep_only_after_verified_normal_save():
    source = RECORDER.read_text(encoding="utf-8")
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def get_auto_index(",
        1,
    )[0]

    initialized = capture.index("continue_session_after_save = False")
    capture_try = capture.index("\n    try:")
    hdf5_validation = capture.index("HDF5 文件已确认存在")
    diagnostic_commit = capture.index("artifact.commit_into_existing(")
    verified_normal_save = capture.index("continue_session_after_save = True")
    final_cleanup = capture.index("\n    finally:", verified_normal_save)

    assert initialized < capture_try
    assert capture.count("continue_session_after_save = True") == 1
    assert hdf5_validation < diagnostic_commit < verified_normal_save < final_cleanup
    assert (
        "if not STOP_AND_SAVE_EVENT.is_set():\n"
        "            continue_session_after_save = True"
    ) in capture[diagnostic_commit:final_cleanup]
    assert (
        "if not SKIP_SLEEP_EVENT.is_set() and not continue_session_after_save:"
        in capture[final_cleanup:]
    )


def test_main_continues_with_first_available_successor_after_completed_save():
    source = RECORDER.read_text(encoding="utf-8")
    main_source = source.split("def main(args:", 1)[1].split(
        'if __name__ == "__main__":',
        1,
    )[0]
    ok_branch = main_source.split('if status == "OK":', 1)[1].split(
        'elif status == "ABORT_SAVE":',
        1,
    )[0]

    complete_save = ok_branch.index("_TRIGGER_CONTROLLER.complete_save()")
    find_successor = ok_branch.index("find_next_available_episode_index(")
    continue_loop = ok_branch.index("continue")

    assert "find_next_available_episode_index" in source.split(
        "from aloha.episode_attempt import (",
        1,
    )[1].split(")", 1)[0]
    assert "if not _TRIGGER_CONTROLLER.complete_save():" in ok_branch
    assert "保存完成，但无法重置触发状态；安全退出" in ok_branch
    assert "break" in ok_branch[:find_successor]
    assert complete_save < find_successor < continue_loop
    assert "start_index=episode_idx + 1" in ok_branch
    assert 'dataset_name = f"episode_{episode_idx}"' in ok_branch
    assert "allow_existing = False" in ok_branch
    assert "下一条 episode" in ok_branch
    assert "等待按 b 开始下一条" in ok_branch


def test_main_preserves_explicit_exit_statuses():
    source = RECORDER.read_text(encoding="utf-8")
    main_source = source.split("def main(args:", 1)[1].split(
        'if __name__ == "__main__":',
        1,
    )[0]
    abort_save = main_source.split('elif status == "ABORT_SAVE":', 1)[1].split(
        'elif status == "ABORT_NO_SAVE":',
        1,
    )[0]
    abort_no_save = main_source.split('elif status == "ABORT_NO_SAVE":', 1)[1].split(
        "finally:",
        1,
    )[0]

    assert "break" in abort_save
    assert "break" in abort_no_save


def test_script_wires_one_shared_command_lock_and_post_save_diagnostic_commit():
    source = RECORDER.read_text(encoding="utf-8")
    capture = source.split("def capture_one_episode(", 1)[1].split(
        "def get_auto_index(",
        1,
    )[0]

    assert "_COMMAND_LOCK = threading.RLock()" in source
    assert "lock=_COMMAND_LOCK" in source
    assert "RecorderCommandCoordinator(" in source
    assert "daemon=False" in source
    assert "join_motion_thread_safely(" in source
    assert "restore_teleop_modes(" in capture
    retry_restore = capture.index("retry teleop mode restoration failed")
    retry_force_no_save = capture.index(
        "_SAFE_STOP_CONTROLLER.force_no_save(",
        retry_restore - 300,
    )
    assert retry_force_no_save > 0
    hdf5_validation = capture.index("HDF5 文件已确认存在")
    diagnostic_commit = capture.index("artifact.commit_into_existing(")
    assert hdf5_validation < diagnostic_commit

    diagnostic_worker = source.split(
        "def _motor6_diagnostics_worker(",
        1,
    )[1].split("def _run_sleep_pose(", 1)[0]
    assert "wait_for_diagnostic_interval(" in diagnostic_worker
    assert "time.sleep(" not in diagnostic_worker
    assert diagnostic_worker.count("if stop_event.is_set():") >= 4
    assert "stop_event=stop_event" in diagnostic_worker

    diagnostic_sample = source.split(
        "def _sample_motor6_diag(",
        1,
    )[1].split("def _motor6_diagnostics_worker(", 1)[0]
    assert "sample_registers_interruptibly(" in diagnostic_sample
    assert "stop_event=stop_event" in diagnostic_sample


def test_discard_return_preparation_uses_bounded_fail_closed_services():
    source = RECORDER.read_text(encoding="utf-8")
    return_to_start = source.split(
        "def _return_to_start_position(",
        1,
    )[1].split("def opening_ceremony(", 1)[0]

    assert "from aloha.interbotix_service import (" in source
    assert "prepare_return_modes(" in return_to_start
    assert "set_operating_modes=_set_operating_modes_bounded" in return_to_start
    assert "torque_on=_torque_on_bounded" in return_to_start
    assert "leader {name} 准备失败" not in return_to_start
    assert "follower {name} 准备失败" not in return_to_start
    assert "robot_set_operating_modes" not in return_to_start


def test_motor_diagnostics_are_opt_in_bounded_and_role_aware():
    source = RECORDER.read_text(encoding="utf-8")
    diagnostic_sample = source.split(
        "def _sample_motor6_diag(",
        1,
    )[1].split("def _motor6_diagnostics_worker(", 1)[0]

    assert "from aloha.motor_diagnostics import (" in source
    assert "read_register_values_with_timeout(" in source
    assert "diagnostic_registers_for_robot(robot.core.robot_name)" in diagnostic_sample
    assert "motor6_diagnostics=False" in source
    assert "default=0.5" in source
    assert "opt-in" in source
    assert "motor6_diagnostics: bool = False" in source
    assert "args.get('motor6_diagnostics', False)" in source
    assert 'args.get("motor6_diagnostics", False)' in source
    assert "args.get('motor6_diagnostics_rate_hz', 0.5)" in source
    assert 'args.get("motor6_diagnostics_rate_hz", 0.5)' in source


def test_pre_sleep_paths_are_bounded_including_sleep_subprocess():
    source = RECORDER.read_text(encoding="utf-8")
    accepted_pre_sleep = source.split(
        'print("[pre-sleep] leaders detected:"',
        1,
    )[1].split("# ====== 保存策略 ======", 1)[0]
    sleep_runner = source.split("def _run_sleep_pose():", 1)[1].split(
        "def _load_random_start_positions(",
        1,
    )[0]

    assert "robot_set_operating_modes" not in accepted_pre_sleep
    assert "_set_operating_modes_bounded(" in accepted_pre_sleep
    assert "_torque_on_bounded(" in accepted_pre_sleep
    assert "timeout=SLEEP_COMMAND_TIMEOUT_SEC" in sleep_runner
    assert "except subprocess.TimeoutExpired" in sleep_runner


def test_s_interrupts_a_blocked_main_thread_in_a_real_process():
    program = textwrap.dedent(
        """
        import signal
        import threading
        import time

        from aloha.safe_stop import SafeStopController

        stop = threading.Event()
        save = threading.Event()
        skip = threading.Event()
        skip.set()
        controller = SafeStopController(stop, save, skip)
        signal.signal(signal.SIGINT, lambda signum, frame: controller.handle_sigint())
        threading.Timer(0.05, controller.request_from_s).start()
        try:
            while True:
                time.sleep(10)
        except KeyboardInterrupt:
            print(f"stopped={stop.is_set()} skip={skip.is_set()}")
        """
    )

    result = subprocess.run(
        [sys.executable, "-c", program],
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=2.0,
        check=False,
    )

    assert result.returncode == 0, result.stderr
    assert "stopped=True skip=False" in result.stdout
