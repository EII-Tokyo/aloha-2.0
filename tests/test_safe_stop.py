import subprocess
import sys
import textwrap
import threading
from pathlib import Path

import pytest

from aloha.safe_stop import SafeStopController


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


def test_save_commands_cannot_override_an_s_request():
    controller, _, stop_and_save, skip_sleep, _, _ = make_controller()
    controller.request_from_s()

    assert not controller.request_save(skip_sleep=True, source="r")
    assert not controller.request_save(skip_sleep=False, source="m")
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()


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
    assert "_SAFE_STOP_CONTROLLER.request_from_s()" in s_handler
    assert "SKIP_SLEEP_EVENT.set()" not in s_handler
    assert "STOP_NO_SAVE_EVENT.set()" not in s_handler
    assert "_SAFE_STOP_CONTROLLER.request_save(" in r_handler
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

    assert "controller.handle_d()" in d_handler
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
