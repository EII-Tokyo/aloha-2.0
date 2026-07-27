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
    skip_sleep = threading.Event()
    interrupts = []
    logs = []
    controller = SafeStopController(
        stop_no_save,
        skip_sleep,
        interrupt_main=lambda: interrupts.append("interrupt"),
        logger=logs.append,
    )
    return controller, stop_no_save, skip_sleep, interrupts, logs


def test_first_sigint_requests_no_save_and_sleep_without_raising():
    controller, stop_no_save, skip_sleep, interrupts, logs = make_controller()
    skip_sleep.set()

    controller.handle_sigint()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == []
    assert any("安全停止" in message for message in logs)


def test_second_sigint_raises_keyboard_interrupt():
    controller, stop_no_save, skip_sleep, interrupts, logs = make_controller()
    controller.handle_sigint()

    with pytest.raises(KeyboardInterrupt):
        controller.handle_sigint()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert any("强制退出阻塞" in message for message in logs)


def test_s_requests_main_thread_interrupt_without_skipping_sleep():
    controller, stop_no_save, skip_sleep, interrupts, logs = make_controller()
    skip_sleep.set()

    controller.request_from_s()

    assert stop_no_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == ["interrupt"]
    assert any("[s]" in message for message in logs)


def test_recorder_routes_s_and_sigint_through_safe_stop_controller():
    source = RECORDER.read_text(encoding="utf-8")

    assert "from aloha.safe_stop import SafeStopController" in source
    assert "elif ch == 'r':" in source

    s_branch = source.split("elif ch == 's':", 1)[1].split(
        "elif ch == 'r':",
        1,
    )[0]
    r_branch = source.split("elif ch == 'r':", 1)[1].split(
        "elif ch == 'b':",
        1,
    )[0]

    assert "_SAFE_STOP_CONTROLLER.handle_sigint()" in source
    assert "_SAFE_STOP_CONTROLLER.request_from_s()" in s_branch
    assert "SKIP_SLEEP_EVENT.set()" not in s_branch
    assert "STOP_NO_SAVE_EVENT.set()" not in s_branch
    assert "SKIP_SLEEP_EVENT.set()" in r_branch
    assert "STOP_AND_SAVE_EVENT.set()" in r_branch
    assert "except KeyboardInterrupt:" in source
    assert "[shutdown] 安全停止完成" in source


def test_s_interrupts_a_blocked_main_thread_in_a_real_process():
    program = textwrap.dedent(
        """
        import signal
        import threading
        import time

        from aloha.safe_stop import SafeStopController

        stop = threading.Event()
        skip = threading.Event()
        skip.set()
        controller = SafeStopController(stop, skip)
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
