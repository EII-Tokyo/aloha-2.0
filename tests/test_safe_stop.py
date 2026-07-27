import threading

import pytest

from aloha.safe_stop import SafeStopController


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
