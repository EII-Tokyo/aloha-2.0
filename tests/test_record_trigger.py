import threading
from concurrent.futures import ThreadPoolExecutor

from aloha.record_trigger import (
    RecordingEvents,
    RecordingTriggerController,
    TriggerResult,
)


def make_controller(start_trigger="b"):
    events = RecordingEvents.create()
    return events, RecordingTriggerController(events, start_trigger=start_trigger)


def test_two_b_presses_start_then_stop():
    events, controller = make_controller()

    assert controller.handle_b() is TriggerResult.STARTED
    assert events.recording_started.is_set()

    assert controller.handle_b() is TriggerResult.STOPPED
    assert events.return_to_start.is_set()
    assert events.stop_and_save.is_set()
    assert events.skip_sleep.is_set()


def test_b_before_recording_is_rejected_in_gripper_mode():
    events, controller = make_controller(start_trigger="gripper")

    assert controller.handle_b() is TriggerResult.WRONG_START_MODE
    assert not events.recording_started.is_set()
    assert not events.stop_and_save.is_set()


def test_b_stops_after_gripper_started_recording():
    events, controller = make_controller(start_trigger="gripper")
    events.recording_started.set()

    assert controller.handle_b() is TriggerResult.STOPPED
    assert events.stop_and_save.is_set()


def test_commands_after_stop_are_ignored():
    _, controller = make_controller()
    controller.handle_b()
    controller.handle_b()

    assert controller.handle_b() is TriggerResult.IGNORED


def test_external_stop_events_make_b_ignored():
    events, controller = make_controller()
    events.stop_no_save.set()

    assert controller.handle_b() is TriggerResult.IGNORED
    assert not events.recording_started.is_set()


def test_concurrent_second_press_stops_once():
    events, controller = make_controller()
    assert controller.handle_b() is TriggerResult.STARTED
    barrier = threading.Barrier(8)

    def press():
        barrier.wait()
        return controller.handle_b()

    with ThreadPoolExecutor(max_workers=8) as executor:
        results = list(executor.map(lambda _: press(), range(8)))

    assert results.count(TriggerResult.STOPPED) == 1
    assert results.count(TriggerResult.IGNORED) == 7
    assert events.stop_and_save.is_set()
