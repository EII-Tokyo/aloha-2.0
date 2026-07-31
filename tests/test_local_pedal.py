import os
from pathlib import Path
import struct
import time

import pytest

from aloha.local_pedal import FootPedalEventDecoder, FootPedalListener
from aloha.record_trigger import (
    RecordingEvents,
    RecordingTriggerController,
    TriggerResult,
)


INPUT_EVENT = struct.Struct("llHHI")
EV_KEY = 1
KEY_B = 48
ROOT = Path(__file__).resolve().parents[1]
RECORDER = ROOT / "scripts/record_episodes_copy.py"


def event_bytes(
    event_type=EV_KEY,
    code=KEY_B,
    value=1,
    *,
    timestamp=0.0,
):
    seconds = int(timestamp)
    microseconds = int(round((timestamp - seconds) * 1_000_000))
    return INPUT_EVENT.pack(
        seconds,
        microseconds,
        event_type,
        code,
        value,
    )


def wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("condition was not met before timeout")


def test_decoder_accepts_only_key_b_press():
    decoder = FootPedalEventDecoder()

    assert decoder.feed(event_bytes()) == ["b"]
    assert decoder.feed(event_bytes(value=1, timestamp=0.1)) == []
    assert decoder.feed(event_bytes(value=0)) == []
    assert decoder.feed(event_bytes(value=2)) == []
    assert decoder.feed(event_bytes(code=30)) == []
    assert decoder.feed(event_bytes(event_type=2)) == []
    assert decoder.feed(
        event_bytes(value=1, timestamp=1.1)
    ) == ["b"]


def test_decoder_reassembles_fragmented_input_event():
    decoder = FootPedalEventDecoder()
    payload = event_bytes()

    assert decoder.feed(payload[:7]) == []
    assert decoder.feed(payload[7:]) == ["b"]


def test_decoder_handles_multiple_records_per_read():
    decoder = FootPedalEventDecoder()

    assert decoder.feed(
        event_bytes(value=1, timestamp=1.0)
        + event_bytes(value=0, timestamp=1.1)
        + event_bytes(value=1, timestamp=2.1)
    ) == ["b", "b"]


def test_decoder_requires_release_before_accepting_another_press():
    decoder = FootPedalEventDecoder(debounce_seconds=0.0)

    assert decoder.feed(event_bytes(value=1, timestamp=1.0)) == ["b"]
    assert decoder.feed(event_bytes(value=1, timestamp=1.1)) == []
    assert decoder.feed(event_bytes(value=0, timestamp=1.2)) == []
    assert decoder.feed(event_bytes(value=1, timestamp=1.3)) == ["b"]


def test_decoder_drops_second_macro_inside_debounce_window():
    decoder = FootPedalEventDecoder(debounce_seconds=1.0)

    first = event_bytes(value=1, timestamp=10.0)
    release = event_bytes(value=0, timestamp=10.1)
    early_second = event_bytes(value=1, timestamp=10.2)
    early_release = event_bytes(value=0, timestamp=10.3)
    later_second = event_bytes(value=1, timestamp=11.1)

    assert decoder.feed(
        first + release + early_second + early_release
    ) == ["b"]
    assert decoder.feed(later_second) == ["b"]


def test_decoder_ignores_key_repeat_without_rearming():
    decoder = FootPedalEventDecoder(debounce_seconds=0.0)

    assert decoder.feed(
        event_bytes(value=1, timestamp=1.0)
        + event_bytes(value=2, timestamp=1.1)
        + event_bytes(value=0, timestamp=1.2)
        + event_bytes(value=1, timestamp=1.3)
    ) == ["b", "b"]


def test_decoder_rejects_negative_debounce():
    with pytest.raises(ValueError, match="non-negative"):
        FootPedalEventDecoder(debounce_seconds=-0.1)


def test_listener_delivers_one_callback_for_one_press():
    read_fd, write_fd = os.pipe()
    received = []
    listener = FootPedalListener(
        "/unused",
        lambda: received.append("b"),
        open_device=lambda path, flags: read_fd,
        close_device=lambda fd: None,
        retry_interval=0.01,
        poll_interval=0.01,
    )
    try:
        with listener:
            os.write(write_fd, event_bytes(value=1) + event_bytes(value=0))
            wait_until(lambda: received == ["b"])
    finally:
        os.close(read_fd)
        os.close(write_fd)


def test_listener_drops_a_second_macro_inside_debounce_window():
    read_fd, write_fd = os.pipe()
    received = []
    logs = []
    listener = FootPedalListener(
        "/unused",
        lambda: received.append("b"),
        open_device=lambda path, flags: read_fd,
        close_device=lambda fd: None,
        retry_interval=0.01,
        poll_interval=0.01,
        debounce_seconds=1.0,
        logger=logs.append,
    )
    try:
        listener.start()
        os.write(
            write_fd,
            event_bytes(value=1, timestamp=10.0)
            + event_bytes(value=0, timestamp=10.1)
            + event_bytes(value=1, timestamp=10.2)
            + event_bytes(value=0, timestamp=10.3),
        )
        wait_until(
            lambda: any("丢弃防抖窗口" in item for item in logs)
        )
        assert received == ["b"]
    finally:
        listener.close()
        os.close(read_fd)
        os.close(write_fd)


def test_listener_retries_missing_stable_path_without_replaying():
    read_fd, write_fd = os.pipe()
    received = []
    attempts = []

    def open_device(path, flags):
        attempts.append(path)
        if len(attempts) == 1:
            raise FileNotFoundError(path)
        return read_fd

    listener = FootPedalListener(
        "/stable/pedal",
        lambda: received.append("b"),
        open_device=open_device,
        close_device=lambda fd: None,
        retry_interval=0.01,
        poll_interval=0.01,
    )
    try:
        listener.start()
        wait_until(lambda: len(attempts) >= 2)
        assert received == []
        os.write(write_fd, event_bytes())
        wait_until(lambda: received == ["b"])
    finally:
        listener.close()
        os.close(read_fd)
        os.close(write_fd)


def test_listener_closes_and_reopens_after_end_of_device():
    attempts = []
    closes = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda path, flags: attempts.append(path) or len(attempts),
        read_device=lambda fd, size: b"",
        close_device=closes.append,
        wait_readable=lambda read, write, errors, timeout: (read, [], []),
        retry_interval=0.01,
        poll_interval=0.01,
    )

    listener.start()
    try:
        wait_until(lambda: len(attempts) >= 2)
    finally:
        listener.close()

    assert closes
    assert attempts == ["/stable/pedal"] * len(attempts)


def test_listener_close_is_bounded_while_device_is_idle():
    read_fd, write_fd = os.pipe()
    listener = FootPedalListener(
        "/unused",
        lambda: None,
        open_device=lambda path, flags: read_fd,
        close_device=lambda fd: None,
        poll_interval=0.01,
    )
    try:
        listener.start()
        started = time.monotonic()
        listener.close()
        assert time.monotonic() - started < 1.0
    finally:
        os.close(read_fd)
        os.close(write_fd)


def test_two_pedal_presses_share_recording_trigger_controller():
    read_fd, write_fd = os.pipe()
    controller = RecordingTriggerController(
        RecordingEvents.create(),
        start_trigger="b",
    )
    assert controller.complete_preparation() is True
    results = []
    listener = FootPedalListener(
        "/unused",
        lambda: results.append(controller.handle_b()),
        open_device=lambda path, flags: read_fd,
        close_device=lambda fd: None,
        retry_interval=0.01,
        poll_interval=0.01,
    )
    try:
        listener.start()
        os.write(
            write_fd,
            event_bytes(value=1, timestamp=10.0)
            + event_bytes(value=0, timestamp=10.1),
        )
        wait_until(lambda: results == [TriggerResult.STARTED])
        assert controller.mark_sample_recorded() is True
        os.write(
            write_fd,
            event_bytes(value=1, timestamp=11.1)
            + event_bytes(value=0, timestamp=11.2),
        )
        wait_until(
            lambda: results == [TriggerResult.STARTED, TriggerResult.STOPPED]
        )
    finally:
        listener.close()
        os.close(read_fd)
        os.close(write_fd)


def test_recorder_owns_local_pedal_listener_for_b_mode():
    source = RECORDER.read_text(encoding="utf-8")

    assert "from contextlib import nullcontext" in source
    assert "DEFAULT_PEDAL_PATH" in source
    assert "FootPedalListener" in source
    assert 'args.get("pedal_device", DEFAULT_PEDAL_PATH)' in source
    assert 'if _START_RECORDING_TRIGGER == "b"' in source
    assert '_handle_b_trigger("foot-pedal")' in source
    assert "with TriggerSocketServer" in source
    assert "pedal_context" in source
    assert '"--pedal-device"' in source


def test_recorder_wires_pedal_debounce_option():
    source = RECORDER.read_text(encoding="utf-8")

    assert '"--pedal-debounce-seconds"' in source
    assert 'args.get("pedal_debounce_seconds", 1.0)' in source
    assert "debounce_seconds=pedal_debounce_seconds" in source
