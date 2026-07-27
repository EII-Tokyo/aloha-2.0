"""Thread-safe recording state transitions shared by local and remote input."""

from __future__ import annotations

import threading
from dataclasses import dataclass
from enum import Enum


class TriggerResult(Enum):
    STARTED = "started"
    STOPPED = "stopped"
    WRONG_START_MODE = "wrong_start_mode"
    IGNORED = "ignored"


@dataclass(frozen=True)
class RecordingEvents:
    recording_started: threading.Event
    return_to_start: threading.Event
    stop_and_save: threading.Event
    stop_no_save: threading.Event
    skip_sleep: threading.Event

    @classmethod
    def create(cls) -> "RecordingEvents":
        return cls(
            recording_started=threading.Event(),
            return_to_start=threading.Event(),
            stop_and_save=threading.Event(),
            stop_no_save=threading.Event(),
            skip_sleep=threading.Event(),
        )


class RecordingTriggerController:
    """Apply an atomic `b` transition to the recorder's existing events."""

    def __init__(self, events: RecordingEvents, *, start_trigger: str):
        if start_trigger not in {"b", "gripper"}:
            raise ValueError(f"unsupported start trigger: {start_trigger}")
        self._events = events
        self._start_trigger = start_trigger
        self._lock = threading.Lock()
        self._stopped = False

    def handle_b(self) -> TriggerResult:
        with self._lock:
            if (
                self._stopped
                or self._events.stop_and_save.is_set()
                or self._events.stop_no_save.is_set()
            ):
                return TriggerResult.IGNORED

            if not self._events.recording_started.is_set():
                if self._start_trigger != "b":
                    return TriggerResult.WRONG_START_MODE
                self._events.recording_started.set()
                return TriggerResult.STARTED

            self._events.return_to_start.set()
            self._events.stop_and_save.set()
            self._events.skip_sleep.set()
            self._stopped = True
            return TriggerResult.STOPPED
