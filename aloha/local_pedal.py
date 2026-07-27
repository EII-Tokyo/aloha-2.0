"""Local Linux input support for the PCsensor recording foot pedal."""

from __future__ import annotations

import os
import select
import struct
import threading
from pathlib import Path
from typing import Callable, Optional


INPUT_EVENT_STRUCT = struct.Struct("llHHI")
EV_KEY = 1
KEY_B = 48
DEFAULT_PEDAL_PATH = Path(
    "/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd"
)


class FootPedalEventDecoder:
    """Decode complete Linux input records and emit accepted commands."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[str]:
        self._buffer.extend(data)
        commands: list[str] = []
        record_size = INPUT_EVENT_STRUCT.size
        while len(self._buffer) >= record_size:
            raw = bytes(self._buffer[:record_size])
            del self._buffer[:record_size]
            _, _, event_type, code, value = INPUT_EVENT_STRUCT.unpack(raw)
            if event_type == EV_KEY and code == KEY_B and value == 1:
                commands.append("b")
        return commands


class FootPedalListener:
    """Supervise one stable Linux input path for the recorder lifetime."""

    def __init__(
        self,
        path: os.PathLike[str] | str,
        on_press: Callable[[], None],
        *,
        open_device: Callable[[str, int], int] = os.open,
        read_device: Callable[[int, int], bytes] = os.read,
        close_device: Callable[[int], None] = os.close,
        wait_readable: Callable = select.select,
        retry_interval: float = 1.0,
        poll_interval: float = 0.2,
        logger: Callable[[str], None] = print,
    ) -> None:
        if retry_interval <= 0 or poll_interval <= 0:
            raise ValueError("listener intervals must be positive")
        self.path = Path(path)
        self._on_press = on_press
        self._open_device = open_device
        self._read_device = read_device
        self._close_device = close_device
        self._wait_readable = wait_readable
        self._retry_interval = retry_interval
        self._poll_interval = poll_interval
        self._logger = logger
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def __enter__(self) -> "FootPedalListener":
        return self.start()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def start(self) -> "FootPedalListener":
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="aloha-local-foot-pedal",
            daemon=True,
        )
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        thread = self._thread
        self._thread = None
        if thread is not None:
            thread.join(timeout=max(1.0, self._poll_interval * 2))

    def _run(self) -> None:
        while not self._stop.is_set():
            descriptor = None
            try:
                descriptor = self._open_device(
                    str(self.path),
                    os.O_RDONLY | os.O_NONBLOCK,
                )
                self._logger(f"[foot-pedal] 监听设备：{self.path}")
                self._read_open_device(descriptor)
            except OSError as exc:
                if not self._stop.is_set():
                    self._logger(f"[foot-pedal] 设备不可用，等待重试：{exc}")
            finally:
                if descriptor is not None:
                    try:
                        self._close_device(descriptor)
                    except OSError:
                        pass
            if not self._stop.is_set():
                self._stop.wait(self._retry_interval)

    def _read_open_device(self, descriptor: int) -> None:
        decoder = FootPedalEventDecoder()
        while not self._stop.is_set():
            readable, _, _ = self._wait_readable(
                [descriptor],
                [],
                [],
                self._poll_interval,
            )
            if not readable:
                continue
            data = self._read_device(descriptor, INPUT_EVENT_STRUCT.size * 64)
            if not data:
                return
            for command in decoder.feed(data):
                if command == "b":
                    self._on_press()
