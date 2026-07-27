"""Local Linux input support for the PCsensor recording foot pedal."""

from __future__ import annotations

import struct


INPUT_EVENT_STRUCT = struct.Struct("llHHI")
EV_KEY = 1
KEY_B = 48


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
