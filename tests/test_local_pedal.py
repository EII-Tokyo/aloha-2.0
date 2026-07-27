import struct

from aloha.local_pedal import FootPedalEventDecoder


INPUT_EVENT = struct.Struct("llHHI")
EV_KEY = 1
KEY_B = 48


def event_bytes(event_type=EV_KEY, code=KEY_B, value=1):
    return INPUT_EVENT.pack(0, 0, event_type, code, value)


def test_decoder_accepts_only_key_b_press():
    decoder = FootPedalEventDecoder()

    assert decoder.feed(event_bytes()) == ["b"]
    assert decoder.feed(event_bytes(value=0)) == []
    assert decoder.feed(event_bytes(value=2)) == []
    assert decoder.feed(event_bytes(code=30)) == []
    assert decoder.feed(event_bytes(event_type=2)) == []


def test_decoder_reassembles_fragmented_input_event():
    decoder = FootPedalEventDecoder()
    payload = event_bytes()

    assert decoder.feed(payload[:7]) == []
    assert decoder.feed(payload[7:]) == ["b"]


def test_decoder_handles_multiple_records_per_read():
    decoder = FootPedalEventDecoder()

    assert decoder.feed(
        event_bytes(value=1) + event_bytes(value=0) + event_bytes(value=1)
    ) == ["b", "b"]
