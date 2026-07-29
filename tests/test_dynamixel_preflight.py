from pathlib import Path

import pytest
import yaml

from aloha.dynamixel_preflight import (
    BusExpectation,
    DynamixelConfigError,
    DynamixelPreflightError,
    MotorExpectation,
    ProbeIssue,
    load_bus_expectation,
    probe_bus,
    run_preflight,
)


def write_yaml(path: Path, value: object) -> Path:
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")
    return path


def test_load_bus_expectation_reads_port_joint_names_and_ids(tmp_path):
    mode_path = write_yaml(
        tmp_path / "mode.yaml",
        {"port": "/dev/ttyTEST0"},
    )
    motor_path = write_yaml(
        tmp_path / "motors.yaml",
        {
            "motors": {
                "waist": {"ID": 1},
                "gripper": {"ID": 9},
            }
        },
    )

    bus = load_bus_expectation("leader_left", mode_path, motor_path)

    assert bus == BusExpectation(
        robot_name="leader_left",
        port="/dev/ttyTEST0",
        motors=(
            MotorExpectation("waist", 1),
            MotorExpectation("gripper", 9),
        ),
    )


@pytest.mark.parametrize(
    ("mode_config", "motor_config", "message"),
    [
        ({}, {"motors": {"waist": {"ID": 1}}}, "port"),
        ({"port": "  "}, {"motors": {"waist": {"ID": 1}}}, "port"),
        ({"port": "/dev/test"}, {}, "motors"),
        ({"port": "/dev/test"}, {"motors": {}}, "motors"),
        (
            {"port": "/dev/test"},
            {"motors": {"waist": {"ID": 1}, "shoulder": {"ID": 1}}},
            "duplicate",
        ),
        (
            {"port": "/dev/test"},
            {"motors": {"waist": {"ID": True}}},
            "integer",
        ),
        (
            {"port": "/dev/test"},
            {"motors": {"waist": {"ID": -1}}},
            "0..252",
        ),
        (
            {"port": "/dev/test"},
            {"motors": {"waist": {"ID": 253}}},
            "0..252",
        ),
        (
            {"port": "/dev/test"},
            {"motors": {"waist": {}}},
            "ID",
        ),
    ],
)
def test_load_bus_expectation_rejects_invalid_configuration(
    tmp_path,
    mode_config,
    motor_config,
    message,
):
    mode_path = write_yaml(tmp_path / "mode.yaml", mode_config)
    motor_path = write_yaml(tmp_path / "motors.yaml", motor_config)

    with pytest.raises(DynamixelConfigError) as exc_info:
        load_bus_expectation("follower_left", mode_path, motor_path)

    rendered = str(exc_info.value)
    assert "follower_left" in rendered
    assert message in rendered


class FakePort:
    def __init__(self, *, opens=True, sets_baud=True):
        self.opens = opens
        self.sets_baud = sets_baud
        self.open_calls = 0
        self.baud_calls = []
        self.closed = 0

    def openPort(self):
        self.open_calls += 1
        return self.opens

    def setBaudRate(self, baud):
        self.baud_calls.append(baud)
        return self.sets_baud

    def closePort(self):
        self.closed += 1


class FakePacket:
    def __init__(self, responses=None):
        self.responses = responses or {}
        self.calls = []

    def ping(self, port, motor_id):
        self.calls.append((port, motor_id))
        response = self.responses.get(motor_id, (1000 + motor_id, 0, 0))
        if isinstance(response, Exception):
            raise response
        return response


def sample_bus(robot_name="leader_left", port="/dev/ttyTEST0"):
    return BusExpectation(
        robot_name=robot_name,
        port=port,
        motors=(
            MotorExpectation("waist", 1),
            MotorExpectation("gripper", 9),
        ),
    )


def test_probe_bus_pings_every_motor_with_protocol_2_and_closes_port():
    port = FakePort()
    packet = FakePacket()
    protocols = []

    issues = probe_bus(
        sample_bus(),
        port_handler_factory=lambda configured_port: (
            port if configured_port == "/dev/ttyTEST0" else None
        ),
        packet_handler_factory=lambda protocol: (
            protocols.append(protocol) or packet
        ),
    )

    assert issues == ()
    assert port.open_calls == 1
    assert port.baud_calls == [1_000_000]
    assert protocols == [2.0]
    assert packet.calls == [(port, 1), (port, 9)]
    assert port.closed == 1


@pytest.mark.parametrize(
    ("port", "packet", "message", "expected_close_calls"),
    [
        (FakePort(opens=False), FakePacket(), "open", 0),
        (FakePort(sets_baud=False), FakePacket(), "baud", 1),
        (
            FakePort(),
            FakePacket({1: RuntimeError("packet exploded")}),
            "packet exploded",
            1,
        ),
    ],
)
def test_probe_bus_closes_only_open_ports_on_transport_failures(
    port,
    packet,
    message,
    expected_close_calls,
):
    issues = probe_bus(
        sample_bus(),
        port_handler_factory=lambda _configured_port: port,
        packet_handler_factory=lambda _protocol: packet,
    )

    assert len(issues) == 1
    assert issues[0].motor is None
    assert message in issues[0].detail
    assert port.closed == expected_close_calls


def test_probe_bus_preserves_open_exception_without_unsafe_close():
    class FailedOpenPort(FakePort):
        def openPort(self):
            raise RuntimeError("serial device missing")

        def closePort(self):
            raise AssertionError("unopened SDK port must not be closed")

    issues = probe_bus(
        sample_bus(),
        port_handler_factory=lambda _configured_port: FailedOpenPort(),
        packet_handler_factory=lambda _protocol: FakePacket(),
    )

    assert issues == (ProbeIssue(None, "failed to open port: serial device missing"),)


@pytest.mark.parametrize(
    ("response", "message"),
    [
        ((0, 7, 0), "communication result 7"),
        ((0, 0, 4), "DYNAMIXEL error 4"),
    ],
)
def test_probe_bus_reports_exact_missing_motor(response, message):
    port = FakePort()
    packet = FakePacket({9: response})

    issues = probe_bus(
        sample_bus(),
        port_handler_factory=lambda _configured_port: port,
        packet_handler_factory=lambda _protocol: packet,
    )

    assert issues == (
        ProbeIssue(
            motor=MotorExpectation("gripper", 9),
            detail=message,
        ),
    )
    assert port.closed == 1


def test_run_preflight_checks_buses_in_order_without_unneeded_sleep():
    buses = (
        sample_bus("leader_left", "/dev/leader"),
        sample_bus("follower_left", "/dev/follower"),
    )
    calls = []
    sleeps = []

    run_preflight(
        buses,
        probe_fn=lambda bus: calls.append(bus.robot_name) or (),
        sleep_fn=sleeps.append,
        log_fn=lambda _message: None,
    )

    assert calls == ["leader_left", "follower_left"]
    assert sleeps == []


def test_run_preflight_retries_twice_then_continues_after_third_success():
    bus = sample_bus()
    issue = ProbeIssue(MotorExpectation("gripper", 9), "no status packet")
    responses = [(issue,), (issue,), ()]
    sleeps = []
    messages = []

    run_preflight(
        (bus,),
        attempts=3,
        retry_delay=1.0,
        probe_fn=lambda _bus: responses.pop(0),
        sleep_fn=sleeps.append,
        log_fn=messages.append,
    )

    assert responses == []
    assert sleeps == [1.0, 1.0]
    assert any("attempt 2/3" in message for message in messages)
    assert any("leader_left passed" in message for message in messages)


def test_run_preflight_aborts_after_final_failure_without_later_bus():
    failed_bus = sample_bus("follower_left", "/dev/follower-left")
    later_bus = sample_bus("follower_right", "/dev/follower-right")
    issue = ProbeIssue(MotorExpectation("gripper", 9), "no status packet")
    calls = []

    with pytest.raises(DynamixelPreflightError) as exc_info:
        run_preflight(
            (failed_bus, later_bus),
            attempts=3,
            retry_delay=0.25,
            probe_fn=lambda bus: calls.append(bus.robot_name) or (issue,),
            sleep_fn=lambda _delay: None,
            log_fn=lambda _message: None,
        )

    assert calls == ["follower_left", "follower_left", "follower_left"]
    rendered = str(exc_info.value)
    assert "follower_left" in rendered
    assert "/dev/follower-left" in rendered
    assert "gripper" in rendered
    assert "ID 9" in rendered
    assert "3/3" in rendered


@pytest.mark.parametrize(
    ("attempts", "retry_delay", "message"),
    [(0, 1.0, "attempts"), (1, -0.1, "retry_delay")],
)
def test_run_preflight_rejects_invalid_retry_configuration(
    attempts,
    retry_delay,
    message,
):
    with pytest.raises(ValueError, match=message):
        run_preflight(
            (sample_bus(),),
            attempts=attempts,
            retry_delay=retry_delay,
        )
