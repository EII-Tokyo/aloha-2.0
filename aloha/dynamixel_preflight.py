"""Read-only DYNAMIXEL bus checks performed before ALOHA launch actions."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import time
from typing import Any, Callable, Sequence

import yaml


@dataclass(frozen=True)
class MotorExpectation:
    joint_name: str
    motor_id: int


@dataclass(frozen=True)
class BusExpectation:
    robot_name: str
    port: str
    motors: tuple[MotorExpectation, ...]


class DynamixelConfigError(ValueError):
    """Raised when preflight configuration cannot be validated."""


class DynamixelPreflightError(RuntimeError):
    """Raised when a configured DYNAMIXEL bus fails all probe attempts."""


@dataclass(frozen=True)
class ProbeIssue:
    motor: MotorExpectation | None
    detail: str


def _load_yaml_mapping(
    robot_name: str,
    path: str | Path,
    *,
    description: str,
) -> dict[str, Any]:
    config_path = Path(path)
    try:
        loaded = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise DynamixelConfigError(
            f"{robot_name}: could not load {description} {config_path}: {error}"
        ) from error
    if not isinstance(loaded, dict):
        raise DynamixelConfigError(
            f"{robot_name}: {description} {config_path} must contain a mapping"
        )
    return loaded


def load_bus_expectation(
    robot_name: str,
    mode_config_path: str | Path,
    motor_config_path: str | Path,
) -> BusExpectation:
    """Load one arm's serial port and ordered motor IDs from YAML."""
    mode_config = _load_yaml_mapping(
        robot_name,
        mode_config_path,
        description="mode config",
    )
    port = mode_config.get("port")
    if not isinstance(port, str) or not port.strip():
        raise DynamixelConfigError(
            f"{robot_name}: mode config port must be a non-empty string"
        )

    motor_config = _load_yaml_mapping(
        robot_name,
        motor_config_path,
        description="motor config",
    )
    configured_motors = motor_config.get("motors")
    if not isinstance(configured_motors, dict) or not configured_motors:
        raise DynamixelConfigError(
            f"{robot_name}: motor config motors must be a non-empty mapping"
        )

    motors: list[MotorExpectation] = []
    seen_ids: set[int] = set()
    for joint_name, settings in configured_motors.items():
        if not isinstance(joint_name, str) or not joint_name.strip():
            raise DynamixelConfigError(
                f"{robot_name}: motor joint name must be a non-empty string"
            )
        if not isinstance(settings, dict) or "ID" not in settings:
            raise DynamixelConfigError(
                f"{robot_name}: motor {joint_name} is missing ID"
            )
        motor_id = settings["ID"]
        if isinstance(motor_id, bool) or not isinstance(motor_id, int):
            raise DynamixelConfigError(
                f"{robot_name}: motor {joint_name} ID must be an integer"
            )
        if not 0 <= motor_id <= 252:
            raise DynamixelConfigError(
                f"{robot_name}: motor {joint_name} ID must be in range 0..252"
            )
        if motor_id in seen_ids:
            raise DynamixelConfigError(
                f"{robot_name}: duplicate motor ID {motor_id}"
            )
        seen_ids.add(motor_id)
        motors.append(MotorExpectation(joint_name=joint_name, motor_id=motor_id))

    return BusExpectation(
        robot_name=robot_name,
        port=port.strip(),
        motors=tuple(motors),
    )


def probe_bus(
    bus: BusExpectation,
    *,
    port_handler_factory=None,
    packet_handler_factory=None,
) -> tuple[ProbeIssue, ...]:
    """Ping every expected motor on one bus without writing motor state."""
    if port_handler_factory is None or packet_handler_factory is None:
        from dynamixel_sdk import PacketHandler, PortHandler

        port_handler_factory = port_handler_factory or PortHandler
        packet_handler_factory = packet_handler_factory or PacketHandler

    port_handler = port_handler_factory(bus.port)
    opened = False
    try:
        try:
            opened = bool(port_handler.openPort())
        except Exception as error:
            return (ProbeIssue(None, f"failed to open port: {error}"),)
        if not opened:
            return (ProbeIssue(None, f"failed to open port {bus.port}"),)
        if not port_handler.setBaudRate(1_000_000):
            return (
                ProbeIssue(
                    None,
                    f"failed to set baud rate 1000000 on {bus.port}",
                ),
            )

        packet_handler = packet_handler_factory(2.0)
        issues: list[ProbeIssue] = []
        for motor in bus.motors:
            try:
                _model_number, communication_result, dynamixel_error = (
                    packet_handler.ping(port_handler, motor.motor_id)
                )
            except Exception as error:
                return (ProbeIssue(None, f"ping failed: {error}"),)
            if communication_result != 0:
                issues.append(
                    ProbeIssue(
                        motor,
                        f"communication result {communication_result}",
                    )
                )
            elif dynamixel_error != 0:
                issues.append(
                    ProbeIssue(
                        motor,
                        f"DYNAMIXEL error {dynamixel_error}",
                    )
                )
        return tuple(issues)
    finally:
        if opened:
            port_handler.closePort()


def _format_issues(issues: Sequence[ProbeIssue]) -> str:
    rendered: list[str] = []
    for issue in issues:
        if issue.motor is None:
            rendered.append(issue.detail)
        else:
            rendered.append(
                f"{issue.motor.joint_name} "
                f"(ID {issue.motor.motor_id}): {issue.detail}"
            )
    return "; ".join(rendered)


def run_preflight(
    buses: Sequence[BusExpectation],
    *,
    attempts: int = 3,
    retry_delay: float = 1.0,
    probe_fn: Callable[
        [BusExpectation],
        tuple[ProbeIssue, ...],
    ] = probe_bus,
    sleep_fn: Callable[[float], None] = time.sleep,
    log_fn: Callable[[str], None] = print,
) -> None:
    """Probe selected buses serially and abort after bounded failures."""
    if attempts < 1:
        raise ValueError("attempts must be at least 1")
    if retry_delay < 0:
        raise ValueError("retry_delay must be non-negative")

    for bus in buses:
        last_issues: tuple[ProbeIssue, ...] = ()
        for attempt in range(1, attempts + 1):
            last_issues = tuple(probe_fn(bus))
            if not last_issues:
                log_fn(f"[DYNAMIXEL preflight] {bus.robot_name} passed")
                break
            log_fn(
                f"[DYNAMIXEL preflight] {bus.robot_name} "
                f"attempt {attempt}/{attempts} failed on {bus.port}: "
                f"{_format_issues(last_issues)}"
            )
            if attempt < attempts:
                sleep_fn(retry_delay)
        else:
            raise DynamixelPreflightError(
                f"{bus.robot_name} on {bus.port} failed at "
                f"attempt {attempts}/{attempts}: "
                f"{_format_issues(last_issues)}"
            )
