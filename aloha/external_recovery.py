"""Fresh-process recovery fallback for an invalid parent ROS context."""

from __future__ import annotations

import json
import os
import uuid
from pathlib import Path
import signal
import subprocess
import sys
from typing import Callable

from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
)
from aloha.safety_state import read_safety_state


class ExternalRecoveryError(RuntimeError):
    """Raised when a fresh recovery process cannot prove a safe result."""


def _bounded_best_effort_log(
    logger: Callable[[str], None],
    message: object,
    *,
    limit: int = 512,
) -> None:
    """Emit one bounded line; ordinary logger failures never alter control."""

    try:
        bounded = " ".join(str(message).split())[: max(0, int(limit))]
        logger(bounded)
    except Exception:
        pass


def _stop_process_bounded(process, *, timeout: float) -> list[tuple[str, BaseException]]:
    """Best-effort terminate, escalate, and reap a spawned recovery child."""

    failures: list[tuple[str, BaseException]] = []

    def attempt(stage, operation):
        try:
            return operation()
        except BaseException as exc:
            failures.append((stage, exc))
            return None

    returncode = attempt("poll", process.poll)
    if returncode is not None:
        return failures

    attempt("terminate", process.terminate)
    try:
        process.wait(timeout=timeout)
    except (subprocess.TimeoutExpired, TimeoutError):
        attempt("kill", process.kill)
        attempt("wait_after_kill", lambda: process.wait(timeout=timeout))
    except BaseException as exc:
        failures.append(("wait", exc))
        attempt("kill", process.kill)
        attempt("wait_after_kill", lambda: process.wait(timeout=timeout))
    else:
        final_returncode = attempt("poll_after_wait", process.poll)
        if final_returncode is None:
            attempt("kill", process.kill)
            attempt(
                "wait_after_kill",
                lambda: process.wait(timeout=timeout),
            )
    return failures


def _report_from_safe_payload(payload: dict) -> SafeSleepReport:
    robots = payload.get("robots")
    if not isinstance(robots, dict) or not robots:
        raise ExternalRecoveryError(
            "SAFE_TO_STOP state has no robot results"
        )
    results = {}
    for robot_name, item in robots.items():
        try:
            status = SleepStatus(item["status"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ExternalRecoveryError(
                f"{robot_name} has invalid recovery status"
            ) from exc
        result = RobotSleepResult(
            robot_name=robot_name,
            status=status,
            max_error_rad=item.get("max_error_rad"),
            reason=str(item.get("reason", "")),
            phase=str(item.get("phase", "unknown")),
            torque_off_verified=(
                item.get("torque_off_verified") is True
            ),
        )
        results[robot_name] = result
    report = SafeSleepReport(results=results)
    if not report.safe_to_stop:
        raise ExternalRecoveryError(
            "SAFE_TO_STOP payload contains an unverified robot"
        )
    return report


def run_external_recovery(
    *,
    robot_name: str,
    recovery_id: str,
    gravity_compensation_active: bool,
    sleep_script: Path,
    process_factory: Callable[..., object] = subprocess.Popen,
    read_state: Callable[[], dict] = read_safety_state,
    retry_requested: Callable[[float], bool],
    signal_process: Callable[[int, int], None] = os.kill,
    poll_seconds: float = 1.0,
    process_stop_timeout_seconds: float = 5.0,
) -> SafeSleepReport:
    """Wait for one matching standalone child to prove every arm safe."""

    command = [
        sys.executable,
        "-u",
        str(sleep_script),
        "--all",
        "--robot",
        robot_name,
        "--recovery-id",
        recovery_id,
    ]
    if gravity_compensation_active:
        command.append("--gravity-compensation-active")
    try:
        process = process_factory(
            command,
            stdin=subprocess.DEVNULL,
        )
    except OSError as exc:
        raise ExternalRecoveryError(
            f"failed to start standalone recovery: {exc}"
        ) from exc

    try:
        while True:
            payload = None
            try:
                payload = read_state()
            except (FileNotFoundError, json.JSONDecodeError, OSError):
                pass

            if payload is not None and payload.get("schema_version") == 2:
                observed_id = payload.get("recovery_id")
                if observed_id != recovery_id:
                    raise ExternalRecoveryError(
                        "external recovery_id mismatch: "
                        f"expected {recovery_id}, observed {observed_id}"
                    )
                source = payload.get("source")
                state = payload.get("state")
                if source == "standalone":
                    owner_pid = payload.get("owner_pid")
                    if owner_pid != process.pid:
                        raise ExternalRecoveryError(
                            "external recovery owner_pid mismatch: "
                            f"expected {process.pid}, observed {owner_pid}"
                        )
                    if (
                        state == "SAFE_TO_STOP"
                        and payload.get("safe_to_stop") is True
                    ):
                        return _report_from_safe_payload(payload)
                    if (
                        state == "UNSAFE_HOLD"
                        and retry_requested(poll_seconds)
                    ):
                        signal_process(process.pid, signal.SIGUSR1)
                        continue

            returncode = process.poll()
            if returncode is not None:
                raise ExternalRecoveryError(
                    "standalone recovery exited before SAFE_TO_STOP: "
                    f"returncode={returncode}"
                )
            if payload is None or payload.get("state") != "UNSAFE_HOLD":
                retry_requested(poll_seconds)
    except BaseException as exc:
        cleanup_failures = _stop_process_bounded(
            process,
            timeout=max(0.0, float(process_stop_timeout_seconds)),
        )
        if cleanup_failures:
            details = "; ".join(
                f"{stage}: {type(error).__name__}: {error}"
                for stage, error in cleanup_failures
            )
            raise ExternalRecoveryError(
                f"standalone child cleanup failed: {details}"[:512]
            ) from exc
        raise


def _new_recovery_id() -> str:
    return uuid.uuid4().hex


def supervise_external_recovery(
    *,
    robot_name: str,
    gravity_compensation_active: bool,
    sleep_script: Path,
    retry_requested: Callable[[float], bool],
    prepare_attempt: Callable[[str], None],
    wait_for_restart: Callable[[str, ExternalRecoveryError], None],
    recovery_id_factory: Callable[[], str] = _new_recovery_id,
    run_attempt: Callable[..., SafeSleepReport] = run_external_recovery,
    logger: Callable[[str], None] = print,
) -> SafeSleepReport:
    """Start fresh standalone children until one proves it is safe to stop."""

    while True:
        recovery_id = recovery_id_factory()
        prepare_attempt(recovery_id)
        try:
            return run_attempt(
                robot_name=robot_name,
                recovery_id=recovery_id,
                gravity_compensation_active=gravity_compensation_active,
                sleep_script=sleep_script,
                retry_requested=retry_requested,
            )
        except ExternalRecoveryError as exc:
            _bounded_best_effort_log(
                logger,
                f"[external-recovery] {recovery_id} failed: {exc}",
            )
            wait_for_restart(recovery_id, exc)
