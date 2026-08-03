"""Fresh-process recovery fallback for an invalid parent ROS context."""

from __future__ import annotations

import json
import os
import uuid
from dataclasses import dataclass
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Callable

from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
)
from aloha.safety_state import read_safety_state


class ExternalRecoveryError(RuntimeError):
    """Raised when a fresh recovery process cannot prove a safe result."""


@dataclass(frozen=True)
class ProcessStopResult:
    reaped: bool
    failures: tuple[tuple[str, BaseException], ...]


class ExternalRecoveryChildStillAlive(ExternalRecoveryError):
    """A recovery child survived bounded cleanup and still owns its ID."""

    def __init__(
        self,
        *,
        process,
        recovery_id: str,
        stop_timeout_seconds: float,
        original_error: BaseException,
        stop_result: ProcessStopResult,
    ) -> None:
        self.process = process
        self.recovery_id = recovery_id
        self.stop_timeout_seconds = stop_timeout_seconds
        self.original_error = original_error
        self.stop_result = stop_result
        super().__init__(
            "standalone recovery child is still alive after bounded cleanup: "
            f"recovery_id={recovery_id}, pid={getattr(process, 'pid', None)}"
        )


def bounded_best_effort_log(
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


def _stop_process_bounded(process, *, timeout: float) -> ProcessStopResult:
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
        return ProcessStopResult(True, tuple(failures))

    attempt("terminate", process.terminate)
    reaped = False
    try:
        wait_result = process.wait(timeout=timeout)
    except (subprocess.TimeoutExpired, TimeoutError) as exc:
        failures.append(("wait_timeout", exc))
        attempt("kill", process.kill)
        wait_result = attempt(
            "wait_after_kill",
            lambda: process.wait(timeout=timeout),
        )
        reaped = wait_result is not None
    except BaseException as exc:
        failures.append(("wait", exc))
        attempt("kill", process.kill)
        wait_result = attempt(
            "wait_after_kill",
            lambda: process.wait(timeout=timeout),
        )
        reaped = wait_result is not None
    else:
        reaped = wait_result is not None
        if not reaped:
            attempt("kill", process.kill)
            wait_result = attempt(
                "wait_after_kill",
                lambda: process.wait(timeout=timeout),
            )
            reaped = wait_result is not None

    final_returncode = attempt("poll_after_cleanup", process.poll)
    if final_returncode is not None:
        reaped = True
    return ProcessStopResult(reaped, tuple(failures))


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
        stop_timeout = max(0.0, float(process_stop_timeout_seconds))
        stop_result = _stop_process_bounded(
            process,
            timeout=stop_timeout,
        )
        if not stop_result.reaped:
            raise ExternalRecoveryChildStillAlive(
                process=process,
                recovery_id=recovery_id,
                stop_timeout_seconds=stop_timeout,
                original_error=exc,
                stop_result=stop_result,
            ) from exc
        if stop_result.failures:
            details = "; ".join(
                f"{stage}: {type(error).__name__}: {error}"
                for stage, error in stop_result.failures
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
    still_alive_retry_poll_seconds: float = 1.0,
    retry_backoff_sleep: Callable[[float], None] = time.sleep,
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
        except ExternalRecoveryChildStillAlive as exc:
            bounded_best_effort_log(
                logger,
                f"[external-recovery] {recovery_id} child remains alive; "
                "refusing to spawn another child",
            )
            while True:
                try:
                    retry = retry_requested(still_alive_retry_poll_seconds)
                except BaseException as retry_error:
                    bounded_best_effort_log(
                        logger,
                        "[external-recovery] retry callback failed while the "
                        f"same child remains alive: {retry_error}",
                    )
                    retry_backoff_sleep(still_alive_retry_poll_seconds)
                    continue
                if not retry:
                    continue
                stop_result = _stop_process_bounded(
                    exc.process,
                    timeout=exc.stop_timeout_seconds,
                )
                if stop_result.failures:
                    details = "; ".join(
                        f"{stage}: {type(error).__name__}: {error}"
                        for stage, error in stop_result.failures
                    )
                    bounded_best_effort_log(
                        logger,
                        f"[external-recovery] same-child cleanup: {details}",
                    )
                if stop_result.reaped:
                    break
            continue
        except ExternalRecoveryError as exc:
            bounded_best_effort_log(
                logger,
                f"[external-recovery] {recovery_id} failed: {exc}",
            )
            wait_for_restart(recovery_id, exc)
