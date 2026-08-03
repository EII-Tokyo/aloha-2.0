from pathlib import Path
import signal
import sys

import pytest

from aloha.external_recovery import (
    ExternalRecoveryError,
    run_external_recovery,
    supervise_external_recovery,
)
from aloha.safe_sleep import (
    RobotSleepResult,
    SafeSleepReport,
    SleepStatus,
)


class FakeProcess:
    def __init__(self, pid=321):
        self.pid = pid
        self.command = None
        self.returncode = None

    def poll(self):
        return self.returncode


def safe_payload(*, recovery_id="abc", owner_pid=321):
    return {
        "schema_version": 2,
        "state": "SAFE_TO_STOP",
        "safe_to_stop": True,
        "recovery_id": recovery_id,
        "owner_pid": owner_pid,
        "source": "standalone",
        "context_ok": True,
        "robots": {
            "leader_left": {
                "status": "slept_verified",
                "phase": "complete",
                "reason": "verified",
                "max_error_rad": 0.01,
                "torque_off_verified": True,
            }
        },
    }


def process_factory_for(process, calls):
    def factory(command, **kwargs):
        process.command = command
        calls.append(kwargs)
        return process

    return factory


def safe_report():
    return SafeSleepReport(
        results={
            "leader_left": RobotSleepResult(
                robot_name="leader_left",
                status=SleepStatus.SLEPT_VERIFIED,
                max_error_rad=0.01,
                reason="verified",
                phase="complete",
                torque_off_verified=True,
            )
        }
    )


def test_supervisor_returns_first_success_without_waiting_for_restart():
    report = safe_report()
    prepared = []
    attempted = []
    waited = []

    def run_attempt(**kwargs):
        attempted.append(kwargs["recovery_id"])
        return report

    result = supervise_external_recovery(
        robot_name="aloha_stationary",
        gravity_compensation_active=False,
        sleep_script=Path("/repo/scripts/sleep.py"),
        retry_requested=lambda _timeout: False,
        prepare_attempt=prepared.append,
        wait_for_restart=lambda recovery_id, exc: waited.append(
            (recovery_id, exc)
        ),
        recovery_id_factory=lambda: "attempt-1",
        run_attempt=run_attempt,
    )

    assert result is report
    assert prepared == ["attempt-1"]
    assert attempted == ["attempt-1"]
    assert waited == []


def test_supervisor_restarts_with_fresh_id_after_child_exit():
    report = safe_report()
    recovery_ids = iter(["attempt-1", "attempt-2"])
    prepared = []
    attempted = []
    waited = []

    def run_attempt(**kwargs):
        attempted.append(kwargs["recovery_id"])
        if kwargs["recovery_id"] == "attempt-1":
            raise ExternalRecoveryError("child exited")
        return report

    result = supervise_external_recovery(
        robot_name="aloha_stationary",
        gravity_compensation_active=False,
        sleep_script=Path("/repo/scripts/sleep.py"),
        retry_requested=lambda _timeout: False,
        prepare_attempt=prepared.append,
        wait_for_restart=lambda recovery_id, exc: waited.append(
            (recovery_id, exc)
        ),
        recovery_id_factory=lambda: next(recovery_ids),
        run_attempt=run_attempt,
    )

    assert result is report
    assert prepared == ["attempt-1", "attempt-2"]
    assert attempted == ["attempt-1", "attempt-2"]
    assert len(waited) == 1
    assert waited[0][0] == "attempt-1"
    assert str(waited[0][1]) == "child exited"


def test_external_recovery_is_unbuffered_and_accepts_only_child_state():
    process = FakeProcess()
    factory_calls = []

    report = run_external_recovery(
        robot_name="aloha_stationary",
        recovery_id="abc",
        gravity_compensation_active=False,
        sleep_script=Path("/repo/scripts/sleep.py"),
        process_factory=process_factory_for(
            process,
            factory_calls,
        ),
        read_state=lambda: safe_payload(),
        retry_requested=lambda _timeout: False,
    )

    assert process.command == [
        sys.executable,
        "-u",
        "/repo/scripts/sleep.py",
        "--all",
        "--robot",
        "aloha_stationary",
        "--recovery-id",
        "abc",
    ]
    assert factory_calls[0]["stdin"] is not None
    assert report.safe_to_stop
    assert report.results["leader_left"].torque_off_verified


def test_explicit_gravity_state_is_forwarded_only_when_active():
    process = FakeProcess()

    run_external_recovery(
        robot_name="aloha_stationary",
        recovery_id="abc",
        gravity_compensation_active=True,
        sleep_script=Path("/repo/scripts/sleep.py"),
        process_factory=process_factory_for(process, []),
        read_state=lambda: safe_payload(),
        retry_requested=lambda _timeout: False,
    )

    assert process.command[-1] == "--gravity-compensation-active"


@pytest.mark.parametrize(
    "payload,match",
    [
        (safe_payload(recovery_id="other"), "recovery_id"),
        (safe_payload(owner_pid=999), "owner_pid"),
    ],
)
def test_external_recovery_rejects_mismatched_identity(payload, match):
    process = FakeProcess()

    with pytest.raises(ExternalRecoveryError, match=match):
        run_external_recovery(
            robot_name="aloha_stationary",
            recovery_id="abc",
            gravity_compensation_active=False,
            sleep_script=Path("/repo/scripts/sleep.py"),
            process_factory=process_factory_for(process, []),
            read_state=lambda: payload,
            retry_requested=lambda _timeout: False,
        )


def test_unsafe_hold_retry_is_forwarded_to_child_with_sigusr1():
    process = FakeProcess()
    states = iter(
        [
            {
                **safe_payload(),
                "state": "UNSAFE_HOLD",
                "safe_to_stop": False,
            },
            safe_payload(),
        ]
    )
    sent = []

    report = run_external_recovery(
        robot_name="aloha_stationary",
        recovery_id="abc",
        gravity_compensation_active=False,
        sleep_script=Path("/repo/scripts/sleep.py"),
        process_factory=process_factory_for(process, []),
        read_state=lambda: next(states),
        retry_requested=lambda _timeout: True,
        signal_process=lambda pid, sig: sent.append((pid, sig)),
    )

    assert report.safe_to_stop
    assert sent == [(process.pid, signal.SIGUSR1)]


def test_child_exit_before_safe_state_fails_closed():
    process = FakeProcess()
    process.returncode = 2

    with pytest.raises(ExternalRecoveryError, match="exited"):
        run_external_recovery(
            robot_name="aloha_stationary",
            recovery_id="abc",
            gravity_compensation_active=False,
            sleep_script=Path("/repo/scripts/sleep.py"),
            process_factory=process_factory_for(process, []),
            read_state=lambda: {
                **safe_payload(),
                "state": "RECOVERY_IN_PROGRESS",
                "safe_to_stop": False,
            },
            retry_requested=lambda _timeout: False,
        )
