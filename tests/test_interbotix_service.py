import pytest
from types import SimpleNamespace

from aloha.interbotix_service import (
    InterbotixServiceError,
    InterbotixServiceTimeout,
    set_operating_modes_with_timeout,
    torque_enable_with_timeout,
    wait_for_service_future,
)


class PendingFuture:
    def __init__(self):
        self.cancelled = False

    def done(self):
        return False

    def cancel(self):
        self.cancelled = True


class RecordingNode:
    def __init__(self):
        self.calls = []

    def wait_until_future_complete(self, future, timeout_sec=None):
        self.calls.append((future, timeout_sec))


class CompletedFuture:
    def __init__(self, *, result=None, exception=None):
        self._result = result
        self._exception = exception

    def done(self):
        return True

    def exception(self):
        return self._exception

    def result(self):
        return self._result


class RecordingClient:
    def __init__(self, future):
        self.future = future
        self.requests = []

    def call_async(self, request):
        self.requests.append(request)
        return self.future


class FakeCore:
    def __init__(self, future):
        self.robot_name = "leader_left"
        self.node = RecordingNode()
        self.srv_set_op_modes = RecordingClient(future)
        self.srv_torque = RecordingClient(future)

    def get_node(self):
        return self.node


class FakeRobot:
    def __init__(self, future):
        self.core = FakeCore(future)


def test_unfinished_service_future_is_cancelled_and_times_out():
    node = RecordingNode()
    future = PendingFuture()

    with pytest.raises(
        InterbotixServiceTimeout,
        match="leader_left gripper operating mode.*0.25",
    ):
        wait_for_service_future(
            node,
            future,
            timeout_sec=0.25,
            operation="leader_left gripper operating mode",
        )

    assert node.calls == [(future, 0.25)]
    assert future.cancelled


def test_completed_service_exception_is_reported_with_operation_name():
    node = RecordingNode()
    future = CompletedFuture(exception=RuntimeError("sdk rejected request"))

    with pytest.raises(
        InterbotixServiceError,
        match="leader_left arm operating mode.*sdk rejected request",
    ):
        wait_for_service_future(
            node,
            future,
            timeout_sec=0.25,
            operation="leader_left arm operating mode",
        )


def test_bounded_operating_mode_and_torque_calls_build_expected_requests():
    response = object()
    future = CompletedFuture(result=response)
    robot = FakeRobot(future)

    assert set_operating_modes_with_timeout(
        robot,
        "group",
        "arm",
        "position",
        timeout_sec=0.5,
        request_factory=SimpleNamespace,
    ) is response
    assert torque_enable_with_timeout(
        robot,
        "single",
        "gripper",
        True,
        timeout_sec=0.5,
        request_factory=SimpleNamespace,
    ) is response

    mode_request = robot.core.srv_set_op_modes.requests[0]
    assert (mode_request.cmd_type, mode_request.name, mode_request.mode) == (
        "group",
        "arm",
        "position",
    )
    torque_request = robot.core.srv_torque.requests[0]
    assert (
        torque_request.cmd_type,
        torque_request.name,
        torque_request.enable,
    ) == ("single", "gripper", True)
    assert robot.core.node.calls == [(future, 0.5), (future, 0.5)]
