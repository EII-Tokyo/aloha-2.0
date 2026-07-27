import threading

import pytest

from aloha.continuous_recorder import (
    EpisodeFinalizer,
    SessionOutcome,
    run_continuous_session,
)


class FinalizerHarness:
    def __init__(
        self,
        *,
        stop_no_save=False,
        stop_and_save=False,
        skip_sleep=False,
        complete_save_result=True,
    ):
        self.lock = threading.RLock()
        self.stop_no_save = threading.Event()
        self.stop_and_save = threading.Event()
        self.skip_sleep = threading.Event()
        self.calls = []
        self.logs = []
        self.complete_save_result = complete_save_result

        if stop_no_save:
            self.stop_no_save.set()
        if stop_and_save:
            self.stop_and_save.set()
        if skip_sleep:
            self.skip_sleep.set()

        self.finalizer = EpisodeFinalizer(
            lock=self.lock,
            stop_no_save=self.stop_no_save,
            stop_and_save=self.stop_and_save,
            skip_sleep=self.skip_sleep,
            complete_save=self.complete_save,
            logger=self.logs.append,
        )

    def _record_locked_call(self, name):
        assert self.lock._is_owned()
        self.calls.append(name)

    def publish(self):
        self._record_locked_call("publish")

    def discard(self):
        self._record_locked_call("discard")

    def complete_save(self):
        self._record_locked_call("complete_save")
        return self.complete_save_result


def test_session_outcome_values_and_sleep_policy_are_explicit():
    assert {outcome.name: outcome.value for outcome in SessionOutcome} == {
        "CONTINUE_NEXT_EPISODE": "continue_next_episode",
        "EXIT_SAVE_AND_SLEEP": "exit_save_and_sleep",
        "EXIT_DISCARD_AND_SLEEP": "exit_discard_and_sleep",
        "EXIT_SAVE_WITHOUT_SLEEP": "exit_save_without_sleep",
        "EXIT_FAILURE_AND_SLEEP": "exit_failure_and_sleep",
    }
    assert {
        outcome: outcome.requires_sleep
        for outcome in SessionOutcome
    } == {
        SessionOutcome.CONTINUE_NEXT_EPISODE: True,
        SessionOutcome.EXIT_SAVE_AND_SLEEP: True,
        SessionOutcome.EXIT_DISCARD_AND_SLEEP: True,
        SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP: False,
        SessionOutcome.EXIT_FAILURE_AND_SLEEP: True,
    }


def test_normal_save_publishes_then_completes_trigger_under_lock():
    harness = FinalizerHarness()

    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )

    assert result is SessionOutcome.CONTINUE_NEXT_EPISODE
    assert harness.calls == ["publish", "complete_save"]
    assert harness.logs == []


def test_s_discards_under_lock_and_never_publishes():
    harness = FinalizerHarness(stop_no_save=True)

    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )

    assert result is SessionOutcome.EXIT_DISCARD_AND_SLEEP
    assert harness.calls == ["discard"]
    assert harness.logs == []


@pytest.mark.parametrize(
    ("skip_sleep", "expected"),
    [
        (False, SessionOutcome.EXIT_SAVE_AND_SLEEP),
        (True, SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP),
    ],
)
def test_m_and_r_publish_under_lock_then_exit(skip_sleep, expected):
    harness = FinalizerHarness(stop_and_save=True, skip_sleep=skip_sleep)

    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )

    assert result is expected
    assert harness.calls == ["publish"]
    assert harness.logs == []


@pytest.mark.parametrize("stop_and_save", [False, True])
def test_publish_exception_is_logged_and_fails_closed(stop_and_save):
    harness = FinalizerHarness(stop_and_save=stop_and_save)

    def failing_publish():
        harness._record_locked_call("publish")
        raise RuntimeError("publication broke")

    result = harness.finalizer.finalize_validated(
        publish=failing_publish,
        discard=harness.discard,
    )

    assert result is SessionOutcome.EXIT_FAILURE_AND_SLEEP
    assert harness.calls == ["publish"]
    assert len(harness.logs) == 1
    assert "publication broke" in harness.logs[0]


def test_complete_save_false_is_logged_and_fails_closed():
    harness = FinalizerHarness(complete_save_result=False)

    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )

    assert result is SessionOutcome.EXIT_FAILURE_AND_SLEEP
    assert harness.calls == ["publish", "complete_save"]
    assert len(harness.logs) == 1
    assert "complete_save" in harness.logs[0]


def test_complete_save_exception_is_logged_and_fails_closed():
    harness = FinalizerHarness()

    def failing_complete_save():
        harness._record_locked_call("complete_save")
        raise RuntimeError("trigger completion broke")

    harness.finalizer = EpisodeFinalizer(
        lock=harness.lock,
        stop_no_save=harness.stop_no_save,
        stop_and_save=harness.stop_and_save,
        skip_sleep=harness.skip_sleep,
        complete_save=failing_complete_save,
        logger=harness.logs.append,
    )

    result = harness.finalizer.finalize_validated(
        publish=harness.publish,
        discard=harness.discard,
    )

    assert result is SessionOutcome.EXIT_FAILURE_AND_SLEEP
    assert harness.calls == ["publish", "complete_save"]
    assert len(harness.logs) == 1
    assert "trigger completion broke" in harness.logs[0]


def test_two_episodes_share_one_runtime_and_cleanup_once():
    calls = []
    runtime = object()
    outcomes = iter(
        [
            SessionOutcome.CONTINUE_NEXT_EPISODE,
            SessionOutcome.EXIT_DISCARD_AND_SLEEP,
        ]
    )

    result = run_continuous_session(
        create_runtime=lambda: calls.append("startup") or runtime,
        capture_episode=lambda seen_runtime, index: (
            calls.append(("capture", seen_runtime, index))
            or next(outcomes)
        ),
        next_index=lambda index: index + 1,
        initial_index=6,
        final_cleanup=lambda seen_runtime, sleep: calls.append(
            ("cleanup", seen_runtime, sleep)
        ),
    )

    assert result is SessionOutcome.EXIT_DISCARD_AND_SLEEP
    assert calls == [
        "startup",
        ("capture", runtime, 6),
        ("capture", runtime, 7),
        ("cleanup", runtime, True),
    ]


def test_r_cleans_up_once_without_sleep():
    calls = []
    runtime = object()

    result = run_continuous_session(
        create_runtime=lambda: calls.append("startup") or runtime,
        capture_episode=lambda seen_runtime, index: (
            calls.append(("capture", seen_runtime, index))
            or SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP
        ),
        next_index=lambda index: pytest.fail("next_index must not run"),
        initial_index=3,
        final_cleanup=lambda seen_runtime, sleep: calls.append(
            ("cleanup", seen_runtime, sleep)
        ),
    )

    assert result is SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP
    assert calls == [
        "startup",
        ("capture", runtime, 3),
        ("cleanup", runtime, False),
    ]


@pytest.mark.parametrize("failure_source", ["capture", "next_index"])
def test_loop_exception_cleans_up_once_with_sleep_then_propagates(failure_source):
    calls = []
    runtime = object()

    def capture_episode(seen_runtime, index):
        calls.append(("capture", seen_runtime, index))
        if failure_source == "capture":
            raise RuntimeError("capture broke")
        return SessionOutcome.CONTINUE_NEXT_EPISODE

    def next_index(index):
        calls.append(("next_index", index))
        raise RuntimeError("index broke")

    expected_message = (
        "capture broke" if failure_source == "capture" else "index broke"
    )
    with pytest.raises(RuntimeError, match=expected_message):
        run_continuous_session(
            create_runtime=lambda: calls.append("startup") or runtime,
            capture_episode=capture_episode,
            next_index=next_index,
            initial_index=11,
            final_cleanup=lambda seen_runtime, sleep: calls.append(
                ("cleanup", seen_runtime, sleep)
            ),
        )

    expected = ["startup", ("capture", runtime, 11)]
    if failure_source == "next_index":
        expected.append(("next_index", 11))
    expected.append(("cleanup", runtime, True))
    assert calls == expected
