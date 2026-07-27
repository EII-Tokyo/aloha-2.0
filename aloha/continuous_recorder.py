from enum import Enum


class SessionOutcome(Enum):
    CONTINUE_NEXT_EPISODE = "continue_next_episode"
    EXIT_SAVE_AND_SLEEP = "exit_save_and_sleep"
    EXIT_DISCARD_AND_SLEEP = "exit_discard_and_sleep"
    EXIT_SAVE_WITHOUT_SLEEP = "exit_save_without_sleep"
    EXIT_FAILURE_AND_SLEEP = "exit_failure_and_sleep"

    @property
    def requires_sleep(self):
        return self is not SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP


class EpisodeFinalizer:
    def __init__(
        self,
        lock,
        stop_no_save,
        stop_and_save,
        skip_sleep,
        complete_save,
        logger=print,
    ):
        self._lock = lock
        self._stop_no_save = stop_no_save
        self._stop_and_save = stop_and_save
        self._skip_sleep = skip_sleep
        self._complete_save = complete_save
        self._logger = logger

    def finalize_validated(self, publish, discard):
        with self._lock:
            if self._stop_no_save.is_set():
                discard()
                return SessionOutcome.EXIT_DISCARD_AND_SLEEP

            if self._stop_and_save.is_set():
                try:
                    publish()
                except BaseException as exc:
                    self._logger(f"Episode publication failed: {exc!r}")
                    return SessionOutcome.EXIT_FAILURE_AND_SLEEP
                return (
                    SessionOutcome.EXIT_SAVE_WITHOUT_SLEEP
                    if self._skip_sleep.is_set()
                    else SessionOutcome.EXIT_SAVE_AND_SLEEP
                )

            try:
                publish()
                completed = self._complete_save()
            except BaseException as exc:
                self._logger(f"Episode finalization failed: {exc!r}")
                return SessionOutcome.EXIT_FAILURE_AND_SLEEP

            if not completed:
                self._logger("Episode finalization failed: complete_save returned False")
                return SessionOutcome.EXIT_FAILURE_AND_SLEEP

            return SessionOutcome.CONTINUE_NEXT_EPISODE


def run_continuous_session(
    create_runtime,
    capture_episode,
    next_index,
    initial_index,
    final_cleanup,
):
    runtime = create_runtime()
    index = initial_index
    outcome = SessionOutcome.EXIT_FAILURE_AND_SLEEP
    try:
        while True:
            outcome = capture_episode(runtime, index)
            if outcome is not SessionOutcome.CONTINUE_NEXT_EPISODE:
                return outcome
            index = next_index(index)
    finally:
        final_cleanup(runtime, outcome.requires_sleep)
