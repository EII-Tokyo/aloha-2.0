import threading
import time

import pytest

from aloha.async_save_worker import SaveJob, SaveWorker


def test_submit_returns_while_job_is_still_running():
    started = threading.Event()
    release = threading.Event()
    caller_thread = threading.get_ident()
    worker_threads = []

    def run_job():
        worker_threads.append(threading.get_ident())
        started.set()
        assert release.wait(timeout=1.0)

    worker = SaveWorker()
    try:
        worker.submit(SaveJob("episode_1", run_job))

        assert started.wait(timeout=1.0)
        assert worker.is_busy
        assert worker_threads == [worker.thread_ident]
        assert worker_threads[0] != caller_thread
    finally:
        release.set()
        worker.shutdown()


def test_capacity_includes_running_job_and_prevents_unbounded_backlog():
    release = threading.Event()
    worker = SaveWorker(capacity=1)
    try:
        worker.submit(
            SaveJob("episode_1", lambda: release.wait(timeout=1.0))
        )

        with pytest.raises(TimeoutError, match="save worker capacity"):
            worker.submit(
                SaveJob("episode_2", lambda: None),
                timeout=0.02,
            )
    finally:
        release.set()
        worker.shutdown()


def test_job_failure_is_latched_and_rejects_later_submissions():
    failed = threading.Event()

    def fail():
        failed.set()
        raise RuntimeError("encoder failed")

    worker = SaveWorker()
    worker.submit(SaveJob("episode_3", fail))
    assert failed.wait(timeout=1.0)

    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.drain()
    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.submit(SaveJob("episode_4", lambda: None))
    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.shutdown()


def test_shutdown_can_preserve_an_already_active_failure():
    failed = threading.Event()

    def fail():
        failed.set()
        raise RuntimeError("encoder failed")

    worker = SaveWorker()
    worker.submit(SaveJob("episode_4", fail))
    assert failed.wait(timeout=1.0)

    try:
        worker.shutdown(raise_failure=False)
    finally:
        if worker.is_alive:
            try:
                worker.shutdown()
            except RuntimeError:
                pass

    assert not worker.is_alive


def test_shutdown_waits_for_accepted_job_and_closes_worker():
    finished = threading.Event()
    worker = SaveWorker()
    worker.submit(
        SaveJob(
            "episode_5",
            lambda: (time.sleep(0.03), finished.set()),
        )
    )

    worker.shutdown()

    assert finished.is_set()
    assert not worker.is_alive
    with pytest.raises(RuntimeError, match="shut down"):
        worker.submit(SaveJob("episode_6", lambda: None))
