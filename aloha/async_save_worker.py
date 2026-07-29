"""Bounded background execution for accepted episode save jobs."""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass
from typing import Callable


@dataclass(frozen=True)
class SaveJob:
    """One accepted episode whose ownership transfers to the save worker."""

    name: str
    run: Callable[[], None]


class SaveWorker:
    """Run accepted save jobs off the robot control thread with bounded memory."""

    def __init__(self, *, capacity: int = 1) -> None:
        if capacity < 1:
            raise ValueError("capacity must be at least one")
        self._capacity = threading.BoundedSemaphore(capacity)
        self._queue: queue.Queue[SaveJob | None] = queue.Queue()
        self._condition = threading.Condition()
        self._pending = 0
        self._closed = False
        self._failure: tuple[str, BaseException] | None = None
        self._thread = threading.Thread(
            target=self._run,
            name="aloha-episode-save-worker",
            daemon=False,
        )
        self._thread.start()

    @property
    def thread_ident(self) -> int | None:
        return self._thread.ident

    @property
    def is_alive(self) -> bool:
        return self._thread.is_alive()

    @property
    def is_busy(self) -> bool:
        with self._condition:
            return self._pending > 0

    @property
    def failed(self) -> bool:
        with self._condition:
            return self._failure is not None

    def _failure_error(self) -> RuntimeError | None:
        with self._condition:
            failure = self._failure
        if failure is None:
            return None
        job_name, error = failure
        return RuntimeError(
            f"background save failed for {job_name}: {error}"
        )

    def raise_if_failed(self) -> None:
        error = self._failure_error()
        if error is not None:
            raise error

    def submit(self, job: SaveJob, *, timeout: float | None = None) -> None:
        if not isinstance(job, SaveJob):
            raise TypeError("job must be a SaveJob")
        self.raise_if_failed()
        with self._condition:
            if self._closed:
                raise RuntimeError("save worker has been shut down")

        if timeout is None:
            acquired = self._capacity.acquire()
        else:
            acquired = self._capacity.acquire(
                timeout=max(0.0, float(timeout))
            )
        if not acquired:
            raise TimeoutError("save worker capacity is still occupied")

        try:
            self.raise_if_failed()
            with self._condition:
                if self._closed:
                    raise RuntimeError("save worker has been shut down")
                self._pending += 1
            self._queue.put_nowait(job)
        except BaseException:
            self._capacity.release()
            raise

    def _run(self) -> None:
        while True:
            job = self._queue.get()
            try:
                if job is None:
                    return
                try:
                    job.run()
                except BaseException as exc:
                    with self._condition:
                        if self._failure is None:
                            self._failure = (job.name, exc)
            finally:
                if job is not None:
                    with self._condition:
                        self._pending -= 1
                        self._condition.notify_all()
                    self._capacity.release()
                self._queue.task_done()

    def drain(self, *, timeout: float | None = None) -> None:
        deadline = None if timeout is None else time.monotonic() + timeout
        with self._condition:
            while self._pending:
                remaining = (
                    None if deadline is None else deadline - time.monotonic()
                )
                if remaining is not None and remaining <= 0:
                    raise TimeoutError("timed out draining save worker")
                self._condition.wait(timeout=remaining)
        self.raise_if_failed()

    def shutdown(
        self,
        *,
        timeout: float | None = None,
        raise_failure: bool = True,
    ) -> None:
        with self._condition:
            already_closed = self._closed
            if not already_closed:
                self._closed = True
        if already_closed:
            if raise_failure:
                self.raise_if_failed()
            return

        drain_error: BaseException | None = None
        try:
            self.drain(timeout=timeout)
        except BaseException as exc:
            drain_error = exc
        finally:
            self._queue.put(None)
            self._thread.join(timeout=timeout)

        if self._thread.is_alive():
            raise TimeoutError("save worker did not shut down")
        if drain_error is not None and raise_failure:
            raise drain_error
