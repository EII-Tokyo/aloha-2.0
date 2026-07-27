"""Two-phase, main-thread-safe shutdown coordination for the recorder."""

from __future__ import annotations

import os
import signal
import threading
from typing import Callable

from aloha.record_trigger import RecordingPhase


def should_defer_s_wakeup(phase: RecordingPhase) -> bool:
    """Keep SIGINT out of robot return phases that own a motion thread."""
    return phase in {
        RecordingPhase.RETURNING_TO_RETRY,
        RecordingPhase.RETURNING_TO_SAVE,
    }


def send_sigint_to_process() -> None:
    """Wake the main thread with a real signal, including during blocking waits."""
    os.kill(os.getpid(), signal.SIGINT)


class SafeStopController:
    """Request graceful no-save shutdown and escalate blocked main threads."""

    def __init__(
        self,
        stop_no_save: threading.Event,
        stop_and_save: threading.Event,
        skip_sleep: threading.Event,
        *,
        lock: threading.RLock | None = None,
        interrupt_main: Callable[[], None] = send_sigint_to_process,
        logger: Callable[[str], None] = print,
    ) -> None:
        self._stop_no_save = stop_no_save
        self._stop_and_save = stop_and_save
        self._skip_sleep = skip_sleep
        self._interrupt_main = interrupt_main
        self._logger = logger
        self._lock = lock or threading.RLock()
        self._s_interrupt_sent = False
        self._cleanup_started = False

    def handle_sigint(self) -> None:
        with self._lock:
            if self._stop_no_save.is_set():
                self._logger(
                    "\n[Ctrl+C] 第二次中断：强制退出阻塞并进入 sleep 清理..."
                )
                raise KeyboardInterrupt
            self._skip_sleep.clear()
            self._stop_and_save.clear()
            self._stop_no_save.set()
            self._logger(
                "\n[Ctrl+C] 请求安全停止：不保存数据，随后回到 sleep 位..."
            )

    def request_from_s(self, *, wake_main: bool = True) -> None:
        """Request authoritative no-save shutdown.

        ``wake_main=False`` is used while the robot is already returning. That
        motion loop will observe the stop event itself, avoiding a SIGINT that
        could unwind while its background move thread is active.
        """
        with self._lock:
            if self._cleanup_started:
                self._logger(
                    "\n[s] 已进入机器人清理阶段，忽略请求以免中断 sleep。"
                )
                return
            if self._s_interrupt_sent:
                self._logger("\n[s] 安全停止已在进行，忽略重复请求。")
                return
            self._s_interrupt_sent = True
            self._skip_sleep.clear()
            self._stop_and_save.clear()
            self._stop_no_save.set()
            self._logger(
                "\n[s] 请求安全停止：不保存数据，随后回到 sleep 位并退出..."
            )
            if wake_main:
                self._interrupt_main()

    def request_save(self, *, skip_sleep: bool, source: str) -> bool:
        """Request a save unless no-save shutdown or cleanup already owns the run."""
        with self._lock:
            if self._stop_no_save.is_set() or self._cleanup_started:
                self._logger(
                    f"\n[{source}] 安全停止或清理已开始，忽略保存请求。"
                )
                return False
            self._stop_and_save.set()
            if skip_sleep:
                self._skip_sleep.set()
            else:
                self._skip_sleep.clear()
            return True

    def force_no_save(self, reason: str) -> None:
        """Make cleanup failure authoritative without interrupting cleanup."""
        with self._lock:
            self._skip_sleep.clear()
            self._stop_and_save.clear()
            self._stop_no_save.set()
            self._logger(f"\n[cleanup] 强制不保存：{reason}")

    def begin_cleanup(self) -> None:
        """Prevent terminal `s` from interrupting robot sleep cleanup."""
        with self._lock:
            self._cleanup_started = True
            if self._stop_no_save.is_set():
                self._skip_sleep.clear()
