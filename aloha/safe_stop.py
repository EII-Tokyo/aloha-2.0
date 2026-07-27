"""Two-phase, main-thread-safe shutdown coordination for the recorder."""

from __future__ import annotations

import os
import signal
import threading
from typing import Callable


def send_sigint_to_process() -> None:
    """Wake the main thread with a real signal, including during blocking waits."""
    os.kill(os.getpid(), signal.SIGINT)


class SafeStopController:
    """Request graceful no-save shutdown and escalate blocked main threads."""

    def __init__(
        self,
        stop_no_save: threading.Event,
        skip_sleep: threading.Event,
        *,
        interrupt_main: Callable[[], None] = send_sigint_to_process,
        logger: Callable[[str], None] = print,
    ) -> None:
        self._stop_no_save = stop_no_save
        self._skip_sleep = skip_sleep
        self._interrupt_main = interrupt_main
        self._logger = logger
        self._lock = threading.Lock()

    def handle_sigint(self) -> None:
        with self._lock:
            if self._stop_no_save.is_set():
                self._logger(
                    "\n[Ctrl+C] 第二次中断：强制退出阻塞并进入 sleep 清理..."
                )
                raise KeyboardInterrupt
            self._skip_sleep.clear()
            self._stop_no_save.set()
            self._logger(
                "\n[Ctrl+C] 请求安全停止：不保存数据，随后回到 sleep 位..."
            )

    def request_from_s(self) -> None:
        with self._lock:
            self._skip_sleep.clear()
            self._stop_no_save.set()
            self._logger(
                "\n[s] 请求安全停止：不保存数据，随后回到 sleep 位并退出..."
            )
        self._interrupt_main()
