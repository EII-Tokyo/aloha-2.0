# Exclusive Foot-Pedal Input Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Exclusively grab the PCsensor foot-pedal event device for the recorder lifetime so pedal `b` events never reach the desktop, while failing closed through the existing no-save safe-stop path.

**Architecture:** `FootPedalListener` synchronously opens and `EVIOCGRAB`s the configured event device before starting its reader thread. Initial acquisition failure aborts recorder startup; runtime device failure invokes a source-labelled request on the existing safe-stop coordinator, leaving all robot cleanup on the main thread. The terminal keyboard and Unix trigger socket remain independent and unchanged.

**Tech Stack:** Python 3.10, Linux evdev `EVIOCGRAB`, `fcntl.ioctl`, threading, pytest, Docker device-free regression.

---

## File Map

- Modify `aloha/local_pedal.py`: own the event descriptor, synchronous exclusive grab, bounded release, and one-shot runtime failure reporting.
- Modify `aloha/safe_stop.py`: add a source-labelled generic no-save request while preserving terminal `s` retry semantics.
- Modify `aloha/command_coordinator.py`: serialize generic no-save requests with trigger phase decisions.
- Modify `scripts/record_episodes_copy.py`: route pedal runtime faults into the coordinator without touching robot APIs from the listener thread.
- Modify `tests/test_local_pedal.py`: specify acquisition, rollback, release, fatal runtime failure, and recorder wiring.
- Modify `tests/test_safe_stop.py`: specify source-labelled no-save behavior.
- Modify `tests/test_command_coordinator.py`: specify phase-aware pedal-failure shutdown.
- Reference `docs/superpowers/specs/2026-08-03-exclusive-foot-pedal-input-design.md` as the approved behavior contract.

Do not modify recording semantics, robot motion, episode serialization, camera code, the trigger socket protocol, udev rules, or systemd services.

## Test Environment

Machine 103 has no supported host pytest environment. Use the existing image
without `/dev`, privileged mode, NVIDIA, or host networking. Mount the feature
worktree read-only and disable caches:

```bash
docker run --rm \
  --name aloha-exclusive-pedal-tests \
  --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/exclusive-foot-pedal:/root/interbotix_ws/src/aloha:ro \
  -w /root/interbotix_ws/src/aloha \
  lyl472324464/robot:aloha-2.0 \
  bash -lc '
    source /root/interbotix_ws/install/setup.bash
    python3 -m pytest -q -p no:cacheprovider tests
  '
```

The currently running recorder must not be stopped or restarted during code
implementation. Real-device acceptance is a separate final task.

### Task 1: Acquire and release the pedal exclusively before startup

**Files:**

- Modify: `tests/test_local_pedal.py`
- Modify: `aloha/local_pedal.py`

- [ ] **Step 1: Replace retry-oriented listener tests with exclusive-acquisition tests**

Import the new exception:

```python
from aloha.local_pedal import (
    FootPedalEventDecoder,
    FootPedalListener,
    FootPedalUnavailable,
)
```

Add this helper after `wait_until`:

```python
def make_pipe_listener(read_fd, on_press, **overrides):
    options = {
        "open_device": lambda _path, _flags: read_fd,
        "close_device": lambda _fd: None,
        "grab_device": lambda _fd: None,
        "release_device": lambda _fd: None,
        "poll_interval": 0.01,
    }
    options.update(overrides)
    return FootPedalListener("/stable/pedal", on_press, **options)
```

Update existing pipe-based listener tests to use `make_pipe_listener` and
remove `retry_interval`. Delete these obsolete retry tests:

```text
test_listener_retries_missing_stable_path_without_replaying
test_listener_closes_and_reopens_after_end_of_device
```

Add deterministic acquisition tests:

```python
def test_listener_opens_and_grabs_synchronously_before_start_returns():
    calls = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda path, flags: calls.append(("open", path, flags)) or 17,
        grab_device=lambda fd: calls.append(("grab", fd)),
        release_device=lambda fd: calls.append(("release", fd)),
        close_device=lambda fd: calls.append(("close", fd)),
        wait_readable=lambda *_args: ([], [], []),
        poll_interval=0.01,
    )

    listener.start()
    try:
        assert calls[0][0] == "open"
        assert calls[1] == ("grab", 17)
    finally:
        listener.close()

    assert calls[-2:] == [("release", 17), ("close", 17)]


def test_listener_open_failure_is_fail_closed_before_thread_start():
    listener = FootPedalListener(
        "/missing/pedal",
        lambda: None,
        open_device=lambda _path, _flags: (_ for _ in ()).throw(
            FileNotFoundError("missing")
        ),
        grab_device=lambda _fd: pytest.fail("grab must not run"),
    )

    with pytest.raises(FootPedalUnavailable, match="/missing/pedal"):
        listener.start()

    assert listener._thread is None


def test_listener_grab_failure_closes_descriptor_and_fails_closed():
    closes = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda _path, _flags: 19,
        grab_device=lambda _fd: (_ for _ in ()).throw(
            PermissionError("busy")
        ),
        close_device=closes.append,
    )

    with pytest.raises(FootPedalUnavailable, match="exclusive"):
        listener.start()

    assert closes == [19]
    assert listener._thread is None


def test_listener_close_releases_once_and_is_idempotent():
    calls = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda _path, _flags: 23,
        grab_device=lambda _fd: None,
        release_device=lambda fd: calls.append(("release", fd)),
        close_device=lambda fd: calls.append(("close", fd)),
        wait_readable=lambda *_args: ([], [], []),
        poll_interval=0.01,
    )

    listener.start()
    listener.close()
    listener.close()

    assert calls == [("release", 23), ("close", 23)]


def test_listener_close_still_closes_when_explicit_release_fails():
    closes = []
    logs = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda _path, _flags: 29,
        grab_device=lambda _fd: None,
        release_device=lambda _fd: (_ for _ in ()).throw(
            OSError("release failed")
        ),
        close_device=closes.append,
        wait_readable=lambda *_args: ([], [], []),
        poll_interval=0.01,
        logger=logs.append,
    )

    listener.start()
    listener.close()

    assert closes == [29]
    assert any("release failed" in message for message in logs)
```

- [ ] **Step 2: Run the focused acquisition tests and verify RED**

Run the device-free command narrowed to:

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py \
  -k 'opens_and_grabs or open_failure or grab_failure or releases_once'
```

Expected: collection/import fails because `FootPedalUnavailable` and the grab
dependencies do not exist, or the new assertions fail against asynchronous
retry behavior.

- [ ] **Step 3: Implement synchronous `EVIOCGRAB` ownership**

In `aloha/local_pedal.py`, add:

```python
import fcntl


EVIOCGRAB = 0x40044590


class FootPedalUnavailable(RuntimeError):
    """The configured pedal cannot be exclusively owned by the recorder."""


def grab_input_device(descriptor: int) -> None:
    fcntl.ioctl(descriptor, EVIOCGRAB, 1)


def release_input_device(descriptor: int) -> None:
    fcntl.ioctl(descriptor, EVIOCGRAB, 0)
```

Change `FootPedalListener.__init__` to accept:

```python
grab_device: Callable[[int], None] = grab_input_device,
release_device: Callable[[int], None] = release_input_device,
on_failure: Callable[[BaseException], None] | None = None,
```

Remove `retry_interval`, and initialize:

```python
self._grab_device = grab_device
self._release_device = release_device
self._on_failure = on_failure or (lambda _error: None)
self._descriptor: Optional[int] = None
self._state_lock = threading.Lock()
self._failure_reported = False
```

Replace `start`, `close`, and `_run` with synchronous acquisition and
descriptor ownership:

```python
def start(self) -> "FootPedalListener":
    with self._state_lock:
        if self._thread is not None and self._thread.is_alive():
            return self
        descriptor = None
        try:
            descriptor = self._open_device(
                str(self.path),
                os.O_RDONLY | os.O_NONBLOCK,
            )
            self._grab_device(descriptor)
        except OSError as exc:
            if descriptor is not None:
                try:
                    self._close_device(descriptor)
                except OSError:
                    pass
            raise FootPedalUnavailable(
                f"exclusive foot pedal unavailable: {self.path}: {exc}"
            ) from exc

        self._descriptor = descriptor
        self._failure_reported = False
        self._stop.clear()
        self._logger(
            f"[foot-pedal] exclusive device acquired: {self.path}"
        )
        self._thread = threading.Thread(
            target=self._run,
            args=(descriptor,),
            name="aloha-local-foot-pedal",
            daemon=True,
        )
        self._thread.start()
    return self

def close(self) -> None:
    self._stop.set()
    thread = self._thread
    self._thread = None
    if thread is not None:
        thread.join(timeout=max(1.0, self._poll_interval * 2))

    with self._state_lock:
        descriptor = self._descriptor
        self._descriptor = None
    if descriptor is None:
        return
    try:
        self._release_device(descriptor)
        self._logger(
            f"[foot-pedal] exclusive device released: {self.path}"
        )
    except OSError as exc:
        self._logger(f"[foot-pedal] exclusive release failed: {exc}")
    finally:
        try:
            self._close_device(descriptor)
        except OSError as exc:
            self._logger(f"[foot-pedal] device close failed: {exc}")

def _run(self, descriptor: int) -> None:
    try:
        self._read_open_device(descriptor)
    except (OSError, ValueError) as exc:
        if not self._stop.is_set():
            self._report_failure(exc)
```

Keep `_read_open_device` and decoding behavior otherwise unchanged for Task 1.

- [ ] **Step 4: Run all local-pedal tests and verify GREEN**

Run:

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py
```

Expected: all tests pass with no real ioctl or device access.

- [ ] **Step 5: Commit exclusive acquisition**

```bash
git add aloha/local_pedal.py tests/test_local_pedal.py
git commit -m "feat: exclusively grab local foot pedal"
```

### Task 2: Fail closed on runtime pedal loss

**Files:**

- Modify: `tests/test_local_pedal.py`
- Modify: `aloha/local_pedal.py`

- [ ] **Step 1: Write one-shot runtime failure tests**

Append:

```python
def test_listener_runtime_eof_reports_failure_once_without_reopening():
    failures = []
    opens = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda path, _flags: opens.append(path) or 31,
        grab_device=lambda _fd: None,
        release_device=lambda _fd: None,
        close_device=lambda _fd: None,
        read_device=lambda _fd, _size: b"",
        wait_readable=lambda read, _write, _errors, _timeout: (read, [], []),
        on_failure=failures.append,
        poll_interval=0.01,
    )

    listener.start()
    try:
        wait_until(lambda: len(failures) == 1)
        time.sleep(0.03)
    finally:
        listener.close()

    assert len(failures) == 1
    assert "ended" in str(failures[0]).lower()
    assert opens == ["/stable/pedal"]


def test_listener_runtime_read_error_reports_failure_once():
    failures = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda _path, _flags: 37,
        grab_device=lambda _fd: None,
        release_device=lambda _fd: None,
        close_device=lambda _fd: None,
        read_device=lambda _fd, _size: (_ for _ in ()).throw(
            OSError("disconnected")
        ),
        wait_readable=lambda read, _write, _errors, _timeout: (read, [], []),
        on_failure=failures.append,
        poll_interval=0.01,
    )

    listener.start()
    try:
        wait_until(lambda: len(failures) == 1)
    finally:
        listener.close()

    assert len(failures) == 1
    assert "disconnected" in str(failures[0])


def test_listener_runtime_wait_error_reports_failure_once():
    failures = []
    listener = FootPedalListener(
        "/stable/pedal",
        lambda: None,
        open_device=lambda _path, _flags: 41,
        grab_device=lambda _fd: None,
        release_device=lambda _fd: None,
        close_device=lambda _fd: None,
        wait_readable=lambda *_args: (_ for _ in ()).throw(
            OSError("poll failed")
        ),
        on_failure=failures.append,
        poll_interval=0.01,
    )

    listener.start()
    try:
        wait_until(lambda: len(failures) == 1)
    finally:
        listener.close()

    assert len(failures) == 1
    assert "poll failed" in str(failures[0])
```

- [ ] **Step 2: Run runtime-failure tests and verify RED**

Run:

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py \
  -k 'runtime_eof or runtime_read_error'
```

Expected: EOF silently returns or failure reporting is absent.

- [ ] **Step 3: Implement terminal runtime failure reporting**

Change EOF handling in `_read_open_device`:

```python
data = self._read_device(descriptor, INPUT_EVENT_STRUCT.size * 64)
if not data:
    raise OSError("foot pedal event stream ended")
```

Add:

```python
def _report_failure(self, error: BaseException) -> None:
    with self._state_lock:
        if self._failure_reported:
            return
        self._failure_reported = True
    self._logger(
        "[foot-pedal] runtime device failure; requesting "
        f"no-save safe stop: {error}"
    )
    self._on_failure(error)
```

Do not reopen the device after `_run` returns.

- [ ] **Step 4: Run local-pedal tests and verify GREEN**

Run:

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py
```

Expected: all decoder, acquisition, release, callback, and trigger-controller
tests pass.

- [ ] **Step 5: Commit runtime fail-closed behavior**

```bash
git add aloha/local_pedal.py tests/test_local_pedal.py
git commit -m "fix: fail closed when foot pedal disconnects"
```

### Task 3: Route pedal failure through authoritative safe stop

**Files:**

- Modify: `tests/test_safe_stop.py`
- Modify: `tests/test_command_coordinator.py`
- Modify: `tests/test_local_pedal.py`
- Modify: `aloha/safe_stop.py`
- Modify: `aloha/command_coordinator.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Specify source-labelled no-save coordination**

Add to `tests/test_safe_stop.py`:

```python
def test_named_no_save_request_wakes_main_and_logs_source():
    controller, stop_no_save, stop_and_save, skip_sleep, interrupts, logs = (
        make_controller()
    )
    stop_and_save.set()
    skip_sleep.set()

    controller.request_no_save(source="foot-pedal-failure")

    assert stop_no_save.is_set()
    assert not stop_and_save.is_set()
    assert not skip_sleep.is_set()
    assert interrupts == ["interrupt"]
    assert any("foot-pedal-failure" in message for message in logs)


def test_named_no_save_does_not_turn_unsafe_hold_into_retry():
    controller, stop_no_save, *_rest = make_controller()
    controller.enter_unsafe_hold()

    controller.request_no_save(source="foot-pedal-failure")

    assert not stop_no_save.is_set()
    assert not controller.wait_for_safety_retry(timeout=0.0)
```

Add to `tests/test_command_coordinator.py`:

```python
def test_named_no_save_uses_phase_aware_main_thread_wakeup():
    events, trigger, _, coordinator, interrupts = make_coordinator()
    assert coordinator.handle_b() is TriggerResult.STARTED

    coordinator.request_no_save(source="foot-pedal-failure")

    assert events.stop_no_save.is_set()
    assert interrupts == ["interrupt"]


def test_named_no_save_is_deferred_during_return_motion():
    events, trigger, _, coordinator, interrupts = make_coordinator()
    assert coordinator.handle_b() is TriggerResult.STARTED
    assert trigger.mark_sample_recorded() is True
    assert coordinator.handle_b() is TriggerResult.STOPPED
    assert trigger.phase is RecordingPhase.RETURNING_TO_SAVE

    coordinator.request_no_save(source="foot-pedal-failure")

    assert events.stop_no_save.is_set()
    assert interrupts == []
```

Extend the source wiring test in `tests/test_local_pedal.py`:

```python
assert "def _handle_pedal_failure(" in source
assert "on_failure=_handle_pedal_failure" in source
assert 'coordinator.request_no_save(source="foot-pedal-failure")' in source
assert "run_keyboard_listener(" in source
```

- [ ] **Step 2: Run coordination tests and verify RED**

Run:

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_safe_stop.py \
  tests/test_command_coordinator.py \
  tests/test_local_pedal.py
```

Expected: failures because generic `request_no_save`, coordinator routing, and
recorder failure wiring do not exist.

- [ ] **Step 3: Add generic safe-stop request without changing `s` semantics**

In `SafeStopController`, extract the common locked mutation:

```python
def request_no_save(
    self,
    *,
    source: str,
    wake_main: bool = True,
) -> None:
    with self._lock:
        if self._unsafe_hold:
            self._logger(
                f"\n[{source}] 当前为 UNSAFE_HOLD；"
                "保持安全恢复流程，不接受新的停止请求。"
            )
            return
        self._request_no_save_locked(source, wake_main=wake_main)

def _request_no_save_locked(self, source: str, *, wake_main: bool) -> None:
    if self._cleanup_started:
        self._logger(
            f"\n[{source}] 已进入机器人清理阶段，忽略重复请求。"
        )
        return
    if self._s_interrupt_sent:
        self._logger(f"\n[{source}] 安全停止已在进行，忽略重复请求。")
        return
    self._s_interrupt_sent = True
    self._skip_sleep.clear()
    self._stop_and_save.clear()
    self._stop_no_save.set()
    self._logger(
        f"\n[{source}] 请求安全停止：不保存数据，随后回到 sleep 位并退出..."
    )
    if wake_main:
        self._interrupt_main()
```

Keep `request_from_s` special in `UNSAFE_HOLD`, then delegate its normal path:

```python
def request_from_s(self, *, wake_main: bool = True) -> None:
    with self._lock:
        if self._unsafe_hold:
            self._safety_retry.set()
            self._logger(
                "\n[s] UNSAFE_HOLD 显式重试已请求；仅重新检查并回收"
                "已有新鲜反馈的机械臂。"
            )
            return
        self._request_no_save_locked("s", wake_main=wake_main)
```

- [ ] **Step 4: Add coordinator routing and recorder callback**

In `RecorderCommandCoordinator`, add:

```python
def request_no_save(self, *, source: str) -> None:
    with self._lock:
        defer_wakeup = should_defer_s_wakeup(self._trigger.phase)
        self._safe_stop.request_no_save(
            source=source,
            wake_main=not defer_wakeup,
        )
```

Keep `request_no_save_from_s` unchanged so `s` retains its explicit
`UNSAFE_HOLD` retry behavior.

In `scripts/record_episodes_copy.py`, add near the other trigger handlers:

```python
def _handle_pedal_failure(error: BaseException) -> None:
    print(
        "\n[foot-pedal] runtime device failure; "
        f"requesting no-save safe stop: {error}"
    )
    coordinator = _COMMAND_COORDINATOR
    if coordinator is None:
        _SAFE_STOP_CONTROLLER.request_no_save(
            source="foot-pedal-failure",
        )
        return
    coordinator.request_no_save(source="foot-pedal-failure")
```

Pass it into the listener:

```python
FootPedalListener(
    args.get("pedal_device", DEFAULT_PEDAL_PATH),
    lambda: _handle_b_trigger("foot-pedal"),
    debounce_seconds=pedal_debounce_seconds,
    on_failure=_handle_pedal_failure,
)
```

- [ ] **Step 5: Run focused integration tests and verify GREEN**

Run:

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_safe_stop.py \
  tests/test_command_coordinator.py \
  tests/test_local_pedal.py
```

Expected: all focused tests pass.

- [ ] **Step 6: Commit safe-stop integration**

```bash
git add \
  aloha/safe_stop.py \
  aloha/command_coordinator.py \
  scripts/record_episodes_copy.py \
  tests/test_safe_stop.py \
  tests/test_command_coordinator.py \
  tests/test_local_pedal.py
git commit -m "fix: safely stop recorder on pedal failure"
```

### Task 4: Verify regression, scope, and deferred deployment

**Files:**

- Verify all modified files above.

- [ ] **Step 1: Run syntax and destructive-scope checks**

Run:

```bash
python3 -m py_compile \
  aloha/local_pedal.py \
  aloha/safe_stop.py \
  aloha/command_coordinator.py \
  scripts/record_episodes_copy.py
git diff --check b19bb81..HEAD
```

Use `PYTHONPYCACHEPREFIX` pointing to a temporary directory if stale
root-owned caches prevent host compilation.

Expected: both commands exit zero.

- [ ] **Step 2: Run focused device-free tests**

Run the Test Environment command narrowed to:

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_local_pedal.py \
  tests/test_safe_stop.py \
  tests/test_command_coordinator.py
```

Expected: zero failures.

- [ ] **Step 3: Run the complete formal device-free suite**

Run the full Test Environment command:

```bash
python3 -m pytest -q -p no:cacheprovider tests
```

Expected: zero failures. Existing unrelated NumPy deprecation warnings are
acceptable. Do not run bare repository-root pytest because it collects manual
scripts with hard-coded data paths.

- [ ] **Step 4: Inspect exact scope**

Run:

```bash
git status --short --branch
git diff --name-status b19bb81..HEAD
git log -6 --oneline
docker exec aloha2-collect pgrep -af \
  'python3 .*[r]ecord_episodes_copy.py'
```

Expected: worktree clean; only the four production files and three focused
test files changed since the design; the currently running recorder PID is
still alive and has not been restarted.

- [ ] **Step 5: Integrate without restarting the active recorder**

Merge the verified feature branch into `hxz`, rerun the formal device-free
suite on the merged result, then remove the implementation worktree and
feature branch. Do not stop the active recorder, reload udev, or restart
Docker/ROS.

- [ ] **Step 6: Perform separately authorized real-device acceptance later**

After the current collection session has ended safely and the operator has
confirmed restart authorization:

1. Start a fresh recorder with `./scripts/collect.sh`.
2. Require the exclusive-acquisition log before robot runtime preparation.
3. Focus an unrelated desktop text field and press the pedal once; confirm no
   `b` appears.
4. Confirm recorder state changes exactly once.
5. Confirm manual keyboard `b` still works.
6. Stop through the normal safe path and verify the event-device grab is
   released.

Do not perform this step during an active episode or without explicit robot
safety confirmation.
