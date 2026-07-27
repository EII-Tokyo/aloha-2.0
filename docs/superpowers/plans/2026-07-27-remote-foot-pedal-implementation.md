# Remote Foot Pedal Relay Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reliably forward a physical `KEY_B` press from machine 101 to the already-running ALOHA recorder on machine 103 so the first press starts an episode and the second press ends and saves it.

**Architecture:** Machine 101 reads one enrolled evdev device, filters and debounces `KEY_B`, and writes newline-framed commands to a supervised persistent SSH process. On machine 103, the fixed SSH command enters `aloha2-collect`; a local client forwards commands to a mode-0600 Unix socket owned by `record_episodes_copy.py`, whose local and remote inputs share one locked state controller.

**Tech Stack:** Python 3, standard-library Unix sockets/threading/subprocess, python-evdev, OpenSSH, Docker, systemd, udev, python3 -m pytest 6.2.5 in `aloha2-collect`.

---

## File map

- Create `aloha/remote_trigger.py`: bounded line protocol plus Unix socket server/client.
- Create `aloha/record_trigger.py`: thread-safe `b` state transitions independent of ROS.
- Modify `scripts/record_episodes_copy.py`: route TTY and socket commands through one controller.
- Create `scripts/send_record_trigger.py`: fixed container-side stdin-to-socket client.
- Create `aloha/foot_pedal_relay.py`: evdev filtering, debounce, and non-buffering SSH supervision.
- Create `scripts/foot_pedal_relay.py`: machine-101 CLI and bounded device enrollment.
- Create `deploy/foot_pedal/aloha-foot-pedal.service`: systemd service template.
- Create `deploy/foot_pedal/99-aloha-foot-pedal.rules`: scoped device permission rule.
- Create `scripts/install_foot_pedal_relay.sh`: idempotent 101 installer with dry-run.
- Create `tests/test_remote_trigger.py`: protocol and socket lifecycle tests.
- Create `tests/test_record_trigger.py`: recording-state tests, including concurrency.
- Create `tests/test_foot_pedal_relay.py`: filtering, debounce, disconnect, and backoff tests.
- Create `tests/test_remote_pedal_artifacts.py`: static checks for service/rule/installer.
- Modify `.gitignore`: ignore runtime socket and enrolled device environment.
- Modify `README.md`: operating, diagnostics, and recovery instructions.

### Task 1: Unix socket trigger protocol

**Files:**
- Create: `tests/test_remote_trigger.py`
- Create: `aloha/remote_trigger.py`

- [ ] **Step 1: Write failing framing and lifecycle tests**

```python
def test_decode_lines_rejects_oversized_and_accepts_b():
    parser = CommandParser(max_bytes=8)
    assert parser.feed(b"b\n") == ["b"]
    with pytest.raises(ProtocolError):
        parser.feed(b"123456789")


def test_socket_server_delivers_b_and_removes_socket(tmp_path):
    received = []
    path = tmp_path / "trigger.sock"
    with TriggerSocketServer(path, received.append):
        send_command(path, "b")
        wait_until(lambda: received == ["b"])
    assert not path.exists()
```

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_remote_trigger.py'
```

Expected: collection fails because `aloha.remote_trigger` does not exist.

- [ ] **Step 3: Implement the bounded protocol and socket lifecycle**

```python
class CommandParser:
    def __init__(self, max_bytes: int = 16):
        self._buffer = bytearray()
        self._max_bytes = max_bytes

    def feed(self, data: bytes) -> list[str]:
        self._buffer.extend(data)
        if len(self._buffer) > self._max_bytes:
            raise ProtocolError("command frame too large")
        commands = []
        while b"\n" in self._buffer:
            raw, _, rest = self._buffer.partition(b"\n")
            self._buffer[:] = rest
            command = raw.decode("ascii", errors="strict").strip().lower()
            if command != "b":
                raise ProtocolError("unsupported command")
            commands.append(command)
        return commands
```

`TriggerSocketServer` must bind atomically, chmod the socket to `0o600`, reject
a live pre-existing socket, recover a stale socket, accept bounded clients on a
daemon thread, and unlink only its own socket on `close()`. `send_command()` must
connect with a timeout and raise `TriggerUnavailable` without retrying.

- [ ] **Step 4: Run tests and verify GREEN**

Run the Task 1 command again.

Expected: all `tests/test_remote_trigger.py` tests pass and the temporary socket
is removed.

- [ ] **Step 5: Commit**

```bash
git add aloha/remote_trigger.py tests/test_remote_trigger.py
git commit -m "feat: add local recording trigger protocol"
```

### Task 2: Shared recording trigger state controller

**Files:**
- Create: `tests/test_record_trigger.py`
- Create: `aloha/record_trigger.py`
- Modify: `scripts/record_episodes_copy.py:452-501`
- Modify: `scripts/record_episodes_copy.py:1588-1655`

- [ ] **Step 1: Write failing state and concurrency tests**

```python
def test_two_b_presses_start_then_stop():
    events = RecordingEvents.create()
    controller = RecordingTriggerController(events, start_trigger="b")
    assert controller.handle_b() is TriggerResult.STARTED
    assert events.recording_started.is_set()
    assert controller.handle_b() is TriggerResult.STOPPED
    assert events.return_to_start.is_set()
    assert events.stop_and_save.is_set()
    assert events.skip_sleep.is_set()


def test_concurrent_second_press_stops_once():
    events = RecordingEvents.create()
    controller = RecordingTriggerController(events, start_trigger="b")
    controller.handle_b()
    results = run_concurrently(controller.handle_b, count=8)
    assert results.count(TriggerResult.STOPPED) == 1
    assert results.count(TriggerResult.IGNORED) == 7
```

Also test that pre-recording `b` is ignored in `gripper` mode and that commands
after the stop transition remain ignored.

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_record_trigger.py'
```

Expected: collection fails because `aloha.record_trigger` does not exist.

- [ ] **Step 3: Implement the locked controller**

```python
class RecordingTriggerController:
    def handle_b(self) -> TriggerResult:
        with self._lock:
            if self._stopped:
                return TriggerResult.IGNORED
            if not self._events.recording_started.is_set():
                if self._start_trigger != "b":
                    return TriggerResult.WRONG_START_MODE
                self._events.recording_started.set()
                return TriggerResult.STARTED
            self._events.return_to_start.set()
            self._events.stop_and_save.set()
            self._events.skip_sleep.set()
            self._stopped = True
            return TriggerResult.STOPPED
```

Create one controller in `main()`. Replace the current inline `b` branch in
`_keyboard_listener()` with a call to the controller and preserve the existing
Chinese status messages. Start a `TriggerSocketServer` whose callback invokes
the same handler. Close it in `finally`, without changing `m`, `s`, `r`, or
Ctrl+C handling.

- [ ] **Step 4: Run focused and existing offline tests**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && \
   python3 -m pytest -q tests/test_record_trigger.py && \
   python3 scripts/test_record_jpeg_pipeline.py'
```

Expected: all tests pass; no ROS node is initialized.

- [ ] **Step 5: Commit**

```bash
git add aloha/record_trigger.py scripts/record_episodes_copy.py \
  tests/test_record_trigger.py
git commit -m "feat: share local and remote recording triggers"
```

### Task 3: Machine-101 pedal relay

**Files:**
- Create: `tests/test_foot_pedal_relay.py`
- Create: `aloha/foot_pedal_relay.py`
- Create: `scripts/foot_pedal_relay.py`
- Create: `scripts/send_record_trigger.py`

- [ ] **Step 1: Write failing event-filter and transport tests**

```python
def test_filter_accepts_only_debounced_key_b_press():
    relay = PedalEventFilter(debounce_seconds=0.4)
    assert relay.accept(key_event("KEY_B", 1), now=1.0)
    assert not relay.accept(key_event("KEY_B", 0), now=1.1)
    assert not relay.accept(key_event("KEY_B", 2), now=1.2)
    assert not relay.accept(key_event("KEY_B", 1), now=1.3)
    assert relay.accept(key_event("KEY_B", 1), now=1.5)


def test_disconnected_transport_drops_instead_of_replaying():
    transport = FakeTransport(connected=False)
    relay = PedalRelay(transport)
    assert relay.forward_press() is ForwardResult.DROPPED
    transport.connected = True
    relay.on_transport_ready()
    assert transport.writes == []
```

Test that the supervisor uses bounded backoff and that subprocess arguments are
a fixed list rather than a shell string.

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_foot_pedal_relay.py'
```

Expected: collection fails because `aloha.foot_pedal_relay` does not exist.

- [ ] **Step 3: Implement filter, supervisor, sender, and enrollment CLI**

```python
def is_pedal_press(event, now: float, state: DebounceState) -> bool:
    if event.type != ecodes.EV_KEY:
        return False
    if event.code != ecodes.KEY_B or event.value != 1:
        return False
    if now - state.last_press < state.interval:
        return False
    state.last_press = now
    return True
```

The relay opens exactly the configured stable device path. The supervisor runs:

```python
[
    "ssh", "-T", "-o", "BatchMode=yes",
    "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",
    "aloha",
    "docker", "exec", "-i", "aloha2-collect",
    "python3", "/root/interbotix_ws/src/aloha/scripts/send_record_trigger.py",
    "--stream",
]
```

`send_record_trigger.py --stream` reads bounded newline commands from stdin and
calls `send_command()` once per current line. It prints one status line per
command and never retries or queues. The enrollment CLI enumerates keyboard
devices under `/dev/input/by-path`, waits for one `KEY_B` press for at most 30
seconds, requires one unique source, and writes the stable path only when
explicitly given `--output`.

- [ ] **Step 4: Run focused tests and CLI syntax checks**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q \
   tests/test_foot_pedal_relay.py tests/test_remote_trigger.py'
python3 -m py_compile aloha/foot_pedal_relay.py \
  scripts/foot_pedal_relay.py scripts/send_record_trigger.py
```

Expected: all tests and compilation pass.

- [ ] **Step 5: Commit**

```bash
git add aloha/foot_pedal_relay.py scripts/foot_pedal_relay.py \
  scripts/send_record_trigger.py tests/test_foot_pedal_relay.py
git commit -m "feat: relay debounced pedal events over ssh"
```

### Task 4: Safe deployment artifacts

**Files:**
- Create: `tests/test_remote_pedal_artifacts.py`
- Create: `deploy/foot_pedal/aloha-foot-pedal.service`
- Create: `deploy/foot_pedal/99-aloha-foot-pedal.rules`
- Create: `deploy/foot_pedal/foot-pedal.env.example`
- Create: `scripts/install_foot_pedal_relay.sh`
- Modify: `.gitignore`

- [ ] **Step 1: Write failing artifact tests**

```python
def test_service_has_restart_and_no_shell():
    text = SERVICE.read_text()
    assert "Restart=on-failure" in text
    assert "ExecStart=/usr/bin/python3 " in text
    assert "/bin/sh -c" not in text


def test_installer_requires_dry_run_before_apply():
    result = run_installer("--dry-run")
    assert result.returncode == 0
    assert "systemctl enable" in result.stdout
    assert not Path("/etc/udev/rules.d/99-aloha-foot-pedal.rules").exists()
```

Also assert that the udev rule is limited to `046d:c548`, the service runs as
`eii`, the environment example has no secret, and `.gitignore` covers the
enrolled runtime file and socket.

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_remote_pedal_artifacts.py'
```

Expected: tests fail because deployment artifacts do not exist.

- [ ] **Step 3: Implement idempotent dry-run/apply installer**

The installer accepts only `--dry-run` or `--apply`, verifies hostname/IP and
required source files, installs files through temporary paths followed by
atomic rename, reloads udev and systemd, and does not enable the service until a
validated `PEDAL_DEVICE` exists. `--dry-run` prints exact destinations and
commands but performs no write, reload, enable, or start.

- [ ] **Step 4: Validate artifacts**

Run:

```bash
bash -n scripts/install_foot_pedal_relay.sh
systemd-analyze verify deploy/foot_pedal/aloha-foot-pedal.service
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_remote_pedal_artifacts.py'
```

Expected: shell syntax, systemd verification, and all artifact tests pass.

- [ ] **Step 5: Commit**

```bash
git add .gitignore deploy/foot_pedal scripts/install_foot_pedal_relay.sh \
  tests/test_remote_pedal_artifacts.py
git commit -m "ops: add safe pedal relay deployment"
```

### Task 5: Documentation and complete automated verification

**Files:**
- Modify: `README.md`
- Modify: `docs/superpowers/plans/2026-07-27-remote-foot-pedal-implementation.md`

- [ ] **Step 1: Document operation and recovery**

Document: prerequisites, dry-run/install, enrollment, service status, starting
the recorder with `--start-trigger b`, expected first/second press messages,
disconnect behavior, log inspection, service stop/disable, and the fact that
the enrollment press is never forwarded.

- [ ] **Step 2: Run the complete non-hardware suite**

Run:

```bash
docker exec aloha2-collect sh -lc \
  'cd /root/interbotix_ws/src/aloha && \
   python3 -m pytest -q \
   tests/test_remote_trigger.py tests/test_record_trigger.py \
   tests/test_foot_pedal_relay.py tests/test_remote_pedal_artifacts.py && \
   python3 scripts/test_record_jpeg_pipeline.py'
git diff --check
```

Expected: zero failures and no whitespace errors.

- [ ] **Step 3: Prove the regression tests detect missing behavior**

Temporarily reverse the debounce comparison and disable the second-`b` stop
transition, run their exact focused tests and confirm both fail, restore the
implementation, and rerun the complete suite to green. Do not commit the
temporary mutations.

- [ ] **Step 4: Commit documentation**

```bash
git add README.md docs/superpowers/plans/2026-07-27-remote-foot-pedal-implementation.md
git commit -m "docs: explain remote foot pedal operation"
```

### Task 6: Deploy without forwarding a real press

**Files outside Git on machine 101:**
- `/opt/aloha-foot-pedal/`
- `/etc/udev/rules.d/99-aloha-foot-pedal.rules`
- `/etc/systemd/system/aloha-foot-pedal.service`
- `/etc/aloha-foot-pedal.env`

- [ ] **Step 1: Preview deployment**

Run from machine 103:

```bash
ssh eii@192.168.1.101 \
  '/tmp/aloha-foot-pedal/install_foot_pedal_relay.sh --dry-run'
```

Expected: only the four approved destinations and reload/enable commands are
listed; no files or service state change.

- [ ] **Step 2: Assert deployment prerequisites**

Verify machine 101 resolves `aloha` to `192.168.1.103`, passwordless SSH works,
`python3 -c 'import evdev'` succeeds, both candidate receiver paths are listed,
and `sudo -n true` succeeds.

- [ ] **Step 3: Apply deployment with forwarding disabled**

Copy the reviewed artifact bundle to a timestamped `/tmp` directory on machine
101, run the installer `--apply`, and verify checksums at every destination.
Leave `PEDAL_DEVICE` empty and the service disabled until physical enrollment.

- [ ] **Step 4: Run a synthetic end-to-end transport test**

Start a temporary Unix socket server inside `aloha2-collect` with a callback
that records commands only. From machine 101, run the exact fixed SSH command
and send two synthetic `b` lines. Assert the server records exactly `["b",
"b"]`, then remove the temporary socket. Do not start ROS or the recorder.

- [ ] **Step 5: Final repository and runtime verification**

Run:

```bash
git status --porcelain=v1
git log --oneline --decorate -8
docker exec aloha2-collect pgrep -af record_episodes_copy.py
ssh eii@192.168.1.101 'systemctl is-enabled aloha-foot-pedal.service || true'
```

Expected: repository clean on `hxz`; all implementation commits present; the
existing recording process retains its original PID; the relay service is
installed but disabled pending physical enrollment.

- [ ] **Step 6: Notify for physical acceptance**

Ask the user to begin the six-step physical acceptance test from the approved
design. Do not claim the actual pedal/device path or robot save/return behavior
has been verified until those physical steps complete.
