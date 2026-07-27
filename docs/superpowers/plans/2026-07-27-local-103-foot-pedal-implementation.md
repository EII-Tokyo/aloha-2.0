# 103 Local Foot Pedal Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `record_episodes_copy.py --start-trigger b` automatically read the PCsensor foot switch connected to machine 103 without terminal focus or a machine-101 relay.

**Architecture:** Add a dependency-free Linux input listener that opens only the stable PCsensor `by-id` keyboard path, decodes native `input_event` records, and emits one callback for `EV_KEY/KEY_B/value=1`. The recorder owns this listener for its own lifetime and routes its callback through the existing locked `RecordingTriggerController`.

**Tech Stack:** Python 3 standard library (`os`, `select`, `struct`, `threading`), pytest, Linux evdev ABI, existing ALOHA trigger controller.

---

### Task 1: Native PCsensor event decoder

**Files:**
- Create: `aloha/local_pedal.py`
- Create: `tests/test_local_pedal.py`

- [ ] **Step 1: Write failing decoder tests**

Add tests that pack native `input_event` records with `struct.Struct("llHHI")` and verify:

```python
decoder.feed(key_b_press) == ["b"]
decoder.feed(key_b_release) == []
decoder.feed(key_b_repeat) == []
decoder.feed(other_key_or_type) == []
decoder.feed(key_b_press[:7]) == []
decoder.feed(key_b_press[7:]) == ["b"]
```

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
docker exec aloha2-collect bash -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests/test_local_pedal.py'
```

Expected: collection fails because `aloha.local_pedal` does not exist.

- [ ] **Step 3: Implement the minimal decoder**

Create:

```python
INPUT_EVENT_STRUCT = struct.Struct("llHHI")
EV_KEY = 1
KEY_B = 48

class FootPedalEventDecoder:
    def feed(self, data: bytes) -> list[str]:
        # Buffer fragmented records, decode complete records, and return
        # one "b" for EV_KEY/KEY_B/value=1 only.
```

- [ ] **Step 4: Run the focused tests and verify GREEN**

Expected: decoder tests pass.

- [ ] **Step 5: Commit**

```bash
git add aloha/local_pedal.py tests/test_local_pedal.py
git commit -m "feat: decode local foot pedal events"
```

### Task 2: Bounded listener lifecycle

**Files:**
- Modify: `aloha/local_pedal.py`
- Modify: `tests/test_local_pedal.py`

- [ ] **Step 1: Write failing listener tests**

Use injected open/read/wait/close functions and an `os.pipe()` integration case to verify:

- a packed `KEY_B` press calls the callback once;
- an initial `FileNotFoundError` retries and later reads the device;
- EOF or `OSError` closes the stale descriptor and retries the stable path;
- `close()` stops and joins within one second while no input is available;
- context-manager entry starts and exit stops the listener.

- [ ] **Step 2: Run the listener tests and verify RED**

Expected: tests fail because `FootPedalListener` is missing.

- [ ] **Step 3: Implement the minimal listener**

Implement:

```python
DEFAULT_PEDAL_PATH = Path(
    "/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd"
)

class FootPedalListener:
    def start(self) -> "FootPedalListener": ...
    def close(self) -> None: ...
    def __enter__(self) -> "FootPedalListener": ...
    def __exit__(self, exc_type, exc_value, traceback) -> None: ...
```

The worker thread must:

- open only `DEFAULT_PEDAL_PATH` or the explicitly supplied path;
- use `O_RDONLY | O_NONBLOCK`;
- wait with a bounded timeout so shutdown is responsive;
- pass bytes through one decoder per open descriptor;
- close and retry after absence, EOF, or disconnect;
- wait on the stop event for the retry interval so shutdown interrupts retry;
- never queue or replay presses.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Expected: all local-pedal tests pass without ROS or hardware.

- [ ] **Step 5: Commit**

```bash
git add aloha/local_pedal.py tests/test_local_pedal.py
git commit -m "feat: supervise local foot pedal input"
```

### Task 3: Recorder ownership and shared state

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_local_pedal.py`

- [ ] **Step 1: Write failing integration-contract tests**

Verify the recorder source:

- imports `DEFAULT_PEDAL_PATH` and `FootPedalListener`;
- exposes `--pedal-device` with the stable PCsensor path as its default;
- starts the listener only when `--start-trigger b` is selected;
- calls `_handle_b_trigger("foot-pedal")`;
- owns the listener with a context manager around the capture loop.

Also drive a `FootPedalListener` callback wired to a real
`RecordingTriggerController` and assert the first press returns `STARTED` and
the second returns `STOPPED`.

- [ ] **Step 2: Run the focused tests and verify RED**

Expected: source-contract assertions fail because the recorder does not yet
own the listener.

- [ ] **Step 3: Implement recorder integration**

In `main()`:

```python
pedal_context = (
    FootPedalListener(
        args.get("pedal_device", DEFAULT_PEDAL_PATH),
        lambda: _handle_b_trigger("foot-pedal"),
    )
    if _START_RECORDING_TRIGGER == "b"
    else nullcontext()
)
```

Enter `pedal_context` beside `TriggerSocketServer`, print the selected stable
path, and keep the keyboard listener unchanged. Add:

```python
parser.add_argument(
    "--pedal-device",
    default=str(DEFAULT_PEDAL_PATH),
    help="Stable Linux input path for the local PCsensor foot switch.",
)
```

- [ ] **Step 4: Run focused and full tests**

Run:

```bash
docker exec aloha2-collect bash -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests'
```

Expected: all tests pass.

- [ ] **Step 5: Commit**

```bash
git add scripts/record_episodes_copy.py tests/test_local_pedal.py
git commit -m "feat: trigger recording from local foot pedal"
```

### Task 4: Operations documentation and superseded relay

**Files:**
- Modify: `README.md`
- Modify: `docs/superpowers/specs/2026-07-27-local-103-foot-pedal-design.md`
- Modify: `docs/superpowers/specs/2026-07-27-remote-foot-pedal-design.md`

- [ ] **Step 1: Replace active operating instructions**

Document the unchanged recorder command, stable device path, expected startup
message, missing-device fallback, and the fact that only the recorder process
must restart. Mark the 101 installer/service section as superseded and keep
the 101 service disabled.

- [ ] **Step 2: Validate documentation and repository state**

Run:

```bash
git diff --check
python3 -m py_compile aloha/local_pedal.py scripts/record_episodes_copy.py
docker exec aloha2-collect bash -lc \
  'cd /root/interbotix_ws/src/aloha && python3 -m pytest -q tests'
```

- [ ] **Step 3: Commit**

```bash
git add README.md docs/superpowers/specs
git commit -m "docs: operate pedal directly on machine 103"
```

### Task 5: Hardware-safe verification

**Files:**
- No production-file changes expected.

- [ ] **Step 1: Verify runtime prerequisites without controlling the robot**

Check that the stable pedal path resolves to event18 inside
`aloha2-collect`, that the current recorder remains running, and that the
machine-101 relay remains disabled/inactive.

- [ ] **Step 2: Run a synthetic listener-to-controller test**

Feed two packed `KEY_B` press records through the production decoder/listener
callback and verify exactly `STARTED`, then `STOPPED`, without opening robot
hardware or writing episode data.

- [ ] **Step 3: Prepare physical acceptance**

Do not restart the user's recorder automatically. Notify the user to restart
only `record_episodes_copy.py` with the unchanged command. During the physical
test, verify one pedal press starts recording, the second stops/saves, and the
expected episode file appears before declaring completion.
