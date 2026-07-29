# DYNAMIXEL Historical Alert Auto-Recovery Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Automatically clear one safe, historical input-voltage alert per motor during ALOHA preflight while continuing to reject active, repeated, or non-voltage hardware faults.

**Architecture:** Extend the existing per-bus probe with typed diagnostic reads and a strict recovery policy. `run_preflight` owns a per-session `(port, motor_id)` recovery set so outer retries cannot reboot the same motor twice; launch exposes an enable flag and reboot delay without changing the existing serial bus order.

**Tech Stack:** Python 3.10, DYNAMIXEL SDK Protocol 2.0, ROS 2 launch, pytest, uv

---

### Task 1: Model and read hardware-alert diagnostics

**Files:**
- Modify: `aloha/dynamixel_preflight.py`
- Modify: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Extend the fake SDK and write a failing diagnostic-read test**

Add register-aware fake methods and a test that asks `probe_bus` to inspect a
`0x80` ping response:

```python
class FakePacket:
    def __init__(self, responses=None, register_values=None):
        self.responses = responses or {}
        self.register_values = register_values or {}
        self.calls = []
        self.read_calls = []

    def read1ByteTxRx(self, port, motor_id, address):
        self.read_calls.append((1, port, motor_id, address))
        return self.register_values[(motor_id, address)]

    def read2ByteTxRx(self, port, motor_id, address):
        self.read_calls.append((2, port, motor_id, address))
        return self.register_values[(motor_id, address)]


def safe_voltage_alert_registers(motor_id):
    return {
        (motor_id, 31): (80, 0, 128),
        (motor_id, 32): (160, 0, 128),
        (motor_id, 34): (95, 0, 128),
        (motor_id, 64): (0, 0, 128),
        (motor_id, 70): (1, 0, 128),
        (motor_id, 144): (117, 0, 128),
        (motor_id, 146): (32, 0, 128),
    }


def test_probe_bus_reads_safety_diagnostics_for_alert():
    packet = FakePacket(
        {9: (1009, 0, 128)},
        safe_voltage_alert_registers(9),
    )

    issues = probe_bus(
        sample_bus(),
        auto_reboot_input_voltage_alerts=False,
        port_handler_factory=lambda _port: FakePort(),
        packet_handler_factory=lambda _protocol: packet,
    )

    assert len(issues) == 1
    assert "input_voltage" in issues[0].detail
    assert "11.7V" in issues[0].detail
    assert {call[3] for call in packet.read_calls} == {
        31, 32, 34, 64, 70, 144, 146
    }
```

- [ ] **Step 2: Run the test to verify RED**

Run:

```bash
.venv/bin/pytest -q \
  tests/test_dynamixel_preflight.py::test_probe_bus_reads_safety_diagnostics_for_alert
```

Expected: FAIL because `probe_bus` has no auto-reboot option and does not read
control-table diagnostics.

- [ ] **Step 3: Add diagnostic types and read helpers**

Implement:

```python
@dataclass(frozen=True)
class MotorDiagnostics:
    hardware_error: int
    torque_enable: int
    present_voltage: int
    min_voltage: int
    max_voltage: int
    present_temperature: int
    temperature_limit: int


def _read_register(packet_handler, port_handler, motor_id, address, size):
    reader = (
        packet_handler.read1ByteTxRx
        if size == 1
        else packet_handler.read2ByteTxRx
    )
    value, communication_result, packet_error = reader(
        port_handler, motor_id, address
    )
    if communication_result != 0:
        raise DynamixelPreflightError(
            f"diagnostic address {address} communication result "
            f"{communication_result}"
        )
    if packet_error not in (0, 0x80):
        raise DynamixelPreflightError(
            f"diagnostic address {address} DYNAMIXEL error {packet_error}"
        )
    return value
```

Read addresses 31, 32, 34, 64, 70, 144, and 146 into
`MotorDiagnostics`. Decode error bits `0x01`, `0x04`, `0x08`, `0x10`, and
`0x20` in deterministic order for issue messages.

- [ ] **Step 4: Run the focused test to verify GREEN**

Run the Step 2 command.

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "feat: diagnose DYNAMIXEL hardware alerts"
```

### Task 2: Recover one safe historical voltage alert

**Files:**
- Modify: `aloha/dynamixel_preflight.py`
- Modify: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Write a failing successful-recovery test**

Extend `FakePacket` with ordered ping responses, `reboot_calls`, and
`reboot()` results:

```python
def test_probe_bus_reboots_one_safe_historical_voltage_alert():
    packet = FakePacket(
        responses={9: [(1009, 0, 128), (1009, 0, 0)]},
        register_values=safe_voltage_alert_registers(9),
        post_reboot_register_values={
            (9, 64): (0, 0, 0),
            (9, 70): (0, 0, 0),
        },
        reboot_results={9: (0, 128)},
    )
    recovered = set()
    sleeps = []
    messages = []

    issues = probe_bus(
        sample_bus(),
        recovered_motors=recovered,
        reboot_delay=1.0,
        sleep_fn=sleeps.append,
        log_fn=messages.append,
        port_handler_factory=lambda _port: FakePort(),
        packet_handler_factory=lambda _protocol: packet,
    )

    assert issues == ()
    assert packet.reboot_calls == [9]
    assert recovered == {("/dev/ttyTEST0", 9)}
    assert sleeps == [1.0]
    assert any("automatically rebooting" in message for message in messages)
    assert any("recovered" in message for message in messages)
```

- [ ] **Step 2: Run the new test to verify RED**

Expected: FAIL because the recovery arguments and reboot flow do not exist.

- [ ] **Step 3: Implement the strict recovery predicate and sequence**

Add:

```python
def _is_safe_historical_voltage_alert(diagnostics):
    return (
        diagnostics.hardware_error == 0x01
        and diagnostics.torque_enable == 0
        and diagnostics.min_voltage
        <= diagnostics.present_voltage
        <= diagnostics.max_voltage
        and diagnostics.present_temperature
        < diagnostics.temperature_limit
    )
```

When ping error is exactly `0x80`, diagnostics are safe, automatic recovery is
enabled, and `(bus.port, motor.motor_id)` is absent from `recovered_motors`:

1. Add the key to `recovered_motors` before sending REBOOT.
2. Accept REBOOT results `(communication_result=0, packet_error=0 or 0x80)`.
3. Sleep once for `reboot_delay`.
4. Re-ping and require zero communication and packet errors.
5. Re-read address 64 and 70 and require both zero.
6. Log the attempt and successful recovery.

- [ ] **Step 4: Run focused recovery tests to verify GREEN**

Run the successful recovery test and the original probe tests.

- [ ] **Step 5: Commit**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "feat: recover safe historical voltage alerts"
```

### Task 3: Enforce hard-failure safety cases

**Files:**
- Modify: `aloha/dynamixel_preflight.py`
- Modify: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Add parameterized failing safety tests**

Cover these diagnostic changes against the safe fixture:

```python
@pytest.mark.parametrize(
    ("address", "value", "message"),
    [
        (64, 1, "torque"),
        (70, 0x04, "overheating"),
        (70, 0x21, "overload"),
        (144, 90, "voltage"),
        (146, 80, "temperature"),
    ],
)
def test_probe_bus_does_not_reboot_unsafe_alerts(
    address, value, message
):
    registers = safe_voltage_alert_registers(9)
    registers[(9, address)] = (value, 0, 128)
    packet = FakePacket(
        responses={9: (1009, 0, 128)},
        register_values=registers,
    )

    issues = probe_bus(
        sample_bus(),
        recovered_motors=set(),
        port_handler_factory=lambda _port: FakePort(),
        packet_handler_factory=lambda _protocol: packet,
    )

    assert packet.reboot_calls == []
    assert message in issues[0].detail
```

Also add individual tests for diagnostic communication failure, REBOOT
communication failure, REBOOT packet error other than `0`/`0x80`, post-reboot
ping failure, nonzero post-reboot Hardware Error Status, and nonzero
post-reboot torque.

- [ ] **Step 2: Run the safety tests to verify RED**

Expected: at least one unsafe case is not yet rendered or rejected correctly.

- [ ] **Step 3: Implement precise failure rendering**

Format diagnostics as:

```text
hardware_error=0x21 [input_voltage, overload],
voltage=11.7V limits=9.5..16.0V,
temperature=32C limit=80C, torque=0
```

Convert helper exceptions into motor-specific `ProbeIssue` instances. Do not
return early in a way that hides other motor failures on the same bus.

- [ ] **Step 4: Run all `test_probe_bus_*` tests to verify GREEN**

Run:

```bash
.venv/bin/pytest -q tests/test_dynamixel_preflight.py -k probe_bus
```

- [ ] **Step 5: Commit**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "test: enforce DYNAMIXEL recovery safety gates"
```

### Task 4: Preserve one-reboot-per-session across retries

**Files:**
- Modify: `aloha/dynamixel_preflight.py`
- Modify: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Write a failing run-session test**

```python
def test_run_preflight_never_auto_recovers_same_motor_twice():
    recovered_sets = []

    def stateful_probe(bus, recovered_motors):
        recovered_sets.append(recovered_motors)
        recovered_motors.add((bus.port, 9))
        return (ProbeIssue(bus.motors[-1], "alert recurred"),)

    with pytest.raises(DynamixelPreflightError):
        run_preflight(
            (sample_bus(),),
            attempts=3,
            retry_delay=0,
            default_probe_fn=stateful_probe,
            sleep_fn=lambda _delay: None,
            log_fn=lambda _message: None,
        )

    assert len({id(state) for state in recovered_sets}) == 1
    assert recovered_sets[0] == {("/dev/ttyTEST0", 9)}
```

- [ ] **Step 2: Run the test to verify RED**

Expected: FAIL because `run_preflight` does not own recovery session state.

- [ ] **Step 3: Add default-probe state without breaking injected probes**

Change `run_preflight` so normal production calls create one recovery set and
pass it into the default hardware probe. Preserve the existing
`probe_fn(bus)` injection path used by retry tests. Reject a negative
`reboot_delay`.

- [ ] **Step 4: Run all preflight module tests**

Run:

```bash
.venv/bin/pytest -q tests/test_dynamixel_preflight.py
```

- [ ] **Step 5: Commit**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "feat: bound DYNAMIXEL recovery per preflight session"
```

### Task 5: Expose launch policy and delay

**Files:**
- Modify: `launch/aloha_bringup.launch.py`
- Modify: `tests/test_dynamixel_preflight_launch.py`

- [ ] **Step 1: Write failing launch-default and forwarding tests**

Extend requested launch arguments with:

```python
"dynamixel_preflight_auto_reboot_input_voltage_alerts",
"dynamixel_preflight_reboot_delay",
```

Assert defaults:

```python
assert declarations[
    "dynamixel_preflight_auto_reboot_input_voltage_alerts"
] == "true"
assert declarations["dynamixel_preflight_reboot_delay"] == "1.0"
```

Inspect `_run_dynamixel_preflight` source or AST to require forwarding
`auto_reboot_input_voltage_alerts` and `reboot_delay` into `run_preflight`.

- [ ] **Step 2: Run launch tests to verify RED**

Run:

```bash
.venv/bin/pytest -q tests/test_dynamixel_preflight_launch.py
```

- [ ] **Step 3: Add launch declarations, parsing, validation, and forwarding**

Declare both arguments in `generate_launch_description`. Parse the boolean with
the existing `_launch_bool` helper, parse delay as float, reject delay below
zero, and pass both values to `run_preflight`.

- [ ] **Step 4: Run launch and focused preflight tests**

Run:

```bash
.venv/bin/pytest -q \
  tests/test_dynamixel_preflight.py \
  tests/test_dynamixel_preflight_launch.py
```

- [ ] **Step 5: Commit**

```bash
git add launch/aloha_bringup.launch.py \
  tests/test_dynamixel_preflight_launch.py
git commit -m "feat: configure DYNAMIXEL alert auto recovery"
```

### Task 6: Verify, deploy, and rebuild without robot startup

**Files:**
- Verify: all changed files
- Deploy: same changed files plus design and plan documents

- [ ] **Step 1: Run local focused and non-ROS suites**

```bash
.venv/bin/pytest -q \
  tests/test_dynamixel_preflight.py \
  tests/test_dynamixel_preflight_launch.py
.venv/bin/pytest -q tests \
  --ignore=tests/test_start_pose.py \
  --ignore=tests/test_current_pose_recorder_integration.py
git diff --check
```

- [ ] **Step 2: Review the complete diff**

Confirm there are no motor writes except the single guarded `reboot()` call,
the recovered set is session-scoped, defaults match the design, and unrelated
dirty files are absent.

- [ ] **Step 3: Merge the feature branch into local `hxz`**

Fast-forward only after all tests pass. Preserve every pre-existing dirty file.

- [ ] **Step 4: Write back exact files to 103 and commit**

Before rsync, compare each remote file hash with the expected feature base.
Use `rsync -av --relative` without `--delete`, then stage and commit only:

```text
aloha/dynamixel_preflight.py
launch/aloha_bringup.launch.py
tests/test_dynamixel_preflight.py
tests/test_dynamixel_preflight_launch.py
docs/superpowers/specs/2026-07-29-dynamixel-historical-alert-auto-recovery-design.md
docs/superpowers/plans/2026-07-29-dynamixel-historical-alert-auto-recovery.md
```

- [ ] **Step 5: Run the full 103 container test suite**

Source ROS and the workspace, then run `python3 -m pytest -q tests`. Do not run
launch or access DYNAMIXEL ports.

- [ ] **Step 6: Rebuild the image with bounded logs**

Run Dockerfile static validation, then rebuild
`lyl472324464/robot:aloha-2.0`. Validate in a disposable
`--network=none` container by importing the module and running all tests.
Do not replace or restart the running `aloha2-collect` container.

- [ ] **Step 7: Remove the temporary worktree**

Verify it is clean, remove the exact registered worktree path, prune metadata,
and retain the feature branch unless separately authorized to delete it.
