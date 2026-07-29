# DYNAMIXEL Startup Preflight Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Abort ALOHA bringup before any ROS node starts when any selected arm bus cannot ping every motor declared by its Interbotix motor YAML.

**Architecture:** Add a ROS-independent `aloha.dynamixel_preflight` module that parses mode/motor YAML, probes one serial bus at a time with Protocol 2.0, and applies bounded retry policy through injected functions. Call it synchronously at the beginning of `launch_setup`; on failure, raise before constructing any launch action. Default bringup checks all four arms, while explicit `launch_leaders:=false` or `launch_followers:=false` omits that arm group.

**Tech Stack:** Python 3.10, PyYAML, ROBOTIS `dynamixel_sdk`, `python3-serial`, ROS 2 Humble launch, pytest.

---

## File structure

- Create `aloha/dynamixel_preflight.py`: immutable expectations/results, YAML validation, serial ping adapter, retry orchestration, formatted failure.
- Create `tests/test_dynamixel_preflight.py`: pure unit tests with fake YAML, fake port/packet handlers, fake sleep and probe callbacks.
- Create `tests/test_dynamixel_preflight_launch.py`: source-level launch ordering, parameter and dependency assertions that run without ROS installed locally.
- Modify `launch/aloha_bringup.launch.py`: resolve selected arm configs and run preflight before action construction.
- Modify `Dockerfile`: install `python3-serial`.
- Modify `package.xml`: declare `dynamixel_sdk` and `python3-serial` runtime dependencies.

### Task 1: Parse and validate expected motors

**Files:**
- Create: `aloha/dynamixel_preflight.py`
- Create: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Write failing parsing tests**

Add tests that create temporary mode/motor YAML and assert:

```python
def test_load_bus_expectation_reads_port_joint_names_and_ids(tmp_path):
    mode_path = write_yaml(tmp_path / "mode.yaml", {"port": "/dev/ttyTEST0"})
    motor_path = write_yaml(
        tmp_path / "motors.yaml",
        {"motors": {"waist": {"ID": 1}, "gripper": {"ID": 9}}},
    )

    bus = load_bus_expectation("leader_left", mode_path, motor_path)

    assert bus.robot_name == "leader_left"
    assert bus.port == "/dev/ttyTEST0"
    assert bus.motors == (
        MotorExpectation("waist", 1),
        MotorExpectation("gripper", 9),
    )
```

Parametrize invalid cases for missing/blank port, empty `motors`, duplicate IDs, boolean IDs, IDs outside `0..252`, and missing `ID`. Assert `DynamixelConfigError` contains the robot name and offending field.

- [ ] **Step 2: Run parsing tests and verify RED**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py -k "load_bus_expectation or rejects"
```

Expected: collection fails because `aloha.dynamixel_preflight` does not exist.

- [ ] **Step 3: Implement immutable models and parser**

Implement:

```python
@dataclass(frozen=True)
class MotorExpectation:
    joint_name: str
    motor_id: int


@dataclass(frozen=True)
class BusExpectation:
    robot_name: str
    port: str
    motors: tuple[MotorExpectation, ...]


class DynamixelConfigError(ValueError):
    pass


def load_bus_expectation(
    robot_name: str,
    mode_config_path: str | Path,
    motor_config_path: str | Path,
) -> BusExpectation:
    ...
```

Use `yaml.safe_load`, preserve YAML motor order, reject `bool` before accepting `int`, enforce unique IDs and close validation messages with the robot name.

- [ ] **Step 4: Run parsing tests and verify GREEN**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py -k "load_bus_expectation or rejects"
```

Expected: all selected tests pass.

- [ ] **Step 5: Commit parser**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "feat: parse DYNAMIXEL preflight expectations"
```

### Task 2: Ping safely and apply bounded retries

**Files:**
- Modify: `aloha/dynamixel_preflight.py`
- Modify: `tests/test_dynamixel_preflight.py`

- [ ] **Step 1: Write failing probe lifecycle tests**

Use fakes matching the SDK surface:

```python
class FakePort:
    def __init__(self, opens=True, sets_baud=True):
        self.opens = opens
        self.sets_baud = sets_baud
        self.closed = 0

    def openPort(self):
        return self.opens

    def setBaudRate(self, baud):
        assert baud == 1_000_000
        return self.sets_baud

    def closePort(self):
        self.closed += 1
```

Assert `probe_bus`:

- pings every configured ID with `PacketHandler(2.0)`;
- reports the exact missing joint/ID when communication result or DYNAMIXEL error is nonzero;
- closes the port after success, open failure, baud failure and ping exception;
- never imports the real SDK when factories are injected.

- [ ] **Step 2: Run probe tests and verify RED**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py -k "probe_bus"
```

Expected: failures because probe/result APIs do not exist.

- [ ] **Step 3: Implement lazy SDK adapter and guaranteed close**

Implement:

```python
@dataclass(frozen=True)
class ProbeIssue:
    motor: MotorExpectation | None
    detail: str


def probe_bus(
    bus: BusExpectation,
    *,
    port_handler_factory=None,
    packet_handler_factory=None,
) -> tuple[ProbeIssue, ...]:
    if port_handler_factory is None or packet_handler_factory is None:
        from dynamixel_sdk import PacketHandler, PortHandler
        port_handler_factory = port_handler_factory or PortHandler
        packet_handler_factory = packet_handler_factory or PacketHandler
    ...
```

Create the port handler before `try`, track whether it opened, and call `closePort()` in `finally` whenever the object was created. Do not call any write, reboot, torque or operating-mode API.

- [ ] **Step 4: Write failing retry tests**

Inject `probe_fn`, `sleep_fn` and `log_fn` into:

```python
run_preflight(
    buses,
    attempts=3,
    retry_delay=1.0,
    probe_fn=fake_probe,
    sleep_fn=fake_sleep,
    log_fn=messages.append,
)
```

Assert strict bus ordering, no sleep after success, two sleeps before third-attempt success, immediate abort after third failure, no later bus probe after failure, and an error message containing robot, port, joint, ID and `3/3`.

- [ ] **Step 5: Run retry tests and verify RED**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py -k "run_preflight"
```

Expected: failures because retry orchestration is absent.

- [ ] **Step 6: Implement retry orchestration**

Add:

```python
class DynamixelPreflightError(RuntimeError):
    pass


def run_preflight(
    buses: Sequence[BusExpectation],
    *,
    attempts: int = 3,
    retry_delay: float = 1.0,
    probe_fn: Callable = probe_bus,
    sleep_fn: Callable[[float], None] = time.sleep,
    log_fn: Callable[[str], None] = print,
) -> None:
    ...
```

Reject attempts below 1 and negative delay. Log each failed attempt and one success line per bus. Raise `DynamixelPreflightError` on final failure.

- [ ] **Step 7: Run all module tests and verify GREEN**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py
```

Expected: all tests pass.

- [ ] **Step 8: Commit probing and retry**

```bash
git add aloha/dynamixel_preflight.py tests/test_dynamixel_preflight.py
git commit -m "feat: add safe DYNAMIXEL ping retries"
```

### Task 3: Integrate preflight before launch actions

**Files:**
- Modify: `launch/aloha_bringup.launch.py`
- Create: `tests/test_dynamixel_preflight_launch.py`

- [ ] **Step 1: Write failing launch source tests**

Read the launch source as text/AST and assert:

```python
assert source.index("run_preflight(") < source.index("nodes = []")
assert 'DeclareLaunchArgument("dynamixel_preflight"' in normalized_source
assert 'DeclareLaunchArgument("dynamixel_preflight_attempts"' in normalized_source
assert 'DeclareLaunchArgument("dynamixel_preflight_retry_delay"' in normalized_source
```

Also assert the launch code:

- resolves mode and motor YAML for every selected robot;
- skips leaders/followers only when the corresponding launch flag is false;
- raises a `RuntimeError` containing `ALOHA bringup aborted before node startup`;
- defaults to enabled, 3 attempts and 1.0 second.

- [ ] **Step 2: Run launch tests and verify RED**

Run:

```bash
pytest -q tests/test_dynamixel_preflight_launch.py
```

Expected: assertions fail because launch integration is absent.

- [ ] **Step 3: Add launch helper and synchronous gate**

Add helpers above `launch_setup`:

```python
def _launch_bool(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() == "true"


def _selected_arms(config, *, launch_leaders: bool, launch_followers: bool):
    if launch_leaders:
        for leader in config.get("leader_arms", []):
            yield "leader", leader
    if launch_followers:
        for follower in config.get("follower_arms", []):
            yield "follower", follower
```

At the beginning of `launch_setup`, after loading robot YAML but before `nodes = []` or any action construction:

1. Resolve selected mode/motor paths with `PathJoinSubstitution(...).perform(context)`.
2. Call `load_bus_expectation` for each selected arm.
3. Call `run_preflight` with parsed numeric launch arguments.
4. Wrap `DynamixelConfigError` and `DynamixelPreflightError` as:

```python
raise RuntimeError(
    f"ALOHA bringup aborted before node startup: {error}"
) from error
```

If `dynamixel_preflight` is false, log one explicit warning and continue.

- [ ] **Step 4: Declare launch arguments**

Add defaults:

```python
DeclareLaunchArgument(
    "dynamixel_preflight",
    default_value="true",
    choices=("true", "false"),
)
DeclareLaunchArgument(
    "dynamixel_preflight_attempts",
    default_value="3",
)
DeclareLaunchArgument(
    "dynamixel_preflight_retry_delay",
    default_value="1.0",
)
```

- [ ] **Step 5: Run launch tests and verify GREEN**

Run:

```bash
pytest -q tests/test_dynamixel_preflight_launch.py
```

Expected: all tests pass.

- [ ] **Step 6: Run Python syntax validation**

Run:

```bash
python -m py_compile aloha/dynamixel_preflight.py launch/aloha_bringup.launch.py
```

Expected: exit 0 and no output.

- [ ] **Step 7: Commit launch gate**

```bash
git add launch/aloha_bringup.launch.py tests/test_dynamixel_preflight_launch.py
git commit -m "feat: gate ALOHA launch on DYNAMIXEL preflight"
```

### Task 4: Declare runtime dependencies

**Files:**
- Modify: `Dockerfile`
- Modify: `package.xml`
- Modify: `tests/test_dynamixel_preflight_launch.py`

- [ ] **Step 1: Write failing dependency assertions**

Add:

```python
def test_runtime_declares_python_serial_and_dynamixel_sdk():
    dockerfile = (ROOT / "Dockerfile").read_text()
    package_xml = (ROOT / "package.xml").read_text()
    assert "python3-serial" in dockerfile
    assert "<exec_depend>python3-serial</exec_depend>" in package_xml
    assert "<exec_depend>dynamixel_sdk</exec_depend>" in package_xml
```

- [ ] **Step 2: Run dependency test and verify RED**

Run:

```bash
pytest -q tests/test_dynamixel_preflight_launch.py::test_runtime_declares_python_serial_and_dynamixel_sdk
```

Expected: fails because dependencies are not declared.

- [ ] **Step 3: Add dependencies**

Add `python3-serial` to the existing apt block in `Dockerfile`. Add these runtime dependencies before `<export>` in `package.xml`:

```xml
<exec_depend>dynamixel_sdk</exec_depend>
<exec_depend>python3-serial</exec_depend>
```

- [ ] **Step 4: Run dependency and XML checks**

Run:

```bash
pytest -q tests/test_dynamixel_preflight_launch.py::test_runtime_declares_python_serial_and_dynamixel_sdk
python -c "import xml.etree.ElementTree as ET; ET.parse('package.xml')"
```

Expected: test passes; XML command exits 0.

- [ ] **Step 5: Commit dependency declarations**

```bash
git add Dockerfile package.xml tests/test_dynamixel_preflight_launch.py
git commit -m "build: add DYNAMIXEL preflight runtime dependency"
```

### Task 5: Full software verification and controlled writeback

**Files:**
- Verify all files above.
- Write back only the reviewed feature files to `/home/eii/aloha-2.0` on 103.

- [ ] **Step 1: Run focused tests**

Run:

```bash
pytest -q tests/test_dynamixel_preflight.py tests/test_dynamixel_preflight_launch.py
```

Expected: all focused tests pass.

- [ ] **Step 2: Run the existing non-hardware test suite**

Run:

```bash
pytest -q
```

Expected: no failures. If unrelated baseline failures exist, stop and report them before writeback.

- [ ] **Step 3: Inspect exact diff**

Run:

```bash
git diff HEAD~4 -- \
  aloha/dynamixel_preflight.py \
  launch/aloha_bringup.launch.py \
  tests/test_dynamixel_preflight.py \
  tests/test_dynamixel_preflight_launch.py \
  Dockerfile \
  package.xml
```

Expected: only the approved preflight feature and dependency changes.

- [ ] **Step 4: Preview 103 writeback targets**

Confirm branch `hxz`, compare hashes for the six target paths, and verify no overlapping 103 modifications occurred after implementation began. Stop if any target changed unexpectedly.

- [ ] **Step 5: Write back feature files without delete**

Copy only:

```text
aloha/dynamixel_preflight.py
launch/aloha_bringup.launch.py
tests/test_dynamixel_preflight.py
tests/test_dynamixel_preflight_launch.py
Dockerfile
package.xml
docs/superpowers/specs/2026-07-29-dynamixel-preflight-design.md
docs/superpowers/plans/2026-07-29-dynamixel-preflight.md
```

Do not use `--delete`. Do not overwrite unrelated files.

- [ ] **Step 6: Run tests against the mounted 103 source**

Run focused pytest inside the existing container against `/root/interbotix_ws/src/aloha`, without rebuilding or restarting the container.

Expected: focused tests pass. The Python SDK import is not an acceptance criterion until the Docker image is rebuilt with `python3-serial`.

- [ ] **Step 7: Stop before hardware execution**

Do not rebuild/restart Docker and do not run `ros2 launch`. Report that deployment requires an image rebuild and separate explicit confirmation for real preflight/bringup testing.
