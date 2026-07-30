# Foot Pedal Debounce and Leader Hold Policy Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prevent one physical pedal action from immediately starting and stopping a recording, and let accepted episodes save when the SDK refuses to lock a Leader at its current pose.

**Architecture:** The Linux input decoder will own press/release state and a timestamp-based debounce window that applies only to the local PCsensor path. The recorder stop path will use an explicit `strict`, `best-effort`, or `off` Leader hold policy; the default is `best-effort`, while the HOME compatibility path remains unchanged.

**Tech Stack:** Python 3, Linux `input_event`, argparse, pytest, ROS/Interbotix adapters (mocked in automated tests), Git worktrees, Docker-based offline test execution.

---

### Task 1: Create and verify the isolated implementation worktree

**Files:**
- Use: `/home/eii/aloha-2.0/.worktrees/pedal-leader-hold`
- Branch: `feature/pedal-leader-hold`

- [ ] **Step 1: Verify the source checkout and worktree location**

```bash
cd /home/eii/aloha-2.0
git branch --show-current
git status --short
git check-ignore -v .worktrees
git worktree list
```

Expected: branch `hxz`, clean status, `/.worktrees/` ignored, and no existing `pedal-leader-hold` worktree.

- [ ] **Step 2: Create the worktree**

```bash
git worktree add .worktrees/pedal-leader-hold -b feature/pedal-leader-hold
```

Expected: a new worktree at the exact path on branch `feature/pedal-leader-hold`.

- [ ] **Step 3: Run the baseline suite without robot access**

```bash
docker run --rm --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/pedal-leader-hold:/root/interbotix_ws/src/aloha:ro \
  lyl472324464/robot:aloha-2.0 \
  bash -lc 'source /opt/ros/humble/setup.bash &&
    source /root/interbotix_ws/install/setup.bash &&
    cd /root/interbotix_ws/src/aloha &&
    python3 -m pytest -q -p no:cacheprovider tests'
```

Expected: the existing full suite passes with no `/dev`, host network, privileged mode, ROS launch, or robot movement.

### Task 2: Add stateful local pedal filtering

**Files:**
- Modify: `tests/test_local_pedal.py`
- Modify: `aloha/local_pedal.py`

- [ ] **Step 1: Write failing decoder tests**

Extend the event helper so tests control Linux event timestamps:

```python
def event_bytes(
    event_type=EV_KEY,
    code=KEY_B,
    value=1,
    *,
    timestamp=0.0,
):
    seconds = int(timestamp)
    microseconds = int(round((timestamp - seconds) * 1_000_000))
    return INPUT_EVENT.pack(
        seconds,
        microseconds,
        event_type,
        code,
        value,
    )
```

Add tests demonstrating the required edge and debounce behavior:

```python
def test_decoder_requires_release_before_accepting_another_press():
    decoder = FootPedalEventDecoder(debounce_seconds=0.0)

    assert decoder.feed(event_bytes(value=1, timestamp=1.0)) == ["b"]
    assert decoder.feed(event_bytes(value=1, timestamp=1.1)) == []
    assert decoder.feed(event_bytes(value=0, timestamp=1.2)) == []
    assert decoder.feed(event_bytes(value=1, timestamp=1.3)) == ["b"]


def test_decoder_drops_second_macro_inside_debounce_window():
    decoder = FootPedalEventDecoder(debounce_seconds=1.0)

    first = event_bytes(value=1, timestamp=10.0)
    release = event_bytes(value=0, timestamp=10.1)
    early_second = event_bytes(value=1, timestamp=10.2)
    early_release = event_bytes(value=0, timestamp=10.3)
    later_second = event_bytes(value=1, timestamp=11.1)

    assert decoder.feed(first + release + early_second + early_release) == ["b"]
    assert decoder.feed(later_second) == ["b"]


def test_decoder_ignores_key_repeat_without_rearming():
    decoder = FootPedalEventDecoder(debounce_seconds=0.0)

    assert decoder.feed(
        event_bytes(value=1, timestamp=1.0)
        + event_bytes(value=2, timestamp=1.1)
        + event_bytes(value=0, timestamp=1.2)
        + event_bytes(value=1, timestamp=1.3)
    ) == ["b", "b"]


def test_decoder_rejects_negative_debounce():
    with pytest.raises(ValueError, match="non-negative"):
        FootPedalEventDecoder(debounce_seconds=-0.1)
```

Update the existing multiple-record test to use timestamps separated by more than the default interval, and import `pytest`.
Update `test_two_pedal_presses_share_recording_trigger_controller` so each
logical action includes a release and the second press is outside the default
one-second debounce window:

```python
os.write(
    write_fd,
    event_bytes(value=1, timestamp=10.0)
    + event_bytes(value=0, timestamp=10.1),
)
wait_until(lambda: results == [TriggerResult.STARTED])
os.write(
    write_fd,
    event_bytes(value=1, timestamp=11.1)
    + event_bytes(value=0, timestamp=11.2),
)
wait_until(
    lambda: results == [TriggerResult.STARTED, TriggerResult.STOPPED]
)
```

- [ ] **Step 2: Run the decoder tests and verify RED**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_local_pedal.py::test_decoder_requires_release_before_accepting_another_press \
  tests/test_local_pedal.py::test_decoder_drops_second_macro_inside_debounce_window \
  tests/test_local_pedal.py::test_decoder_ignores_key_repeat_without_rearming \
  tests/test_local_pedal.py::test_decoder_rejects_negative_debounce
```

Expected: failure because `FootPedalEventDecoder` does not accept `debounce_seconds` and currently accepts duplicate press records.

- [ ] **Step 3: Implement the minimal stateful decoder**

Change `FootPedalEventDecoder` to retain press state and last accepted timestamp:

```python
class FootPedalEventDecoder:
    """Decode complete Linux input records and emit debounced commands."""

    def __init__(
        self,
        *,
        debounce_seconds: float = 1.0,
        logger: Callable[[str], None] = print,
    ) -> None:
        if debounce_seconds < 0:
            raise ValueError("debounce_seconds must be non-negative")
        self._buffer = bytearray()
        self._debounce_seconds = float(debounce_seconds)
        self._logger = logger
        self._pressed = False
        self._last_accepted_at: Optional[float] = None

    def feed(self, data: bytes) -> list[str]:
        self._buffer.extend(data)
        commands: list[str] = []
        record_size = INPUT_EVENT_STRUCT.size
        while len(self._buffer) >= record_size:
            raw = bytes(self._buffer[:record_size])
            del self._buffer[:record_size]
            seconds, microseconds, event_type, code, value = (
                INPUT_EVENT_STRUCT.unpack(raw)
            )
            if event_type != EV_KEY or code != KEY_B:
                continue
            if value == 0:
                self._pressed = False
                continue
            if value != 1:
                continue
            event_time = float(seconds) + float(microseconds) / 1_000_000.0
            if self._pressed:
                self._logger("[foot-pedal] 丢弃重复按下事件（尚未释放）")
                continue
            self._pressed = True
            if (
                self._last_accepted_at is not None
                and event_time - self._last_accepted_at
                < self._debounce_seconds
            ):
                self._logger("[foot-pedal] 丢弃防抖窗口内的重复触发")
                continue
            self._last_accepted_at = event_time
            self._logger("[foot-pedal] 接受一次按下触发")
            commands.append("b")
        return commands
```

- [ ] **Step 4: Run the pedal test file and verify GREEN**

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py
```

Expected: all local pedal tests pass.

- [ ] **Step 5: Add listener propagation and logging tests**

Add a listener test that supplies `debounce_seconds=1.0`, sends two complete press/release macros less than one second apart, and verifies only one callback plus an explicit dropped-event log:

```python
def test_listener_drops_a_second_macro_inside_debounce_window():
    read_fd, write_fd = os.pipe()
    received = []
    logs = []
    listener = FootPedalListener(
        "/unused",
        lambda: received.append("b"),
        open_device=lambda _path, _flags: read_fd,
        close_device=lambda _fd: None,
        retry_interval=0.01,
        poll_interval=0.01,
        debounce_seconds=1.0,
        logger=logs.append,
    )
    try:
        listener.start()
        os.write(
            write_fd,
            event_bytes(value=1, timestamp=10.0)
            + event_bytes(value=0, timestamp=10.1)
            + event_bytes(value=1, timestamp=10.2)
            + event_bytes(value=0, timestamp=10.3),
        )
        wait_until(lambda: any("丢弃防抖窗口" in item for item in logs))
        assert received == ["b"]
    finally:
        listener.close()
        os.close(read_fd)
        os.close(write_fd)
```

- [ ] **Step 6: Run the listener test and verify RED**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_local_pedal.py::test_listener_drops_a_second_macro_inside_debounce_window
```

Expected: failure because `FootPedalListener` does not accept or propagate `debounce_seconds`.

- [ ] **Step 7: Implement listener propagation**

Add `debounce_seconds: float = 1.0` to `FootPedalListener.__init__`, reject negative values, retain it on `self`, and create the decoder with:

```python
decoder = FootPedalEventDecoder(
    debounce_seconds=self._debounce_seconds,
    logger=self._logger,
)
```

- [ ] **Step 8: Run all pedal tests and commit**

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_local_pedal.py
git add aloha/local_pedal.py tests/test_local_pedal.py
git commit -m "fix: debounce local foot pedal presses"
```

Expected: tests pass and the commit contains only the decoder/listener behavior and tests.

### Task 3: Make Leader current-pose hold policy explicit

**Files:**
- Modify: `tests/test_current_pose_rearm.py`
- Modify: `tests/test_current_pose_recorder_integration.py`
- Modify: `aloha/current_pose_rearm.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Write a failing diagnostic test for rejected positions**

Strengthen the current rejection test:

```python
def test_hold_leader_arms_reports_rejected_measured_positions():
    measured = [0.0, -0.96, 1.16, 1.57, 0.0, -1.57]

    with pytest.raises(RuntimeError) as error:
        hold_leader_arms_at_current_pose(
            {"leader_left": object()},
            gravity_compensation=False,
            read_positions=lambda _robot: measured,
            disable_gravity_compensation=lambda _robot: None,
            set_position_mode=lambda _robot: None,
            command_positions=lambda _robot, _positions: False,
            torque_enable=lambda *_args: pytest.fail(
                "torque must not be enabled"
            ),
        )

    message = str(error.value)
    assert "leader_left" in message
    assert repr(tuple(measured)) in message
```

- [ ] **Step 2: Run the diagnostic test and verify RED**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_current_pose_rearm.py::test_hold_leader_arms_reports_rejected_measured_positions
```

Expected: failure because the exception currently omits measured positions.

- [ ] **Step 3: Add positions to the rejection error**

```python
if command_positions(robot, positions) is False:
    raise RuntimeError(
        f"{name} refused current position goal; positions={positions!r}"
    )
```

- [ ] **Step 4: Run current-pose unit tests and verify GREEN**

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_current_pose_rearm.py
```

Expected: all current-pose unit tests pass.

- [ ] **Step 5: Replace the old fail-closed integration test with policy tests**

Add focused tests with a hold function that raises `RuntimeError("injected hold failure")`:

```python
def test_strict_hold_policy_fails_closed():
    recorder = load_recorder()
    calls = []

    def fail_hold(_robots, _gravity):
        raise RuntimeError("injected hold failure")

    prepared = recorder.prepare_current_pose_save_stop(
        object(),
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="strict",
        hold_leaders=fail_hold,
        stop_diagnostics=lambda _attempt: calls.append("stop_diagnostics"),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert not prepared
    assert "stop_diagnostics" not in calls
    assert ("force_no_save", "leader stop-pose hold failed") in calls
    assert any(
        item[0] == "log" and "strict" in item[1]
        for item in calls
    )


def test_best_effort_hold_policy_saves_after_hold_failure():
    recorder = load_recorder()
    calls = []
    attempt = object()

    def fail_hold(_robots, _gravity):
        raise RuntimeError("injected hold failure")

    prepared = recorder.prepare_current_pose_save_stop(
        attempt,
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="best-effort",
        hold_leaders=fail_hold,
        stop_diagnostics=lambda seen: calls.append(
            ("stop_diagnostics", seen)
        ),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert prepared
    assert ("stop_diagnostics", attempt) in calls
    assert not any(item[0] == "force_no_save" for item in calls)
    assert any(
        item[0] == "log"
        and "仍将保存" in item[1]
        and "未被机械锁定" in item[1]
        for item in calls
    )


def test_off_hold_policy_skips_hold_and_saves():
    recorder = load_recorder()
    calls = []
    attempt = object()

    prepared = recorder.prepare_current_pose_save_stop(
        attempt,
        robots={"leader_left": object()},
        gravity_compensation=False,
        leader_hold_policy="off",
        hold_leaders=lambda *_args: calls.append("hold"),
        stop_diagnostics=lambda seen: calls.append(
            ("stop_diagnostics", seen)
        ),
        force_no_save=lambda reason: calls.append(("force_no_save", reason)),
        logger=lambda message: calls.append(("log", message)),
    )

    assert prepared
    assert "hold" not in calls
    assert ("stop_diagnostics", attempt) in calls
    assert not any(item[0] == "force_no_save" for item in calls)
    assert any(
        item[0] == "log" and "off" in item[1] and "仍将保存" in item[1]
        for item in calls
    )


@pytest.mark.parametrize("policy", ["", "unknown", None])
def test_current_pose_save_stop_rejects_invalid_hold_policy(policy):
    with pytest.raises(ValueError, match="leader_hold_policy"):
        recorder.prepare_current_pose_save_stop(
            object(),
            robots={},
            gravity_compensation=False,
            leader_hold_policy=policy,
            force_no_save=lambda _reason: None,
        )
```

Import `pytest`; no ROS or robot object may be created.

- [ ] **Step 6: Run the new policy tests and verify RED**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_current_pose_recorder_integration.py -k "hold_policy"
```

Expected: failure because `prepare_current_pose_save_stop` does not accept `leader_hold_policy`.

- [ ] **Step 7: Implement the three policy modes**

Update the signature and behavior:

```python
def prepare_current_pose_save_stop(
    attempt,
    *,
    robots: Dict[str, object],
    gravity_compensation: bool,
    force_no_save,
    leader_hold_policy: str = "best-effort",
    hold_leaders=hold_leaders_for_current_pose_rearm,
    stop_diagnostics=stop_diagnostic_worker,
    logger=print,
) -> bool:
    """Apply the configured Leader hold policy before saving."""
    valid_policies = {"strict", "best-effort", "off"}
    if leader_hold_policy not in valid_policies:
        raise ValueError(
            "leader_hold_policy must be one of: strict, best-effort, off"
        )

    if leader_hold_policy == "off":
        logger(
            "[current-pose hold] 已按 off 策略跳过 Leader 锁定；"
            "Leader 未被机械锁定，episode 仍将保存。"
        )
    else:
        try:
            hold_leaders(robots, gravity_compensation)
        except Exception as exc:
            if leader_hold_policy == "strict":
                logger(
                    "[current-pose hold] Leader 锁定失败，strict 策略将"
                    f"不保存并进入安全清理: {exc}"
                )
                force_no_save("leader stop-pose hold failed")
                return False
            logger(
                "[current-pose hold] 警告：Leader 锁定失败；Leader 未被"
                f"机械锁定，episode 仍将保存: {exc}"
            )

    stop_diagnostics(attempt)
    logger(
        "\n[b键] 已停止采集；follower 保持最后位置，"
        "episode 已准备交给后台保存。"
    )
    return True
```

- [ ] **Step 8: Run policy integration tests and commit**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_current_pose_rearm.py \
  tests/test_current_pose_recorder_integration.py
git add \
  aloha/current_pose_rearm.py \
  scripts/record_episodes_copy.py \
  tests/test_current_pose_rearm.py \
  tests/test_current_pose_recorder_integration.py
git commit -m "fix: make leader hold failure nonfatal by default"
```

Expected: focused tests pass; default behavior is `best-effort`, with `strict` preserving fail-closed and `off` skipping hold.

### Task 4: Wire CLI defaults through the recorder

**Files:**
- Modify: `tests/test_local_pedal.py`
- Modify: `tests/test_current_pose_recorder_integration.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Write failing CLI/source-wiring tests**

Add source assertions for the new arguments and propagation:

```python
def test_recorder_wires_pedal_debounce_option():
    source = RECORDER.read_text(encoding="utf-8")

    assert '"--pedal-debounce-seconds"' in source
    assert 'default=1.0' in source
    assert 'debounce_seconds=' in source


def test_recorder_wires_leader_hold_policy_option():
    source = RECORDER.read_text(encoding="utf-8")

    assert '"--leader-hold-policy"' in source
    assert 'choices=("strict", "best-effort", "off")' in source
    assert 'default="best-effort"' in source
    assert "leader_hold_policy=leader_hold_policy" in source
```

- [ ] **Step 2: Run the wiring tests and verify RED**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_local_pedal.py::test_recorder_wires_pedal_debounce_option \
  tests/test_current_pose_recorder_integration.py::test_recorder_wires_leader_hold_policy_option
```

Expected: failure because neither CLI option exists.

- [ ] **Step 3: Add and validate CLI arguments**

Add:

```python
parser.add_argument(
    "--pedal-debounce-seconds",
    type=float,
    default=1.0,
    help=(
        "Minimum interval between accepted local PCsensor presses. "
        "Default: 1.0 seconds."
    ),
)
parser.add_argument(
    "--leader-hold-policy",
    choices=("strict", "best-effort", "off"),
    default="best-effort",
    help=(
        "Current-pose Leader hold behavior: strict aborts saving on hold "
        "failure; best-effort warns and saves; off skips the hold."
    ),
)
```

In `main`, validate `pedal_debounce_seconds >= 0`, print both resolved settings, pass the debounce value into `FootPedalListener`, pass the policy into `capture_one_episode`, and pass it from `capture_one_episode` into `prepare_current_pose_save_stop`.

- [ ] **Step 4: Run focused tests and commit**

```bash
python3 -m pytest -q -p no:cacheprovider \
  tests/test_local_pedal.py \
  tests/test_current_pose_recorder_integration.py
git add \
  scripts/record_episodes_copy.py \
  tests/test_local_pedal.py \
  tests/test_current_pose_recorder_integration.py
git commit -m "feat: expose pedal and leader hold controls"
```

Expected: both focused files pass and the source contains complete argument propagation.

### Task 5: Update repository documentation

**Files:**
- Modify: `README.md`

- [ ] **Step 1: Preview the current collection instructions**

```bash
sed -n '100,310p' README.md
```

Expected: current `--start-trigger b`, video encoder, current-pose, and HOME compatibility instructions are visible.

- [ ] **Step 2: Update the recommended command and safety notes**

Document this command:

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b \
  --video-encoder nvenc \
  --leader-hold-policy best-effort \
  --pedal-debounce-seconds 1.0
```

Also document:

- `best-effort` is the default and saves after a rejected Leader hold;
- `--leader-hold-policy off` fully bypasses Leader current-pose holding;
- `strict` preserves fail-closed behavior;
- with `best-effort` failure or `off`, Leader remains free and the operator must keep clear while follower stays at its last commanded pose;
- `--return-home-between-episodes` remains unchanged;
- accepted and dropped pedal messages are normal diagnostics.

- [ ] **Step 3: Validate and commit README**

```bash
git diff --check
rg -n "leader-hold-policy|pedal-debounce-seconds|return-home-between-episodes" README.md
git add README.md
git commit -m "docs: explain pedal debounce and leader hold modes"
```

Expected: no whitespace errors and all new modes are discoverable.

### Task 6: Run complete offline verification and integrate into `hxz`

**Files:**
- Verify all changed project files.

- [ ] **Step 1: Run syntax compilation**

```bash
python3 -m py_compile \
  aloha/local_pedal.py \
  aloha/current_pose_rearm.py \
  scripts/record_episodes_copy.py
```

Expected: exit code 0.

- [ ] **Step 2: Run the complete suite in a disposable container**

```bash
docker run --rm --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0/.worktrees/pedal-leader-hold:/root/interbotix_ws/src/aloha:ro \
  lyl472324464/robot:aloha-2.0 \
  bash -lc 'source /opt/ros/humble/setup.bash &&
    source /root/interbotix_ws/install/setup.bash &&
    cd /root/interbotix_ws/src/aloha &&
    python3 -m pytest -q -p no:cacheprovider tests'
```

Expected: zero failures. Save full output under the local task artifact directory and report only the count and warnings.

- [ ] **Step 3: Audit the branch diff against the design**

```bash
git diff --check hxz...HEAD
git diff --stat hxz...HEAD
git log --oneline hxz..HEAD
```

Expected: only the planned source, tests, and README changed; no configuration, dataset, device, or runtime files changed.

- [ ] **Step 4: Fast-forward `hxz`**

```bash
cd /home/eii/aloha-2.0
git status --short
git merge --ff-only feature/pedal-leader-hold
```

Expected: clean pre-merge status and a fast-forward merge.

- [ ] **Step 5: Re-run the complete suite from `hxz`**

Use the same disposable Docker command with `/home/eii/aloha-2.0` mounted read-only.

Expected: zero failures on the integrated branch.

### Task 7: Update the Obsidian runbook after code verification

**Files:**
- Modify: `/home/eii/Documents/Notes/openpi0.5-rtc-reward-learning/10_Runbooks/103 ALOHA 数据采集、检查与上传操作手册_2026-07-27.md`

- [ ] **Step 1: Re-read vault instructions and preview the target note**

```bash
sed -n '1,260p' /home/eii/Documents/Notes/openpi0.5-rtc-reward-learning/AGENTS.md
sed -n '1,360p' '/home/eii/Documents/Notes/openpi0.5-rtc-reward-learning/10_Runbooks/103 ALOHA 数据采集、检查与上传操作手册_2026-07-27.md'
```

Expected: vault-local rules and the current collection procedure are known before editing.

- [ ] **Step 2: Create a timestamped backup and patch the note**

Insert the following operational content in the collection section, adapting
only the heading level to the surrounding note:

````markdown
#### 推荐启动参数（当前位姿连续采集）

```bash
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b \
  --video-encoder nvenc \
  --leader-hold-policy best-effort \
  --pedal-debounce-seconds 1.0
```

- `best-effort` 是默认策略：停止采集时先尝试锁定 Leader；如果 SDK
  拒绝当前位姿，程序会打印警告，但本条 episode 仍交给后台保存。
- `--leader-hold-policy off` 完全跳过 Leader 当前位姿锁定，适合明确需要
  绕过严格锁定时使用。
- `--leader-hold-policy strict` 保留旧的失败关闭行为：Leader 锁定失败时
  本条数据不保存。
- 在 `best-effort` 锁定失败或 `off` 模式下，Leader 没有机械锁定；
  Follower 停在最后命令位置。操作员必须控制 Leader 并与机械臂保持安全距离。
- `--return-home-between-episodes` 仍使用原有每条 accepted episode 后回
  HOME 的兼容流程，不走当前位姿 Leader 锁定策略。
- 本地脚踏板默认使用 1.0 秒防抖。正常日志包括
  `[foot-pedal] 接受一次按下触发`；硬件在窗口内重复发码时会出现
  `[foot-pedal] 丢弃防抖窗口内的重复触发`，被丢弃事件不会改变采集状态。

自动测试只验证纯软件逻辑，不会启动 ROS、使能力矩或移动真机。部署后仍需
操作员完成一次真机验收：单踩开始、单踩停止、确认后台保存完成，再执行
Leader 双夹爪开到合手势进入下一条采集。
````

Replace the test-evidence sentence with the exact final pytest count and warning
count observed in Task 6; do not predict the numbers before the run.

- [ ] **Step 3: Validate the knowledge-base change**

```bash
rg -n "leader-hold-policy|pedal-debounce-seconds|best-effort|严格|HOME|真机" \
  '/home/eii/Documents/Notes/openpi0.5-rtc-reward-learning/10_Runbooks/103 ALOHA 数据采集、检查与上传操作手册_2026-07-27.md'
```

Expected: all operational and safety concepts are present. Mathematical-note validation is skipped because no mathematical content changed.

### Task 8: Final verification and worktree cleanup

**Files:**
- Verify: `/home/eii/aloha-2.0`
- Remove after verification: `/home/eii/aloha-2.0/.worktrees/pedal-leader-hold`

- [ ] **Step 1: Capture final repository evidence**

```bash
cd /home/eii/aloha-2.0
git branch --show-current
git status --short --branch
git log -6 --oneline
```

Expected: `hxz`, clean status, implementation and documentation commits visible.

- [ ] **Step 2: Preview and remove only the completed feature worktree**

```bash
git worktree list
git worktree remove .worktrees/pedal-leader-hold
git worktree list
```

Expected: only `/home/eii/aloha-2.0/.worktrees/pedal-leader-hold` is removed. The unrelated existing `async-save-rearm` worktree is untouched.

- [ ] **Step 3: Delete only the merged temporary branch**

```bash
git branch --merged hxz
git branch -d feature/pedal-leader-hold
```

Expected: the merged feature branch is deleted; `hxz` and unrelated branches remain.

- [ ] **Step 4: Notify the operator for real-robot acceptance**

Report:

- exact `hxz` commit hashes;
- full automated test count and any warnings;
- no ROS/container/robot action was performed;
- knowledge-base note and backup path;
- the exact recommended command;
- the expected one-trigger pedal logs;
- the manual acceptance sequence for start, stop, background save, and next-episode rearm.
