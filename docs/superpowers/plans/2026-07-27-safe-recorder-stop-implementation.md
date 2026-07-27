# Safe Recorder Stop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `s` stop without saving, run the existing sleep cleanup, and exit even when the recorder main thread is blocked, while making a second `Ctrl+C` safely escalate.

**Architecture:** Add a ROS-independent stop coordinator that owns the two-phase signal semantics and accepts an injected main-thread interrupter for deterministic tests. Wire `s` and SIGINT through it; allow `KeyboardInterrupt` to unwind `capture_one_episode()` and suppress it only at the top-level entry point after cleanup.

**Tech Stack:** Python 3 standard library (`_thread`, `signal`, `threading`), pytest, existing recorder events and cleanup.

---

### Task 1: Stop coordinator

**Files:**
- Create: `aloha/safe_stop.py`
- Create: `tests/test_safe_stop.py`

- [ ] Write failing tests proving the first SIGINT sets no-save without raising,
  the second SIGINT raises `KeyboardInterrupt`, and `request_from_s()` clears
  skip-sleep before invoking the injected main-thread interrupter.
- [ ] Run `python3 -m pytest -q tests/test_safe_stop.py` and verify RED because
  `aloha.safe_stop` does not exist.
- [ ] Implement `SafeStopController` with a lock, explicit events, logger, and
  injected `interrupt_main`.
- [ ] Run the focused tests and verify GREEN.
- [ ] Commit with `feat: add two-phase recorder stop`.

### Task 2: Recorder integration

**Files:**
- Modify: `scripts/record_episodes_copy.py`
- Modify: `tests/test_safe_stop.py`

- [ ] Add failing source-contract tests proving `s` routes through
  `request_from_s()`, no longer sets `SKIP_SLEEP_EVENT`, SIGINT routes through
  the coordinator, and top-level catches `KeyboardInterrupt`.
- [ ] Verify RED.
- [ ] Instantiate the coordinator with the existing global events, route the
  signal handler and `s` branch through it, and catch `KeyboardInterrupt`
  around `main(vars(parser.parse_args()))`.
- [ ] Update hotkey text and function documentation so `s` means no-save plus
  sleep.
- [ ] Run focused tests, full tests, and Python compilation.
- [ ] Commit with `fix: make recorder stop unwind safely`.

### Task 3: Documentation and verification

**Files:**
- Modify: `README.md`

- [ ] Document the approved `s`, `m`, `r`, and two-stage `Ctrl+C` behavior.
- [ ] Run `git diff --check`, all tests, compilation, and a coordinator
  simulation that verifies one `s` request produces one interrupt and leaves
  skip-sleep clear.
- [ ] Verify the recorder remains stopped, the ROS robot runtime remains
  active, and the PCsensor stable path still resolves inside the container.
- [ ] Commit with `docs: explain safe recorder stop`.
