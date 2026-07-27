# Persistent Recorder Keyboard Listener Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep the recorder keyboard listener available after the second `b` so `s` can still request a no-save safe shutdown.

**Architecture:** Separate episode-stop events from a new process-lifetime `PROGRAM_EXIT_EVENT`. Make `s` wake the main thread only once, and let the main function stop and join the keyboard listener in a `finally` block.

**Tech Stack:** Python 3.10, `threading.Event`, POSIX signals and `termios`, pytest

---

### Task 1: Make `s` wake-up idempotent

**Files:**
- Modify: `tests/test_safe_stop.py`
- Modify: `aloha/safe_stop.py`

- [ ] **Step 1: Write the failing test**

Extend `test_s_requests_main_thread_interrupt_without_skipping_sleep` to call
`request_from_s()` twice and assert `interrupts == ["interrupt"]`.

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_safe_stop.py::test_s_requests_main_thread_interrupt_without_skipping_sleep
```

Expected: FAIL because the current controller sends two interrupts.

- [ ] **Step 3: Add the minimal guard**

Add an `_s_interrupt_sent` flag protected by the existing lock. The first `s`
sets no-save, clears skip-sleep and sends the wake-up signal. Later `s` calls log
that shutdown is already in progress and return without sending another signal.

- [ ] **Step 4: Run the focused test and verify GREEN**

Run the same pytest command and expect one passing test.

### Task 2: Keep the keyboard listener alive until process exit

**Files:**
- Modify: `tests/test_safe_stop.py`
- Modify: `scripts/record_episodes_copy.py`

- [ ] **Step 1: Write the failing source-contract tests**

Assert that the recorder defines and clears `PROGRAM_EXIT_EVENT`, uses
`while not PROGRAM_EXIT_EVENT.is_set():`, contains no `break` in any individual
`m`, `s`, `r`, or `b` key branch, and sets the exit event plus joins `kb_thread`
inside a `finally` block.

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m pytest -q tests/test_safe_stop.py
```

Expected: FAIL because the existing listener exits on episode-stop events and
does not have a program-lifetime event.

- [ ] **Step 3: Implement the listener lifecycle**

Define `PROGRAM_EXIT_EVENT`, clear it during `main()` initialization, and change
the keyboard loop condition to use only that event. Remove command-level
`break` statements. Wrap the capture loop in `try/finally`; in `finally`, set
`PROGRAM_EXIT_EVENT`, join `kb_thread` with a bounded timeout, and warn if it
remains alive.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run:

```bash
python3 -m pytest -q tests/test_safe_stop.py
```

Expected: all safe-stop tests pass.

### Task 3: Verify and document the finished behavior

**Files:**
- Modify: `README.md`

- [ ] **Step 1: Update operator documentation**

State that the keyboard listener remains active during return/save/sleep
finalization, repeated `s` is ignored after the first safe-stop request, and the
new behavior applies only after restarting the recorder.

- [ ] **Step 2: Run complete offline verification**

Run:

```bash
python3 -m pytest -q tests
python3 -m py_compile aloha/safe_stop.py scripts/record_episodes_copy.py
```

Expected: all tests pass and compilation exits zero.

- [ ] **Step 3: Inspect final state**

Run:

```bash
git diff --check
git status --short
git diff --stat
```

Expected: only the design, plan, tests, safe-stop module, recorder script, and
README are changed; no credentials or runtime data are present.

- [ ] **Step 4: Commit locally on `hxz`**

Commit the implementation with a Conventional Commit message. Do not push and
do not restart or terminate the active recorder.
