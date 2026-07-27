# Persistent Recorder Keyboard Listener Design

## Goal

Keep the terminal keyboard listener alive for the full recorder process lifetime so
that `s` remains available after the second `b`, while preserving safe robot sleep
cleanup and restoring terminal settings on every normal or interrupted exit.

## State ownership

Recording events continue to describe the current episode:

- `RECORDING_STARTED_EVENT`: episode sampling has started.
- `RETURN_TO_START_EVENT`: the second `b` requested the controlled return motion.
- `STOP_AND_SAVE_EVENT`: sampling ends and the episode should be saved.
- `STOP_NO_SAVE_EVENT`: the current run must unwind without saving.
- `SKIP_SLEEP_EVENT`: an explicit `r` request skips sleep.

A new `PROGRAM_EXIT_EVENT` owns the keyboard thread lifetime. Episode stop events
must not terminate the keyboard listener. The main function sets
`PROGRAM_EXIT_EVENT` only while leaving its outer recording context, then joins the
listener so its `termios` cleanup completes before Python exits.

`SafeStopController` also owns a cleanup phase. Before robot sleep cleanup starts,
the controller accepts one `s` request and makes no-save authoritative over a
pending save. Once cleanup has started, `s` becomes a no-op so it cannot interrupt
the blocking sleep subprocess. Wake-up authorization and signal sending share the
same lock as `begin_cleanup()`, so cleanup cannot overtake an already accepted `s`.

## Command semantics

- `b` starts sampling or requests the return-and-save transition. The listener
  remains alive after either transition.
- `m` requests save and sleep unless no-save or cleanup already owns the run.
- `r` requests save without sleep unless no-save or cleanup already owns the run.
- `s` requests no-save shutdown, clears `SKIP_SLEEP_EVENT`, and sends one real
  `SIGINT` to wake or unwind the main thread. Repeated `s` input is idempotent and
  must not interrupt the sleep cleanup a second time. During cleanup, even the
  first `s` is ignored because it is too late to cancel a completed save safely.
- Ctrl+C keeps the existing two-phase behavior: first requests no-save sleep;
  second raises `KeyboardInterrupt` to unwind a blocked main thread.

If `s` arrives after a second `b` but before cleanup, no-save clears the pending
save and dominates even if both stop events race. Its `KeyboardInterrupt` unwinds
the current return/pre-save/save path through `capture_one_episode`'s `finally`,
which performs the existing safe sleep cleanup. This change does not forcibly kill
threads or robot processes.

## Failure handling

The listener polls the terminal with a bounded timeout, so program exit wakes it
without injecting terminal input. Its `finally` always restores the original TTY
attributes. Main joins it with a bounded timeout and emits a warning if cleanup
does not finish.

This change does not restart the recorder or alter the already-running Python
process; it applies on the next launch.

## Testing

Tests must prove:

1. an `s` request sends exactly one wake-up signal even when repeated;
2. no-save cancels a pending save and later save commands cannot override it;
3. cleanup waits until an already-authorized `s` wake-up has been sent;
4. `s` during cleanup does not interrupt sleep;
5. a real PTY supplies multiple keys, remains alive after them, and has its
   termios state restored on exit;
6. the listener is governed only by `PROGRAM_EXIT_EVENT`;
7. main sets the program-exit event and joins the listener in `finally`;
8. existing trigger, local pedal, remote socket, and two-phase stop tests remain
   green.
