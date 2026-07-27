# Continuous Episode Recording Design

**Date:** 2026-07-27
**Branch:** `hxz`
**Status:** Approved for implementation planning

## Goal

Keep `record_episodes_copy.py` running after a normal foot-pedal `b` save so
operators can record multiple numbered episodes in one process. A successful
save advances to the next available episode index and waits for the next `b`.
Explicit stop commands remain responsible for ending the process.

## Selected Approach

Use a process-level continuous session coordinator around the existing
single-episode capture function.

The trigger socket, foot-pedal listener, and keyboard listener remain alive for
the whole process. Each session iteration invokes the existing
`capture_one_episode()` boundary, including its camera validation, fresh
buffers, temporary artifacts, HDF5/MP4 validation, and robot cleanup. This
avoids a large refactor of the robot and ROS lifecycle while removing the
current process exit after a normal `b` save.

Each completed episode may briefly recreate its capture environment before the
next episode becomes ready. The process must print the new episode name and an
explicit message when it is waiting for the next `b`.

## Input Semantics

| Input | Recording result | Sleep | Process result |
| --- | --- | --- | --- |
| First `b` | Start the current episode | No | Continue |
| Second `b` | Return to start and save | No | Advance index and wait for `b` |
| `d` | Discard the current attempt | No | Reuse the same index and wait for `b` |
| `m` | Save the current episode | Yes | Exit |
| `s` | Discard the current episode | Yes | Exit |
| `r` | Save the current episode | No | Exit |

`b` must no longer share the process-level `STOP_AND_SAVE_EVENT` used by `m`
and `r`. A normal pedal save is an episode transition, not a process stop.

## Trigger State Machine

Add `RecordingTriggerController.complete_save()` for the successful normal
save transition:

```text
WAITING_FOR_B
  -> b
RECORDING
  -> b
RETURNING_TO_SAVE
  -> return succeeds
  -> all episode files save and validate
  -> complete_save()
WAITING_FOR_B
```

`complete_save()` is valid only in `RETURNING_TO_SAVE` and only when neither
process-stop event is set. It clears `recording_started` and `return_to_start`,
then changes the phase to `WAITING_FOR_B`. If a concurrent `s`, `m`, or `r`
wins the shared command lock, `complete_save()` returns false and the session
must exit instead of opening another episode.

Extra `b` events received during `RETURNING_TO_SAVE` remain ignored. They must
not automatically start the next episode.

## Successful Save Boundary

`capture_one_episode()` uses a local `continue_session_after_save` flag that is
false by default. It becomes true only after:

1. return-to-start completes;
2. HDF5 and all four MP4 outputs finish writing;
3. saved data validation succeeds;
4. the diagnostic artifact, when enabled, commits successfully.

The function skips final sleep only when that flag is true. Any exception or
partial save keeps the flag false, so normal fail-closed cleanup and final
sleep remain available. A successful normal `b` save returns `OK`; `m` and `r`
continue to return `ABORT_SAVE`, and `s` returns `ABORT_NO_SAVE`.

After `OK`, the outer coordinator calls `complete_save()`. Only a successful
state reset permits allocation of the next episode and another capture
iteration.

## Episode Numbering

The initial index is selected as follows:

- without `--episode_idx`, use the current directory's next available index;
- with `--episode_idx N`, begin with `N` after the existing overwrite check.

After each successful normal `b` save, search upward from `current_index + 1`
and choose the first index for which neither `episode_N/` nor legacy
`episode_N.hdf5` exists. Existing indices are logged and skipped; they are
never overwritten automatically.

`d` does not change the index. `m` and `r` save the current index and exit, so
they do not allocate a successor. An index advances only after the preceding
episode has been fully saved and validated.

## Failure Handling

- Return, mode, torque, or gravity-compensation failure remains fail-closed and
  does not open a new episode.
- HDF5, MP4, or diagnostic commit failure exits through cleanup and does not
  advance the index.
- A failed `complete_save()` indicates a stop command or invalid state won the
  race; the process exits instead of waiting for another `b`.
- A collision discovered before capture selects another unused index without
  prompting or deleting data.
- The listener threads are joined only on final process exit, not between
  episodes.

## Testing

Automated tests must cover:

1. a normal `b` stop does not set process-level save or no-save events;
2. `complete_save()` resets `RETURNING_TO_SAVE` to `WAITING_FOR_B`;
3. `complete_save()` fails when a process-stop event wins;
4. extra `b` events during save are ignored;
5. successful saves advance sequentially;
6. occupied successor indices are skipped without overwrite permission;
7. `d` retains the current index;
8. `m`, `s`, and `r` retain their existing exit semantics;
9. save or validation failure does not advance the index or continue;
10. the full existing recorder test suite still passes.

Real-hardware verification is separate from automated tests. It must confirm:

1. pedal `b` starts an episode;
2. the next `b` returns, saves, and reaches the next waiting state;
3. a later `b` starts the next numbered episode;
4. `s` safely ends the resident process.

## Non-Goals

- No shell supervisor or automatic process relaunch.
- No redesign of the remote foot-pedal transport.
- No change to `d` return motion or saved data format.
- No automatic overwrite of existing episodes.
- No automatic recorder start or robot movement during implementation.
