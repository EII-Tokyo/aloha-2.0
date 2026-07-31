# Ignore Locked Pedal and Empty Episode Design

## Problem

`complete_save_handoff()` currently changes the recording trigger back to
`WAITING_FOR_B` before the next episode has completed HOME/current-pose rearm
and camera validation. A pedal press while the leaders are still locked is
therefore remembered as the next recording start. The operator's first press
after the recorder reports ready is then interpreted as stop, so the collection
loop can finish before appending one action. The empty payload reaches the
background worker and later raises `cannot save an episode with no actions`.

## State-machine change

Add `RecordingPhase.PREPARING`. A new controller starts in `PREPARING`, and a
normal save handoff returns it to `PREPARING` rather than directly to
`WAITING_FOR_B`. While preparing, `b` returns `TriggerResult.NOT_READY` without
setting any event.

After HOME/rearm and camera validation have succeeded, the recorder calls
`complete_preparation()`. In pedal mode this enters `WAITING_FOR_B`; in gripper
mode it enters `RECORDING` and sets the existing recording-start event.

## First-sample gate

The controller tracks whether the current attempt has appended an action.
`mark_sample_recorded()` is called immediately after the collection loop appends
its first action. A stop press received in `RECORDING` before that point returns
`TriggerResult.NO_SAMPLES` and changes no events or phase. This closes the short
race between accepting a start press and writing the first sample.

The sample flag is cleared on each new recording, save handoff, and retry.

## Foreground invariant

Before constructing or submitting an `EpisodeSavePayload`, the recorder checks
that actions are non-empty. An unexpected violation is rejected synchronously,
the staging directory remains owned by the current frame for cleanup, and the
session follows safe no-save cleanup. The serialization-layer validation remains
unchanged so direct invalid callers still fail loudly.

## Operator behavior

- Pressing the pedal during HOME, locked-current-pose rearm, or camera checks
  prints a not-ready message and has no later effect.
- After the ready prompt, the first accepted press starts recording.
- A second press before the first action exists is ignored with a short message.
- Valid recordings keep the existing save, retry, and safe-sleep behavior.

