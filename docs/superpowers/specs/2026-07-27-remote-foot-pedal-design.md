# 101 → 103 Remote Foot Pedal Design

> Superseded on 2026-07-27 by
> `2026-07-27-local-103-foot-pedal-design.md` after physical inspection
> confirmed that the PCsensor foot switch is connected directly to machine
> 103, not machine 101.

## Purpose

Allow a USB foot pedal physically connected to machine 101 to control an
already-running ALOHA recording process in the `aloha2-collect` container on
machine 103.

With `--start-trigger b`, one pedal press starts writing the episode and the
next press ends the episode, saves it, and starts the existing return-to-start
flow.

## Confirmed environment

- Machine 101 can SSH to machine 103 as `eii` without a password.
- Machine 103 can reach machine 101 only through the explicit
  `192.168.1.101` address.
- The pedal emits the Linux `KEY_B` key and can type `b` in a local text field
  on machine 101.
- Machine 101 exposes two identical Logitech `046d:c548` keyboard receivers.
  Their stable physical paths differ, but the pedal receiver cannot be selected
  safely until a short physical identification step is performed.
- The recording process currently reads a TTY. Input typed on machine 101 does
  not enter a recording process that was started in another TTY on machine 103.
- Machine 101 user `eii` has passwordless sudo. No sudo credential is stored.

## Goals

1. Read only `KEY_B` press events from the enrolled pedal device on machine
   101.
2. Forward events over the existing SSH trust path without opening a new
   network port.
3. Deliver remote and local-keyboard triggers to one serialized handler in
   `record_episodes_copy.py`.
4. Ignore key release and auto-repeat events and debounce physical bounce.
5. Reconnect automatically after SSH or container interruption without replaying
   old pedal presses.
6. Provide observable status and actionable errors without placing secrets in
   logs.
7. Preserve the existing `m`, `s`, `r`, Ctrl+C, gripper-trigger, save, and
   return-to-start behavior.

## Non-goals

- Remotely starting or stopping the robot, ROS launch, Docker, or the recording
  process.
- Exposing an HTTP, TCP, or UDP service.
- Forwarding arbitrary keyboard input or shell commands.
- Automatically selecting between indistinguishable USB receivers without a
  physical identification press.
- Performing real robot motion during automated tests.

## Architecture

```text
machine 101
  USB pedal
    -> evdev reader (one enrolled /dev/input/by-path device)
    -> KEY_B press filter and monotonic debounce
    -> supervised persistent SSH transport
         |
         | ssh -T, fixed remote command, line protocol
         v
machine 103
  docker exec -i aloha2-collect
    -> trigger sender inside the container
    -> Unix-domain socket, mode 0600
         |
         v
  record_episodes_copy.py
    -> serialized control-key handler
    -> existing RECORDING_STARTED_EVENT / STOP_AND_SAVE_EVENT flow
```

No component listens on a network socket. SSH remains the only host-to-host
transport.

## Components

### Shared trigger protocol

A small dependency-free module owns:

- the accepted command set (`b` only for remote transport);
- newline-delimited command parsing with a bounded input size;
- a Unix-domain socket server;
- a client/stream mode used by `docker exec -i`;
- socket lifecycle cleanup.

The server creates the socket with mode `0600`. Invalid, oversized, or partial
commands are rejected and logged without affecting recording state.

### Recording integration

`record_episodes_copy.py` gains a single locked control-key handler. Both the
existing TTY listener and the Unix-socket listener call this handler.

The handler preserves current semantics:

- before recording, `b` starts only when `--start-trigger b` is active;
- while recording, `b` sets the existing return/save/skip-sleep events;
- after the stop transition, additional commands are ignored;
- simultaneous local and remote commands are serialized by a lock.

The socket listener starts only for the lifetime of `main()` and always removes
its socket during shutdown.

### Machine 101 relay

The relay uses Python `evdev` and accepts exactly one enrolled device path. It:

- accepts `EV_KEY`, one configured event code, and value `1` only;
- ignores release (`0`) and repeat (`2`);
- applies a configurable monotonic debounce, defaulting to 400 ms;
- writes one `b` line to a persistent SSH subprocess;
- discards the event if the transport is unavailable;
- restarts the transport with bounded exponential backoff;
- never queues or replays historical presses.

The SSH destination and fixed remote command are configuration values, not
shell fragments assembled from pedal input. The event code defaults to
`KEY_B` for keyboard-style pedals. Physical inspection on machine 101 showed
that the installed pedal reports `BTN_LEFT` (272) from its mouse interface, so
that deployment configures both the stable mouse event path and code 272.

### Device enrollment and permissions

An installation script on machine 101:

1. installs a narrowly-scoped udev rule for the known keyboard receiver;
2. installs the relay and a systemd unit;
3. leaves forwarding disabled until the pedal is enrolled;
4. provides a bounded identification command that waits for one `KEY_B` press
   and records the stable `/dev/input/by-path/...event-kbd` path;
5. enables and starts the service only after a unique device was identified.

The identification step is the first part of the final physical acceptance
test. It never forwards the enrollment press to the robot recorder. Ordinary
keyboard input cannot control recording after enrollment because only the
selected physical path is opened.

## Failure behavior

- **Recorder absent:** the sender returns an explicit unavailable status; the
  relay drops the press and continues reconnecting.
- **SSH disconnected:** the current press is dropped. No buffered press is sent
  after reconnection.
- **Container restarted:** the fixed remote command exits; the relay reconnects
  after the container and socket return.
- **Socket already exists:** the recorder removes it only when no live server is
  accepting connections; otherwise startup fails instead of stealing control.
- **Device unplugged:** the relay closes the device, reports the condition, and
  retries the enrolled stable path.
- **Duplicate/bounced input:** release, repeat, and presses inside the debounce
  interval are ignored.

## Testing strategy

Tests are written before implementation and run without ROS or robot hardware.

1. Unit tests cover command framing, filtering, debounce, dropped-event
   behavior, and backoff.
