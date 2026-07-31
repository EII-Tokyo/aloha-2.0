# One-Command ALOHA Data Collection Design

## Context

Machine 103 currently requires three manual steps before an operator can
collect data:

1. start the `aloha2-collect` Docker container;
2. enter the container and run
   `ros2 launch aloha aloha_bringup.launch.py robot:=aloha_stationary`;
3. open another interactive terminal and run
   `scripts/record_episodes_copy.py`.

This is slow to repeat and makes it easy to use the wrong container flags,
forget ROS environment setup, start a second bringup or recorder, or begin
recording before every arm and camera is ready.

The existing `scripts/auto_record.sh` is not an appropriate entry point. It
targets the older `record_episodes.py`, does not manage Docker or ROS bringup,
and does not verify hardware readiness. The existing `scripts/docker_guard.sh`
manages container lifecycle only, defaults to a different container name, and
contains recovery operations that are intentionally outside the normal
collection path.

## Goal

Provide one host-side command that leaves the operator in the foreground
interactive recorder, ready to trigger collection:

```bash
cd /home/eii/aloha-2.0
./scripts/collect.sh
```

The command must safely create or reuse the Docker and ROS runtime, reject
ambiguous or conflicting states, verify the expected robot and camera data
flows, and preserve the recorder's existing keyboard and safe-sleep behavior.

## Confirmed Operator Experience

The no-argument command uses:

- task name: `aloha_stationary`;
- robot configuration: `aloha_stationary`;
- start trigger: `b`;
- video encoder: `nvenc`;
- leader hold policy: `best-effort`;
- pedal debounce: `1.0` second.

The final foreground command is equivalent to:

```bash
python3 scripts/record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b \
  --video-encoder nvenc \
  --leader-hold-policy best-effort \
  --pedal-debounce-seconds 1.0
```

The current terminal remains attached to the recorder so its `b`, `d`, `s`,
`m`, `r`, and `Ctrl+C` behavior is unchanged. After the recorder completes its
safe shutdown, the container and ROS bringup remain running for fast reuse.

## Non-Goals

- Reimplement robot initialization, health monitoring, recording, safe-sleep,
  or shutdown policy in shell.
- Automatically kill duplicate processes, remove containers, restart Docker,
  recover USB devices, or force-stop robot processes.
- Replace the existing manual procedure as a diagnostic fallback.
- Add a desktop shortcut, web UI, system service, Docker Compose deployment, or
  tmux dependency.
- Change recorder defaults or behavior outside this launcher.

## Components

### `scripts/collect.sh`

This is the only operator-facing entry point. It owns:

- host prerequisite checks;
- a non-blocking single-instance lock;
- container discovery, validation, creation, and reuse;
- bringup process discovery and startup;
- invoking the ROS readiness checker;
- duplicate-recorder detection;
- foreground `docker exec -it` of the recorder;
- structured status and diagnostic output.

It does not publish ROS messages or call robot services.

### `scripts/check_collect_ready.py`

This helper runs inside the container after sourcing the ROS and Interbotix
workspace environments. It performs read-only ROS graph and subscription
checks.

It verifies the four arm driver nodes:

```text
/leader_left/xs_sdk
/leader_right/xs_sdk
/follower_left/xs_sdk
/follower_right/xs_sdk
```

It verifies the four camera nodes:

```text
/camera_high/camera
/camera_low/camera
/camera_wrist_left/camera
/camera_wrist_right/camera
```

It then waits for at least one valid message from each arm topic:

```text
/leader_left/joint_states
/leader_right/joint_states
/follower_left/joint_states
/follower_right/joint_states
```

and each camera topic:

```text
/camera_high/camera/color/image_raw
/camera_low/camera/color/image_raw
/camera_wrist_left/camera/color/image_raw
/camera_wrist_right/camera/color/image_raw
```

The helper only subscribes. It does not publish commands, modify torque, or
invoke Dynamixel services. The recorder's existing `RobotHealthMonitor` and
opening health gates remain the final robot safety checks.

## Container Contract

The canonical container is named `aloha2-collect` and uses:

- image `lyl472324464/robot:aloha-2.0`;
- 48 GiB memory limit;
- host networking;
- `/dev:/dev`;
- `/home/eii/aloha-2.0:/root/interbotix_ws/src/aloha`;
- privileged mode;
- NVIDIA runtime;
- `NVIDIA_VISIBLE_DEVICES=all`;
- `NVIDIA_DRIVER_CAPABILITIES=compute,utility,video`.

When the container does not exist, the launcher creates it detached with ROS
bringup as its main workload. This makes bringup output available through
`docker logs aloha2-collect` and makes a bringup exit visible as a stopped
container instead of leaving an idle container that appears healthy.

An already-running container created by the current manual workflow remains
compatible. The launcher validates its image, mount, network, memory,
privileged, and NVIDIA settings before reuse. A stopped, restarting, dead, or
misconfigured container is reported but is not removed or rebuilt
automatically.

Every non-interactive command executed through `docker exec` explicitly
sources:

```bash
source /opt/ros/humble/setup.bash
source /root/interbotix_ws/install/setup.bash
```

This is required because `docker exec` does not pass through the container
entrypoint and an unsourced `ros2` command fails to locate the installed ROS
CLI metadata.

## Startup State Machine

1. Acquire a host lock for the lifetime of the launcher and foreground
   recorder. A second launcher exits without changing state.
2. Validate Docker availability, project files, robot configuration, and
   command-line arguments.
3. Inspect `aloha2-collect`.
   - If absent, create it using the canonical container contract.
   - If running and compatible, reuse it.
   - If stopped, abnormal, or incompatible, fail closed.
4. Check for `record_episodes_copy.py` inside the container.
   - Exactly zero processes may continue.
   - One or more processes cause a failure that prints their PIDs and complete
     command lines.
5. Check ROS bringup.
   - One process with a complete or still-converging ROS graph may continue.
   - Zero bringup processes with no conflicting ROS graph starts bringup.
   - Multiple processes, or a partial stale graph without a valid bringup
     owner, fail closed.
6. Run the readiness helper with a default 120-second timeout.
7. Verify NVIDIA encoding inside the container using both `nvidia-smi` and a
   short FFmpeg synthetic-frame `h264_nvenc` probe. Failure blocks recorder
   startup because the confirmed default explicitly requires NVENC.
8. Run the recorder through foreground `docker exec -it`.
9. Return the recorder exit status without stopping ROS or the container.

The NVENC probe occurs before the recorder can begin robot opening motions.

## Readiness and Timing

The launcher does not use a fixed startup sleep.

During the 120-second readiness window it reports unresolved nodes and topics
at bounded intervals. The expected graph must be complete on two consecutive
polls before subscription readiness is accepted. The helper then waits for all
eight required data topics within the remaining timeout.

The local PCsensor foot pedal is optional at launcher level. A missing stable
device path produces a warning because keyboard `b` and the existing Unix
socket remain usable. Recorder-level pedal handling remains unchanged.

## Failure and Signal Policy

All ambiguous states fail closed:

- an existing recorder blocks a second recorder;
- multiple bringup processes block startup;
- partial ROS startup that does not converge before timeout blocks recorder
  startup;
- missing arm or camera data blocks recorder startup;
- failed NVENC capability blocks recorder startup;
- a stopped or incompatible container blocks automatic replacement.

Failure output identifies the current state, missing resources, and read-only
commands an operator can run for diagnosis. It never responds with
`docker kill`, `docker rm -f`, `pkill`, Docker daemon restart, or robot control.

Signal behavior depends on the phase:

- Before foreground recorder startup, `Ctrl+C` cancels launcher waiting and
  leaves existing Docker and ROS processes unchanged.
- After foreground recorder startup, the recorder receives terminal input and
  signals directly, preserving its safe-stop and verified sleep behavior.

The launcher must not add a trap that converts recorder `Ctrl+C` into a direct
container or bringup termination.

## Command-Line Interface

Daily use has no required arguments:

```bash
./scripts/collect.sh
```

Supported operational options are:

```text
--status             Read-only status; never starts a container or process.
--dry-run            Print resolved actions and commands without changing state.
--task-name NAME     Override the default task name.
--robot CONFIG       Override the default robot configuration.
--timeout SECONDS    Override the 120-second readiness timeout.
--                   Pass additional non-conflicting arguments to the recorder.
```

Arguments after `--` may enable recorder features such as
`--random-start-positions`. The launcher rejects duplicated or conflicting
values for defaults it already owns, such as a second `--video-encoder`, rather
than relying on argument ordering.

## Diagnostics

Operator-facing output uses four stable prefixes:

- `[CHECK]` for a check in progress;
- `[WAIT]` for unresolved readiness requirements;
- `[READY]` for a passed gate;
- `[ERROR]` for a blocking condition and next diagnostic action.

New canonical containers expose bringup logs through:

```bash
docker logs --tail 200 aloha2-collect
```

The manual Docker, ROS, and recorder commands remain documented as the
diagnostic fallback.

## Testing

### Static checks

- `bash -n scripts/collect.sh`
- `shellcheck scripts/collect.sh`

### Device-free readiness tests

Tests cover:

- all expected nodes and messages becoming ready;
- one missing arm;
- one missing camera;
- missing data despite graph presence;
- timeout reporting;
- invalid robot configuration;
- no ROS command publication or service calls.

### Device-free launcher state tests

A fake `docker` executable and deterministic fixtures cover:

- no container;
- compatible running container;
- stopped or incompatible container;
- zero, one, and multiple bringup processes;
- partial ROS graph;
- existing recorder;
- failed NVENC probe;
- dry-run and status remaining mutation-free;
- preservation of recorder exit status;
- absence of destructive Docker and process-control commands on failure paths.

### Machine 103 acceptance

Hardware acceptance is a separately authorized operation:

1. run `--status`;
2. run `--dry-run`;
3. while an existing recorder is active, confirm duplicate startup is refused;
4. with no recorder active and verified-safe hardware, run the no-argument
   launcher;
5. confirm the terminal reaches the recorder's trigger-ready state;
6. request `s` and confirm verified sleep;
7. run the launcher again and confirm it reuses the running container and ROS.

## Acceptance Criteria

- One host command reaches the interactive recorder without manual container
  entry or a second terminal.
- The no-argument command uses the confirmed current recorder profile.
- A compatible Docker and ROS runtime is reused.
- Duplicate, stale, partial, or misconfigured states never start another
  recorder.
- Four arms and four cameras have both graph presence and live data before
  recorder startup.
- NVENC is proven usable before recorder startup.
- Recorder keyboard and safe-sleep behavior are unchanged.
- Recorder exit leaves Docker and ROS running.
- Status and dry-run modes make no state changes.
- Device-free tests exercise success and failure state transitions.
- The manual workflow remains available for diagnosis and recovery.
