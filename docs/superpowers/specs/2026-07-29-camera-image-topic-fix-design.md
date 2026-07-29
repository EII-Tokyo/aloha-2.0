# Stationary camera image topic correction

## Problem

`ImageRecorder` builds its subscriptions from
`config/robot/aloha_stationary.yaml`. The configuration currently selects
`{}/camera/color/image_rect_raw`, while all four running RealSense nodes publish
`{}/camera/color/image_raw`. As a result, no image callback runs and starting an
episode fails with all four camera values set to `None`.

## Decision

Change only the stationary robot configuration:

```yaml
color_image_topic_name: "{}/camera/color/image_raw"
```

Keep `ImageRecorder` configuration-driven. Do not add runtime topic probing,
fallback subscription logic, or changes to the RealSense launch configuration.

## Data flow after the change

1. `record_episodes_copy.py` loads `aloha_stationary.yaml`.
2. `RealEnv` creates `ImageRecorder` with the loaded configuration.
3. `ImageRecorder` subscribes to each camera's `image_raw` topic.
4. The existing callbacks populate the four camera image fields.
5. The existing readiness check permits episode capture after all four fields
   contain frames.

## Verification

Add a regression test that loads `aloha_stationary.yaml` and requires
`color_image_topic_name` to equal `{}/camera/color/image_raw`.

Use red-green verification:

1. Add and run the regression test against the old configuration; it must fail
   specifically because it reads `image_rect_raw`.
2. Change the YAML value to `image_raw`; the regression test must pass.
3. Run the complete `tests/` suite in an isolated container without `/dev`,
   privileged mode, host networking, or robot access.

## Deployment

The running RealSense nodes already publish the required topics and do not need
to be restarted. Restart only the exited episode-recording command so that
`ImageRecorder` creates subscriptions from the corrected configuration.

## Non-goals

This change does not modify camera resolution, frame rate, QoS, USB topology,
the bringup process, or robot control behavior.
