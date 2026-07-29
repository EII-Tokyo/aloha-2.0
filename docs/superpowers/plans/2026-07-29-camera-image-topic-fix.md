# Stationary Camera Image Topic Fix Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the stationary recorder subscribe to the four `image_raw` topics that the running RealSense nodes actually publish.

**Architecture:** Keep camera topic selection configuration-driven. Add one regression test for the stationary YAML value, then replace only the incompatible topic suffix; do not modify `ImageRecorder`, RealSense launch, QoS, frame rate, or robot-control code.

**Tech Stack:** ROS 2 Humble, RealSense ROS, Python 3, PyYAML, pytest

---

### Task 1: Correct the stationary color image topic

**Files:**
- Create: `tests/test_camera_topic_config.py`
- Modify: `config/robot/aloha_stationary.yaml:94-95`

- [ ] **Step 1: Write the failing regression test**

```python
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
STATIONARY_CONFIG = ROOT / "config" / "robot" / "aloha_stationary.yaml"


def test_stationary_cameras_subscribe_to_published_raw_images():
    config = yaml.safe_load(STATIONARY_CONFIG.read_text(encoding="utf-8"))

    assert (
        config["cameras"]["common_parameters"]["color_image_topic_name"]
        == "{}/camera/color/image_raw"
    )
```

- [ ] **Step 2: Run the regression test and verify RED**

Run in an isolated container without `/dev`, privileged mode, host networking, or robot access:

```bash
docker run --rm --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0:/root/interbotix_ws/src/aloha:ro \
  lyl472324464/robot:aloha-2.0 \
  bash -lc 'source /opt/ros/humble/setup.bash &&
    source /root/interbotix_ws/install/setup.bash &&
    cd /root/interbotix_ws/src/aloha &&
    python3 -m pytest -q -p no:cacheprovider \
      tests/test_camera_topic_config.py'
```

Expected: one assertion failure showing the actual value ends with
`image_rect_raw` while the expected value ends with `image_raw`.

- [ ] **Step 3: Apply the minimal configuration correction**

Replace:

```yaml
color_image_topic_name: "{}/camera/color/image_rect_raw"
```

with:

```yaml
color_image_topic_name: "{}/camera/color/image_raw"
```

- [ ] **Step 4: Run the focused test and verify GREEN**

Run the same isolated command from Step 2.

Expected: `1 passed`.

- [ ] **Step 5: Run the complete automated test suite**

```bash
docker run --rm --network=none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/eii/aloha-2.0:/root/interbotix_ws/src/aloha:ro \
  lyl472324464/robot:aloha-2.0 \
  bash -lc 'source /opt/ros/humble/setup.bash &&
    source /root/interbotix_ws/install/setup.bash &&
    cd /root/interbotix_ws/src/aloha &&
    python3 -m pytest -q -p no:cacheprovider tests'
```

Expected: all tests pass; the two existing NumPy `np.float` deprecation
warnings may remain.

- [ ] **Step 6: Confirm the live publishers still match the corrected topic**

Read only the ROS graph in the existing container:

```bash
docker exec aloha2-collect bash -lc 'source /opt/ros/humble/setup.bash &&
  source /root/interbotix_ws/install/setup.bash &&
  for topic in \
    /camera_high/camera/color/image_raw \
    /camera_low/camera/color/image_raw \
    /camera_wrist_right/camera/color/image_raw \
    /camera_wrist_left/camera/color/image_raw; do
      ros2 topic info "$topic"
  done'
```

Expected: every topic reports `Publisher count: 1`.

- [ ] **Step 7: Commit the tested fix**

```bash
git add \
  config/robot/aloha_stationary.yaml \
  tests/test_camera_topic_config.py
git commit -m "fix: subscribe stationary cameras to published image topics"
```
