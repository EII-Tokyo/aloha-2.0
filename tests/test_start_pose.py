import importlib.util
from pathlib import Path

from aloha.robot_utils import START_ARM_POSE


ROOT = Path(__file__).resolve().parents[1]
RECORDER = ROOT / "scripts" / "record_episodes_copy.py"
RIGHT_ACQUISITION_HOME = [0.0, -0.96, 1.16, 1.57, 0.0, -1.57]


def load_recorder():
    spec = importlib.util.spec_from_file_location(
        "record_episodes_copy",
        RECORDER,
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_default_start_pose_uses_official_left_and_right_acquisition():
    recorder = load_recorder()
    official = [float(value) for value in START_ARM_POSE[:6]]

    assert recorder.DEFAULT_START_ARM_POSE == {
        "left_arm": official,
        "right_arm": RIGHT_ACQUISITION_HOME,
    }

    selected = recorder._choose_episode_start_arm_pose()
    assert selected["left_arm"] == official
    assert selected["right_arm"] == RIGHT_ACQUISITION_HOME
