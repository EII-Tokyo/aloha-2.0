from pathlib import Path


README = (
    Path(__file__).resolve().parents[1] / "README.md"
).read_text(encoding="utf-8")


def test_readme_recommends_one_command_collection():
    assert "./scripts/collect.sh" in README
    assert "./scripts/collect.sh --status" in README
    assert "./scripts/collect.sh --dry-run" in README
    assert "故障排查备用流程" in README


def test_readme_preserves_manual_bringup_and_recorder_commands():
    assert "ros2 launch aloha aloha_bringup.launch.py" in README
    assert "python3 record_episodes_copy.py" in README
