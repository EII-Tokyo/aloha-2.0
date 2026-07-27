from pathlib import Path

import pytest

from aloha.episode_attempt import AttemptArtifact


def test_discard_removes_owned_diagnostic_without_creating_episode_dir(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.diagnostic_path.write_text("attempt-data", encoding="utf-8")
    diagnostic_path = artifact.diagnostic_path

    artifact.discard()

    assert not diagnostic_path.exists()
    assert not (tmp_path / "episode_4").exists()


def test_commit_moves_diagnostic_into_final_episode_directory(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.diagnostic_path.write_text("accepted", encoding="utf-8")
    diagnostic_path = artifact.diagnostic_path

    committed = artifact.commit(tmp_path / "episode_4")

    assert committed == tmp_path / "episode_4" / "motor6_diagnostics.jsonl"
    assert committed.read_text(encoding="utf-8") == "accepted"
    assert not diagnostic_path.exists()


def test_repeated_discard_is_idempotent(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")

    artifact.discard()
    artifact.discard()

    assert not artifact.diagnostic_path.exists()


def test_commit_twice_is_rejected_clearly(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.commit(tmp_path / "episode_4")

    with pytest.raises(RuntimeError, match="already committed"):
        artifact.commit(tmp_path / "episode_4")


def test_commit_after_discard_is_rejected_clearly(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.discard()

    with pytest.raises(RuntimeError, match="discarded"):
        artifact.commit(tmp_path / "episode_4")


def test_discard_preserves_unrelated_neighbor_file(tmp_path):
    unrelated = tmp_path / "operator-notes.txt"
    unrelated.write_text("keep", encoding="utf-8")
    artifact = AttemptArtifact.create(tmp_path, "episode_4")

    artifact.discard()

    assert unrelated.read_text(encoding="utf-8") == "keep"


def test_create_allocates_unique_hidden_artifacts(tmp_path):
    first = AttemptArtifact.create(tmp_path, "episode_4")
    second = AttemptArtifact.create(tmp_path, "episode_4")

    assert first.diagnostic_path != second.diagnostic_path
    assert first.diagnostic_path.parent == Path(tmp_path)
    assert second.diagnostic_path.parent == Path(tmp_path)
    assert first.diagnostic_path.name.startswith(".episode_4.attempt-")
    assert second.diagnostic_path.name.startswith(".episode_4.attempt-")
    assert first.diagnostic_path.exists()
    assert second.diagnostic_path.exists()


def test_commit_refuses_preexisting_episode_directory_without_overwriting(tmp_path):
    episode_dir = tmp_path / "episode_4"
    episode_dir.mkdir()
    sentinel = episode_dir / "motor6_diagnostics.jsonl"
    sentinel.write_text("existing-data", encoding="utf-8")
    unrelated = episode_dir / "operator-notes.txt"
    unrelated.write_text("keep", encoding="utf-8")
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.diagnostic_path.write_text("new-data", encoding="utf-8")

    with pytest.raises(FileExistsError):
        artifact.commit(episode_dir)

    assert sentinel.read_text(encoding="utf-8") == "existing-data"
    assert unrelated.read_text(encoding="utf-8") == "keep"
    assert artifact.diagnostic_path.read_text(encoding="utf-8") == "new-data"


def test_failed_replace_releases_claim_and_keeps_artifact_discardable(
    tmp_path,
    monkeypatch,
):
    episode_dir = tmp_path / "episode_4"
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    artifact.diagnostic_path.write_text("attempt-data", encoding="utf-8")
    diagnostic_path = artifact.diagnostic_path

    def fail_replace(_source, _destination):
        raise OSError("injected replace failure")

    monkeypatch.setattr("aloha.episode_attempt.os.replace", fail_replace)

    with pytest.raises(OSError, match="injected replace failure"):
        artifact.commit(episode_dir)

    assert not episode_dir.exists()
    assert diagnostic_path.read_text(encoding="utf-8") == "attempt-data"

    artifact.discard()

    assert not diagnostic_path.exists()


def test_attempt_artifact_requires_factory_construction(tmp_path):
    with pytest.raises(TypeError, match=r"AttemptArtifact\.create"):
        AttemptArtifact(tmp_path / "not-owned.jsonl")


def test_diagnostic_path_is_read_only_and_cannot_be_retargeted(tmp_path):
    artifact = AttemptArtifact.create(tmp_path, "episode_4")
    original_path = artifact.diagnostic_path
    unrelated = tmp_path / "unrelated.jsonl"
    unrelated.write_text("keep", encoding="utf-8")

    with pytest.raises(AttributeError):
        artifact.diagnostic_path = unrelated

    artifact.discard()

    assert not original_path.exists()
    assert unrelated.read_text(encoding="utf-8") == "keep"
