import os
from pathlib import Path
import signal
import time
from types import SimpleNamespace

import pytest

from aloha.async_save_worker import SaveJob, SaveWorker
from aloha.episode_storage import StagedEpisode


def _run_test_save(payload):
    marker = Path(payload["marker"])
    marker.with_suffix(".started").write_text(str(os.getpid()), encoding="utf-8")
    release = marker.with_suffix(".release")
    deadline = time.monotonic() + float(payload.get("wait_seconds", 0.0))
    while time.monotonic() < deadline and not release.exists():
        time.sleep(0.005)
    if payload.get("crash"):
        os._exit(23)
    if payload.get("error"):
        raise RuntimeError(payload["error"])
    marker.write_text("saved", encoding="utf-8")


def _run_test_save_namespace(payload):
    _run_test_save(vars(payload))


def _wait_for(path, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.exists():
            return
        time.sleep(0.01)
    raise AssertionError(f"timed out waiting for {path}")


def _job(tmp_path, name, **options):
    marker = tmp_path / name
    return SaveJob(
        name,
        {
            "marker": str(marker),
            **options,
        },
    )


def test_submit_runs_save_in_spawned_process(tmp_path):
    worker = SaveWorker(save_fn=_run_test_save)
    try:
        job = _job(tmp_path, "episode_1")
        worker.submit(job)
        worker.drain(timeout=3.0)

        child_pid = int(
            (tmp_path / "episode_1.started").read_text(encoding="utf-8")
        )
        assert child_pid == worker.process_pid
        assert child_pid != os.getpid()
        assert (tmp_path / "episode_1").read_text(encoding="utf-8") == "saved"
    finally:
        worker.shutdown(raise_failure=False)


def test_capacity_includes_running_job_and_prevents_unbounded_backlog(tmp_path):
    worker = SaveWorker(capacity=1, save_fn=_run_test_save)
    try:
        worker.submit(
            _job(tmp_path, "episode_1", wait_seconds=2.0)
        )
        _wait_for(tmp_path / "episode_1.started")

        with pytest.raises(TimeoutError, match="save worker capacity"):
            worker.submit(_job(tmp_path, "episode_2"), timeout=0.02)
    finally:
        (tmp_path / "episode_1.release").touch()
        worker.shutdown(raise_failure=False)


def test_job_failure_is_latched_and_rejects_later_submissions(tmp_path):
    worker = SaveWorker(save_fn=_run_test_save)
    worker.submit(_job(tmp_path, "episode_3", error="encoder failed"))

    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.drain(timeout=3.0)
    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.submit(_job(tmp_path, "episode_4"))
    with pytest.raises(RuntimeError, match="episode_3.*encoder failed"):
        worker.shutdown()


def test_abnormal_child_exit_is_reported_and_drain_does_not_hang(tmp_path):
    worker = SaveWorker(save_fn=_run_test_save)
    worker.submit(_job(tmp_path, "episode_crash", crash=True))

    with pytest.raises(RuntimeError, match="episode_crash.*exit code 23"):
        worker.drain(timeout=3.0)
    worker.shutdown(raise_failure=False)


def test_abnormal_child_exit_discards_parent_owned_staging(tmp_path):
    staged = StagedEpisode.create(tmp_path, 8)
    payload = SimpleNamespace(
        marker=str(tmp_path / "episode_owned"),
        staged=staged,
        artifact=None,
        crash=True,
    )

    worker = SaveWorker(save_fn=_run_test_save_namespace)
    worker.submit(SaveJob("episode_8", payload))

    with pytest.raises(RuntimeError, match="episode_8.*exit code 23"):
        worker.drain(timeout=3.0)
    worker.shutdown(raise_failure=False)

    assert not staged.staging_path.exists()
    assert not staged.claim.claim_path.exists()


def test_idle_child_exit_rejects_the_next_submission(tmp_path):
    worker = SaveWorker(save_fn=_run_test_save)
    os.kill(worker.process_pid, signal.SIGKILL)
    deadline = time.monotonic() + 3.0
    while not worker.failed and time.monotonic() < deadline:
        time.sleep(0.01)

    with pytest.raises(RuntimeError, match="save process.*exit code"):
        worker.submit(_job(tmp_path, "episode_after_crash"))
    worker.shutdown(raise_failure=False)


def test_shutdown_waits_for_accepted_job_and_closes_worker(tmp_path):
    worker = SaveWorker(save_fn=_run_test_save)
    worker.submit(_job(tmp_path, "episode_5", wait_seconds=2.0))
    _wait_for(tmp_path / "episode_5.started")
    (tmp_path / "episode_5.release").touch()

    worker.shutdown(timeout=3.0)

    assert (tmp_path / "episode_5").is_file()
    assert not worker.is_alive
    with pytest.raises(RuntimeError, match="shut down"):
        worker.submit(_job(tmp_path, "episode_6"))
