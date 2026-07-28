# Episode Publish Permissions Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make completed episodes readable by the host-side `eii` web viewer without weakening permissions while an episode is being recorded.

**Architecture:** Preserve root execution and private `mkdtemp()` staging. Change only the complete staging directory to `0755` immediately before its existing atomic publish operation, then separately migrate ownership of already-completed `test/episode_*` data.

**Tech Stack:** Python 3, pytest, POSIX permissions, Docker bind mounts, Git

---

### Task 1: Specify publication permissions

**Files:**
- Modify: `tests/test_episode_storage.py`

- [ ] **Step 1: Write failing tests**

```python
import stat


def test_publish_changes_private_staging_to_traversable_completed_directory(tmp_path):
    staged = StagedEpisode.create(tmp_path, 4)

    assert stat.S_IMODE(staged.staging_path.stat().st_mode) == 0o700

    published = staged.publish()

    assert stat.S_IMODE(published.stat().st_mode) == 0o755


def test_confirmed_overwrite_publishes_traversable_directory(tmp_path):
    destination = tmp_path / "episode_4"
    destination.mkdir()
    staged = StagedEpisode.create(tmp_path, 4)

    published = staged.publish(allow_existing_destination=True)

    assert stat.S_IMODE(published.stat().st_mode) == 0o755
```

- [ ] **Step 2: Verify RED**

Run:

```bash
python3 -m pytest -q \
  tests/test_episode_storage.py::test_publish_changes_private_staging_to_traversable_completed_directory \
  tests/test_episode_storage.py::test_confirmed_overwrite_publishes_traversable_directory
```

Expected: both tests fail because the published directory remains `0700`.

### Task 2: Apply the publication mode

**Files:**
- Modify: `aloha/episode_storage.py`

- [ ] **Step 1: Implement the minimal behavior**

After destination collision validation and before selecting the rename branch:

```python
os.chmod(self.staging_path, 0o755)
```

- [ ] **Step 2: Verify GREEN**

Run the two focused tests from Task 1.

Expected: `2 passed`.

- [ ] **Step 3: Run storage regressions**

Run:

```bash
python3 -m pytest -q tests/test_episode_storage.py
```

Expected: all episode-storage tests pass.

### Task 3: Verify and commit code

**Files:**
- Modify: `aloha/episode_storage.py`
- Modify: `tests/test_episode_storage.py`
- Create: `docs/superpowers/specs/2026-07-28-episode-publish-permissions-design.md`
- Create: `docs/superpowers/plans/2026-07-28-episode-publish-permissions.md`

- [ ] **Step 1: Run the complete intended suite**

```bash
python3 -m pytest -q tests
python3 -m py_compile aloha/episode_storage.py tests/test_episode_storage.py
git diff --check
```

Expected: all tests pass, compilation succeeds, and the diff check is empty.

- [ ] **Step 2: Audit scope**

```bash
git diff -- aloha/episode_storage.py tests/test_episode_storage.py
git status --short
```

Expected: only the approved permission behavior, its tests, and documentation
are changed.

- [ ] **Step 3: Commit**

```bash
git add \
  aloha/episode_storage.py \
  tests/test_episode_storage.py \
  docs/superpowers/specs/2026-07-28-episode-publish-permissions-design.md \
  docs/superpowers/plans/2026-07-28-episode-publish-permissions.md
git commit -m "fix: publish readable episode directories"
```

### Task 4: Migrate completed historical data

**Files:**
- Modify ownership only under:
  `/home/eii/aloha-2.0/aloha_data/aloha_stationary/test/episode_[0-9]*`

- [ ] **Step 1: Preview and assert targets**

Resolve host user `eii` to its numeric UID/GID. Enumerate only immediate,
non-hidden completed episode directories matching `episode_[0-9]*`. Reject an
empty selection, a target outside the exact `test` directory, or a count above
1000.

- [ ] **Step 2: Change ownership through the existing root container**

Use the container's bind-mounted path and the verified numeric UID/GID to run
recursive `chown` only on the previewed completed episode directories. Do not
select `.episode_*.staging-*`, claim files, locks, or other datasets.

- [ ] **Step 3: Verify ownership and readability**

On host 103, assert that all selected directories and all files below them are
owned by `eii:eii`. Confirm the active staging directory remains root-owned.
As `eii`, enumerate every completed `episode.hdf5` without permission errors.
