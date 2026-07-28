# Episode Publish Permissions Design

## Problem

The recorder runs as root inside `aloha2-collect`. Its bind-mounted output
therefore appears as `root:root` on host 103. Since commit `e37e0a8`, completed
episodes are first created with `tempfile.mkdtemp()`, which intentionally uses
mode `0700`. Atomic `os.rename()` preserves that mode, so the host-side
`eii` web viewer cannot traverse newly published episode directories even
though the HDF5 and MP4 files inside are mode `0644`.

## Approved behavior

- Keep an in-progress `.episode_<n>.staging-*` directory private at `0700`.
- Immediately before atomic publication, change the complete staging directory
  to `0755`.
- Preserve the existing atomic rename, collision, overwrite, rollback, discard,
  and claim-release behavior.
- Do not change the Docker runtime user because ROS, serial, USB, and camera
  access currently depend on the container's root execution model.
- Existing completed `test/episode_*` directories and contents will be migrated
  to host ownership `eii:eii`.
- Active `.episode_<n>.staging-*`, claim files, locks, and unrelated datasets
  are outside the migration scope.

## Implementation

`StagedEpisode.publish()` will call `os.chmod(self.staging_path, 0o755)` only
after all collision checks pass and immediately before either the normal rename
or confirmed overwrite path. Both publication branches therefore expose a
traversable final directory, while staging remains private throughout capture.

The historical migration is an operational action, not recorder logic. It will
enumerate only completed directories matching `test/episode_[0-9]*`, assert the
target count and host UID/GID, then recursively change those targets to
`eii:eii`. The active hidden staging directory will not match that selection.

## Verification

- A regression test proves new staging begins at `0700` and normal publication
  ends at `0755`.
- A regression test proves confirmed replacement publication also ends at
  `0755`.
- Existing episode-storage tests protect collision, rollback, discard, and
  claim behavior.
- The complete `tests/` suite and Python compilation must pass.
- After migration, every selected completed episode directory, HDF5, and MP4
  must report owner `eii:eii`; active staging must remain `root:root`.
- A read-only scan as `eii` must be able to enumerate completed HDF5 files.
