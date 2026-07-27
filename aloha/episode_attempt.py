"""Lifecycle management for diagnostics produced by one recording attempt."""

from __future__ import annotations

import os
import tempfile
from pathlib import Path


class AttemptArtifact:
    """Own a temporary diagnostic file until it is discarded or committed."""

    __slots__ = ("__diagnostic_path", "__state")
    __construction_token = object()

    def __init__(
        self,
        diagnostic_path: Path,
        *,
        _token: object | None = None,
    ) -> None:
        if _token is not self.__construction_token:
            raise TypeError("use AttemptArtifact.create() to construct artifacts")
        self.__diagnostic_path = diagnostic_path
        self.__state = "active"

    @property
    def diagnostic_path(self) -> Path:
        """The immutable path owned by this attempt."""
        return self.__diagnostic_path

    @classmethod
    def create(
        cls,
        dataset_dir: str | os.PathLike[str],
        episode_name: str,
    ) -> "AttemptArtifact":
        dataset_path = Path(dataset_dir)
        dataset_path.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            delete=False,
            dir=dataset_path,
            prefix=f".{episode_name}.attempt-",
            suffix=".jsonl",
        ) as temporary:
            diagnostic_path = Path(temporary.name)
        return cls(diagnostic_path, _token=cls.__construction_token)

    def discard(self) -> None:
        """Remove only this attempt's temporary file."""
        if self.__state != "active":
            return
        self.diagnostic_path.unlink(missing_ok=True)
        self.__state = "discarded"

    def commit(self, final_episode_dir: str | os.PathLike[str]) -> Path:
        """Atomically move this attempt's diagnostic into its final directory."""
        if self.__state == "committed":
            raise RuntimeError("attempt artifact is already committed")
        if self.__state == "discarded":
            raise RuntimeError("attempt artifact was discarded")

        episode_path = Path(final_episode_dir)
        episode_path.mkdir(parents=False, exist_ok=False)
        committed_path = episode_path / "motor6_diagnostics.jsonl"
        try:
            os.replace(self.diagnostic_path, committed_path)
        except BaseException:
            try:
                episode_path.rmdir()
            except OSError:
                pass
            raise
        self.__state = "committed"
        return committed_path
