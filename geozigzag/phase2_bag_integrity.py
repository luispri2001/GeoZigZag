"""Verified content identity helpers for immutable Phase 2 rosbag jobs."""

from __future__ import annotations

import hashlib
import os
import re
from pathlib import Path
from typing import Any

import yaml

_IDENTITY_KEYS = ("device", "inode", "size", "mtime_ns", "ctime_ns")
_SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")


def validate_sha256(value: str, *, name: str = "SHA-256") -> str:
    """Validate and normalize a hexadecimal SHA-256 digest."""
    normalized = str(value).strip().lower()
    if not _SHA256_RE.fullmatch(normalized):
        raise ValueError(f"Invalid {name}: expected 64 hexadecimal characters.")
    return normalized


def file_identity(path: Path) -> dict[str, int]:
    """Return metadata that detects replacement or mutation of a local bag file."""
    return _identity_from_stat(Path(path).stat())


def assert_file_identity(path: Path, expected: dict[str, Any], *, stage: str) -> None:
    try:
        normalized = {key: int(expected[key]) for key in _IDENTITY_KEYS}
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(f"Invalid rosbag identity {stage}: {path}") from exc
    actual = file_identity(path)
    if actual != normalized:
        raise RuntimeError(f"Rosbag changed {stage}: {path}")
    assert_no_active_sqlite_journal(path, stage=stage)


def assert_no_active_sqlite_journal(path: Path, *, stage: str) -> None:
    """Reject nonempty WAL/journal files; recordings must be closed/checkpointed."""
    path = Path(path)
    for suffix in ("-wal", "-journal"):
        sidecar = Path(f"{path}{suffix}")
        try:
            sidecar_size = sidecar.stat().st_size
        except FileNotFoundError:
            continue
        if sidecar_size > 0:
            raise RuntimeError(
                f"Rosbag has nonempty SQLite {suffix[1:]} sidecar {stage}: {sidecar}; "
                "close/checkpoint the recording before reconstruction."
            )


def assert_sqlite_reader_file(storage_dir: Path, db3_path: Path) -> None:
    """Bind the bag directory's ROS metadata to the single verified database."""
    metadata = storage_dir / "metadata.yaml"
    try:
        info = yaml.safe_load(metadata.read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
        files = info["relative_file_paths"]
        if (
            info["storage_identifier"] == "sqlite3"
            and isinstance(files, list)
            and len(files) == 1
            and (storage_dir / files[0]).resolve(strict=True) == db3_path.resolve(strict=True)
        ):
            return
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise RuntimeError(f"Unable to verify the SQLite reader target from {metadata}: {exc}") from exc
    raise RuntimeError(f"SQLite reader metadata does not select the verified database: {db3_path}")


def sha256_file_verified(path: Path) -> tuple[str, dict[str, int]]:
    """Hash one stable file descriptor and reject concurrent path/file mutation."""
    path = Path(path).resolve(strict=True)
    assert_no_active_sqlite_journal(path, stage="before SHA-256 read")
    before = file_identity(path)
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        fd_before = os.fstat(stream.fileno())
        if _identity_from_stat(fd_before) != before:
            raise RuntimeError(f"Rosbag changed before SHA-256 read: {path}")
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        fd_after = os.fstat(stream.fileno())
    after = file_identity(path)
    assert_no_active_sqlite_journal(path, stage="during SHA-256 read")
    if _identity_from_stat(fd_after) != before or after != before:
        raise RuntimeError(f"Rosbag changed during SHA-256 read: {path}")
    return digest.hexdigest(), before


def _identity_from_stat(info: os.stat_result) -> dict[str, int]:
    return {
        "device": int(info.st_dev),
        "inode": int(info.st_ino),
        "size": int(info.st_size),
        "mtime_ns": int(info.st_mtime_ns),
        "ctime_ns": int(info.st_ctime_ns),
    }
