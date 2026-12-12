"""Read-only catalog and integrity checks for server-side ROS 2 recordings."""

from __future__ import annotations

import hashlib
import math
import re
import sqlite3
from pathlib import Path
from typing import Any, Sequence
from urllib.parse import quote

import yaml

DEFAULT_PHASE2_BAG_ROOT = Path.home() / ".local/share/geozigzag/phase2/rosbags"
_SAFE_RECORDING_ID = re.compile(r"^r_[0-9a-f]{24}$")
_MAX_SCAN_DEPTH = 6


def _configured_roots(roots: Sequence[Path]) -> list[Path]:
    normalized: list[Path] = []
    for root in roots:
        candidate = Path(root).expanduser().resolve()
        if candidate.is_dir() and candidate not in normalized:
            normalized.append(candidate)
    return normalized


def _candidate_bags(roots: Sequence[Path]):
    for root in _configured_roots(roots):
        stack: list[tuple[Path, int]] = [(root, 0)]
        while stack:
            current, depth = stack.pop()
            try:
                entries = sorted(current.iterdir(), key=lambda p: p.name, reverse=True)
            except OSError:
                continue
            files = [entry for entry in entries if entry.is_file() and not entry.is_symlink()]
            has_db3 = any(entry.suffix.lower() == ".db3" for entry in files)
            if has_db3 or any(entry.name == "metadata.yaml" for entry in files):
                yield root, current.resolve()
                continue
            if depth >= _MAX_SCAN_DEPTH:
                continue
            for entry in entries:
                if entry.is_dir() and not entry.is_symlink():
                    stack.append((entry, depth + 1))


def _recording_id(root: Path, bag: Path) -> str:
    relative = bag.relative_to(root).as_posix()
    digest = hashlib.sha256(f"{root}\0{relative}".encode("utf-8")).hexdigest()[:24]
    return f"r_{digest}"


def _metadata(path: Path) -> tuple[dict[str, Any] | None, str | None]:
    metadata_path = path / "metadata.yaml"
    if not metadata_path.is_file() or metadata_path.is_symlink():
        return None, "missing"
    try:
        loaded = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError):
        return None, "invalid"
    if not isinstance(loaded, dict) or not isinstance(loaded.get("rosbag2_bagfile_information"), dict):
        return None, "invalid"
    info = loaded["rosbag2_bagfile_information"]
    if not isinstance(info.get("storage_identifier"), str):
        return None, "invalid"
    duration = info.get("duration")
    message_count = info.get("message_count")
    topics = info.get("topics_with_message_count")
    if (
        not isinstance(duration, dict)
        or isinstance(duration.get("nanoseconds"), bool)
        or not isinstance(duration.get("nanoseconds"), int)
        or duration["nanoseconds"] < 0
        or isinstance(message_count, bool)
        or not isinstance(message_count, int)
        or message_count < 0
        or not isinstance(topics, list)
    ):
        return None, "invalid"
    return info, None


def _topic_summary(info: dict[str, Any]) -> tuple[list[str], list[dict[str, Any]], list[str]]:
    topics: list[str] = []
    records: list[dict[str, Any]] = []
    sensors: set[str] = set()
    for wrapped in info.get("topics_with_message_count", []):
        if not isinstance(wrapped, dict):
            continue
        metadata = wrapped.get("topic_metadata")
        if not isinstance(metadata, dict) or not isinstance(metadata.get("name"), str):
            continue
        name = metadata["name"]
        topic_type = str(metadata.get("type", ""))
        topics.append(name)
        records.append({"name": name, "type": topic_type, "message_count": wrapped.get("message_count")})
        lowered = f"{name} {topic_type}".lower()
        if "image" in lowered or "camera_info" in lowered:
            sensors.add("camera")
        if "depth" in lowered:
            sensors.add("depth")
        if "imu" in lowered:
            sensors.add("imu")
        if "odometry" in lowered or "/odom" in lowered:
            sensors.add("odometry")
        if name in ("/tf", "/tf_static") or "tfmessage" in topic_type.lower():
            sensors.add("tf")
    return sorted(set(topics)), records, sorted(sensors)


def _bag_files(path: Path, info: dict[str, Any] | None = None) -> list[Path]:
    bag_root = path.resolve()
    raw_paths = info.get("relative_file_paths") if info else None
    candidates: list[Path] = []
    if isinstance(raw_paths, list) and raw_paths:
        for raw in raw_paths:
            if not isinstance(raw, str) or not raw or Path(raw).is_absolute():
                continue
            candidate = path / raw
            if candidate.is_symlink():
                continue
            try:
                resolved = candidate.resolve(strict=True)
                resolved.relative_to(bag_root)
            except (OSError, ValueError):
                continue
            if resolved.is_file():
                candidates.append(resolved)
    else:
        candidates = [p.resolve() for p in path.glob("*.db3") if p.is_file() and not p.is_symlink()]
    return sorted(set(candidates))


def _lightweight_record(root: Path, bag: Path) -> dict[str, Any]:
    info, state = _metadata(bag)
    files = _bag_files(bag, info)
    topics, topic_records, sensors = _topic_summary(info or {})
    duration_ns = (info or {}).get("duration", {}).get("nanoseconds")
    try:
        duration_s = float(duration_ns) / 1e9
        if not math.isfinite(duration_s) or duration_s < 0:
            duration_s = None
    except (TypeError, ValueError):
        duration_s = None
    size_bytes = sum(_safe_stat_size(item) for item in files)
    if size_bytes == 0:
        size_bytes = sum(_safe_stat_size(item) for item in bag.glob("*.db3") if not item.is_symlink())
    return {
        "recording_id": _recording_id(root, bag),
        "name": bag.name,
        "size_bytes": size_bytes,
        "duration_s": duration_s,
        "message_count": (info or {}).get("message_count"),
        "storage_id": (info or {}).get("storage_identifier"),
        "topics": topics,
        "topic_details": topic_records,
        "sensors": sensors,
        "metadata_state": state or "available",
    }


def _safe_stat_size(path: Path) -> int:
    try:
        return path.stat().st_size
    except OSError:
        return 0


def discover_recordings(roots: Sequence[Path]) -> list[dict[str, Any]]:
    """List candidate ROS 2 bag folders under configured roots without exposing paths."""
    items = [_lightweight_record(root, bag) for root, bag in _candidate_bags(roots)]
    items.sort(key=lambda item: (item["name"].casefold(), item["recording_id"]))
    return items


def resolve_recording(roots: Sequence[Path], recording_id: str) -> Path:
    """Resolve an opaque catalog ID to a bag directory within configured roots."""
    if not isinstance(recording_id, str) or not _SAFE_RECORDING_ID.fullmatch(recording_id):
        raise ValueError("Invalid recording_id.")
    for root, bag in _candidate_bags(roots):
        if _recording_id(root, bag) == recording_id:
            try:
                bag.resolve(strict=True).relative_to(root.resolve(strict=True))
            except (OSError, ValueError) as exc:
                raise ValueError("Recording escapes its configured root.") from exc
            return bag.resolve(strict=True)
    raise KeyError("Unknown recording_id.")


def validate_recording(path: Path) -> dict[str, Any]:
    """Validate metadata and SQLite storage in read-only mode; never change bag files."""
    bag = Path(path).expanduser().resolve(strict=True)
    errors: list[str] = []
    info, metadata_error = _metadata(bag)
    if metadata_error == "missing":
        errors.append("metadata.yaml is missing.")
    elif metadata_error == "invalid":
        errors.append("metadata.yaml is invalid or incomplete.")
    if info is not None and info.get("storage_identifier") != "sqlite3":
        errors.append("Only sqlite3 ROS 2 bags are supported by this pipeline.")

    files = _bag_files(bag, info)
    if not files:
        errors.append("No readable bag database files were found inside the recording.")

    checks: list[dict[str, Any]] = []
    actual_message_count = 0
    for db_path in files:
        result: dict[str, Any] = {"name": db_path.name, "valid": False}
        try:
            uri = f"file:{quote(str(db_path), safe='/')}?mode=ro"
            with sqlite3.connect(uri, uri=True, timeout=5.0) as connection:
                check = connection.execute("PRAGMA quick_check").fetchone()
                tables = {
                    row[0]
                    for row in connection.execute("SELECT name FROM sqlite_master WHERE type='table'")
                }
                if check and check[0] != "ok":
                    raise sqlite3.DatabaseError(f"quick_check: {check[0]}")
                if not {"topics", "messages"}.issubset(tables):
                    raise sqlite3.DatabaseError("required topics/messages tables are missing")
                count = int(connection.execute("SELECT COUNT(*) FROM messages").fetchone()[0])
                actual_message_count += count
                result.update({"valid": True, "message_count": count, "integrity": "ok"})
        except (sqlite3.DatabaseError, sqlite3.OperationalError, OSError) as exc:
            result["error"] = str(exc)
            errors.append(f"SQLite validation failed for {db_path.name}: {exc}")
        checks.append(result)

    expected_count = (info or {}).get("message_count")
    if info is not None:
        try:
            if expected_count is not None and int(expected_count) != actual_message_count:
                errors.append(
                    f"Message count mismatch: metadata reports {int(expected_count)}, "
                    f"SQLite contains {actual_message_count}."
                )
        except (TypeError, ValueError):
            errors.append("metadata.yaml has an invalid message_count.")
    valid = info is not None and bool(files) and all(check["valid"] for check in checks) and not errors
    return {
        "valid": valid,
        "metadata_state": metadata_error or "available",
        "storage_id": (info or {}).get("storage_identifier"),
        "expected_message_count": expected_count,
        "actual_message_count": actual_message_count,
        "database_checks": checks,
        "errors": errors,
    }
