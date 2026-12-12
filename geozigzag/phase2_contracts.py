"""Shared contracts, provenance helpers, and artifact/subprocess utilities for GeoZigZag Phase 2."""

from __future__ import annotations

import hashlib
import json
import math
import os
import shlex
import signal
import subprocess
from pathlib import Path
from typing import Any

PARAMETER_STATUSES = {"detected", "inferred", "configured"}
SURVEY_PARAMETER_STATUSES = {"detected", "inferred", "missing", "assumed", "manual", "configured"}


def _build_parameter_record(
    value: Any,
    status: str,
    source: str,
    *,
    allowed_statuses: set[str],
    method: str | None = None,
    uncertainty: Any | None = None,
    units: str | None = None,
    coordinate_frame: str | None = None,
    validation_status: str | None = None,
    reason: str | None = None,
) -> dict[str, Any]:
    if status not in allowed_statuses:
        raise ValueError(f"Parameter status must be one of {sorted(allowed_statuses)}.")
    if not isinstance(source, str) or not source.strip():
        raise ValueError("Parameter source must be a non-empty string.")
    if isinstance(value, bool):
        raise ValueError("Parameter value must be a finite number or a non-empty string.")
    if value is None:
        if status != "missing":
            raise ValueError("Parameter value must be a finite number or a non-empty string.")
    else:
        if isinstance(value, (int, float)) and not math.isfinite(float(value)):
            raise ValueError("Parameter value must be finite.")
        if isinstance(value, str) and not value.strip():
            raise ValueError("Parameter value must not be empty.")
    result: dict[str, Any] = {"value": value, "status": status, "source": source}
    if method:
        result["method"] = method
    if uncertainty is not None:
        if isinstance(uncertainty, bool) or not isinstance(uncertainty, (int, float)):
            raise ValueError("Parameter uncertainty must be a finite non-negative number.")
        if not math.isfinite(float(uncertainty)) or uncertainty < 0:
            raise ValueError("Parameter uncertainty must be a finite non-negative number.")
        result["uncertainty"] = float(uncertainty)
    if units is not None:
        result["units"] = str(units)
    if coordinate_frame is not None:
        result["coordinate_frame"] = str(coordinate_frame)
    if validation_status is not None:
        result["validation_status"] = str(validation_status)
    if reason is not None:
        result["reason"] = str(reason)
    return result


def parameter_record(
    value: Any,
    status: str,
    source: str,
    *,
    method: str | None = None,
    uncertainty: Any | None = None,
) -> dict[str, Any]:
    """Return a strict JSON-ready parameter with validated detected/inferred/configured provenance."""
    return _build_parameter_record(
        value,
        status,
        source,
        allowed_statuses=PARAMETER_STATUSES,
        method=method,
        uncertainty=uncertainty,
    )


def survey_parameter_record(
    value: Any,
    status: str,
    source: str,
    *,
    method: str | None = None,
    uncertainty: Any | None = None,
    units: str | None = None,
    coordinate_frame: str | None = None,
    validation_status: str | None = None,
    reason: str | None = None,
) -> dict[str, Any]:
    """Return a JSON-ready experimental survey parameter supporting missing/assumed/manual provenance."""
    return _build_parameter_record(
        value,
        status,
        source,
        allowed_statuses=SURVEY_PARAMETER_STATUSES,
        method=method,
        uncertainty=uncertainty,
        units=units,
        coordinate_frame=coordinate_frame,
        validation_status=validation_status,
        reason=reason,
    )


def sha256_file(path: Path) -> str:
    """Compute hex SHA-256 digest of a file."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json_new(path: Path, value: Any) -> None:
    """Write a formatted JSON artifact, refusing to overwrite existing files."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise FileExistsError(f"Refusing to overwrite pipeline artifact: {path}")
    path.write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")


def db3_for_bag(path: Path) -> Path:
    """Resolve the single SQLite `.db3` file inside a rosbag directory or direct `.db3` path."""
    resolved = path.expanduser().resolve(strict=True)
    if resolved.is_file():
        if resolved.suffix != ".db3":
            raise ValueError(f"Expected a rosbag directory or SQLite .db3 file: {resolved}")
        return resolved
    candidates = sorted(resolved.glob("*.db3"))
    if len(candidates) != 1:
        raise ValueError(f"Expected exactly one .db3 file in {resolved}, found {len(candidates)}.")
    return candidates[0]


_db3_for_bag = db3_for_bag


def _topic_environment(env: dict[str, str], topics: dict[str, str]) -> None:
    mapping = {
        "rgb": "GEOZIGZAG_TOPIC_RGB",
        "depth": "GEOZIGZAG_TOPIC_DEPTH",
        "rgb_info": "GEOZIGZAG_TOPIC_RGB_INFO",
        "depth_info": "GEOZIGZAG_TOPIC_DEPTH_INFO",
        "odom": "GEOZIGZAG_TOPIC_ODOM",
        "tf": "GEOZIGZAG_TOPIC_TF",
        "tf_static": "GEOZIGZAG_TOPIC_TF_STATIC",
        "clock": "GEOZIGZAG_TOPIC_CLOCK",
        "cmd_vel": "GEOZIGZAG_TOPIC_CMD_VEL",
        "mission_events": "GEOZIGZAG_TOPIC_MISSION_EVENTS",
        "imu": "GEOZIGZAG_TOPIC_IMU",
    }
    for key, name in mapping.items():
        if key in topics:
            env[name] = str(topics[key])


def _overlay_command(command: list[str], overlay_setup: Path | None) -> list[str]:
    command = [str(value) for value in command]
    if overlay_setup is None:
        return command
    if not overlay_setup.is_file():
        raise FileNotFoundError(f"ROS overlay setup file is missing: {overlay_setup}")
    script = f"source {shlex.quote(str(overlay_setup))} && exec {shlex.join(command)}"
    return ["bash", "--noprofile", "--norc", "-c", script]


def _log_tail(path: Path, lines: int = 30) -> str:
    try:
        return "\n".join(path.read_text(encoding="utf-8", errors="replace").splitlines()[-lines:])
    except OSError:
        return "<log unavailable>"


def _run_logged(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path | None = None,
    timeout_s: float | None = None,
) -> subprocess.CompletedProcess:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    wrapped = _overlay_command(command, overlay_setup)
    with log_path.open("x", encoding="utf-8") as log:
        result = subprocess.run(
            wrapped,
            cwd=cwd,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=timeout_s,
            check=False,
        )
    if result.returncode:
        raise RuntimeError(
            f"Command failed ({result.returncode}): {shlex.join(command)}\n"
            f"Last log lines:\n{_log_tail(log_path)}"
        )
    return result


def _start_logged(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path,
) -> tuple[subprocess.Popen, Any]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    wrapped = _overlay_command(command, overlay_setup)
    log = log_path.open("x", encoding="utf-8")
    process = subprocess.Popen(
        wrapped,
        cwd=cwd,
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    return process, log


def _stop_process(process: subprocess.Popen | None, log: Any | None, *, timeout_s: float = 15.0) -> None:
    if process is not None and process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=timeout_s)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5.0)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if process.poll() is None:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        process.wait(timeout=5.0)
    if log is not None:
        log.close()


def _run_capture(
    command: list[str],
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path | None = None,
    timeout_s: float = 10.0,
) -> subprocess.CompletedProcess[str]:
    wrapped = _overlay_command(command, overlay_setup)
    return subprocess.run(
        wrapped,
        cwd=cwd,
        env=env,
        text=True,
        capture_output=True,
        timeout=timeout_s,
        check=False,
    )
