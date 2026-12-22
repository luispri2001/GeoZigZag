"""Run one guarded, headless Phase 3B camera acquisition in Gazebo Classic.

This command deliberately runs one scene only. It refuses to start while any
host ``gzserver`` is present, holds a host-wide advisory lock for the entire
simulator lifetime, and stops after every camera has saved three JPEG frames
and at least three simulated seconds have elapsed. No ROS or robot is started.
"""

from __future__ import annotations

import argparse
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import TextIO

from .preview import prepare


LOCK_PATH = Path("/tmp/geozigzag_phase3b_gzserver.lock")
RESERVE_BYTES = 15 * 1024**3
CAMERA_FRAME_SIZES = {
    "aerial": (960, 720),
    "exterior": (960, 720),
    "robot_height": (640, 480),
    "zed_headland": (640, 480),
    "interior": (640, 480),
}
MIN_FRAME_SETS = 3
MIN_SIM_TIME_S = 3.0
DEFAULT_TIMEOUT_S = 180.0
SHUTDOWN_GRACE_S = 15.0


def _process_exe(pid: int) -> str | None:
    try:
        return os.readlink(f"/proc/{pid}/exe")
    except OSError:
        return None


def _host_gzservers() -> list[int]:
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        exe = _process_exe(int(entry.name))
        if exe and re.fullmatch(r"gzserver(?:-[0-9.]+)?", Path(exe).name):
            found.append(int(entry.name))
    return found


def _available_bytes(path: Path) -> int:
    return shutil.disk_usage(path).free


def _estimated_bytes(world_bytes: int, budget_bytes: int) -> dict[str, int]:
    raw_frames = (
        sum(width * height * 3 for width, height in CAMERA_FRAME_SIZES.values())
        * MIN_FRAME_SETS
    )
    # JPEGs are normally smaller. Budget twice the uncompressed payload plus
    # one source-world copy and 20% headroom for simulator logs and metadata.
    estimated = int((2 * raw_frames + world_bytes) * 1.2)
    return {
        "raw_frame_payload_bytes": raw_frames,
        "estimated_acquisition_bytes": estimated,
        "budget_bytes": budget_bytes,
    }


def _lock() -> TextIO:
    handle = LOCK_PATH.open("a+", encoding="utf-8")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        handle.close()
        raise RuntimeError(f"another Phase 3B Gazebo run holds {LOCK_PATH}") from exc
    handle.seek(0)
    handle.truncate()
    handle.write(f"pid={os.getpid()}\n")
    handle.flush()
    return handle


def _choose_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def _read_stat_values(text: str) -> tuple[float | None, float | None]:
    """Read Gazebo protobuf DebugString or simple `key: seconds` stats text."""
    fields = [field.strip() for field in text.strip().split(",")]
    if len(fields) >= 4:
        try:
            return float(fields[1]), float(fields[2])
        except ValueError:
            pass

    def value(key: str) -> float | None:
        # DebugString form: sim_time { sec: 1 nsec: 250000000 }
        match = re.search(
            rf"\b{key}\s*\{{\s*sec\s*:\s*(-?\d+)\s+nsec\s*:\s*(-?\d+)", text
        )
        if match:
            return int(match.group(1)) + int(match.group(2)) / 1e9
        # Some Gazebo builds print a single floating duration instead.
        match = re.search(rf"\b{key}\s*:\s*(-?\d+(?:\.\d+)?)", text)
        if match:
            return float(match.group(1))
        return None

    return value("sim_time"), value("real_time")


def _stats_reader(
    proc: subprocess.Popen[str], lines: deque[str], raw_stats: TextIO
) -> None:
    assert proc.stdout is not None
    for line in proc.stdout:
        line = line.rstrip("\r\n")
        lines.append(line)
        raw_stats.write(line + "\n")
        raw_stats.flush()


def _wait_master(
    port: int, server: subprocess.Popen[str], timeout_s: float = 20.0
) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if server.poll() is not None:
            raise RuntimeError(
                f"gzserver exited before its Gazebo master became ready ({server.returncode})"
            )
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.25):
                return
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(
        f"Gazebo master did not listen on 127.0.0.1:{port} within {timeout_s:g}s"
    )


def _process_group_rss_bytes(pgid: int) -> int:
    total = 0
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text(encoding="ascii")
            fields = stat[stat.rfind(")") + 2 :].split()
            process_group = int(fields[2])
            if process_group != pgid:
                continue
            status = (entry / "status").read_text(encoding="ascii", errors="replace")
            match = re.search(r"^VmRSS:\s+(\d+)\s+kB$", status, re.MULTILINE)
            if match:
                total += int(match.group(1)) * 1024
        except (OSError, ValueError, IndexError):
            continue
    return total


def _counts(out_dir: Path) -> dict[str, int]:
    result = {}
    for name in CAMERA_FRAME_SIZES:
        path = out_dir / "images" / name
        result[name] = (
            sum(
                1
                for candidate in path.iterdir()
                if candidate.is_file() and candidate.suffix.lower() in {".jpg", ".jpeg"}
            )
            if path.is_dir()
            else 0
        )
    return result


def _kill_group(proc: subprocess.Popen[str]) -> str:
    """Bound shutdown: SIGINT, then TERM and KILL if the process group remains."""
    if proc.poll() is not None:
        return "already_exited"
    try:
        # Xvfb must remain alive until Ogre has released its GL context.
        for pid in _host_gzservers():
            if os.getpgid(pid) == proc.pid:
                os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        return "already_exited"
    try:
        proc.wait(timeout=SHUTDOWN_GRACE_S)
        return "sigint"
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        proc.wait(timeout=1)
        return "sigint_then_term"
    try:
        proc.wait(timeout=2)
        return "sigint_then_term"
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait(timeout=2)
    return "sigint_then_term_then_kill"


def run(
    scene_dir: Path,
    out_dir: Path,
    *,
    budget_gib: float = 1.0,
    timeout_s: float = DEFAULT_TIMEOUT_S,
) -> Path:
    scene_dir = scene_dir.resolve()
    out_dir = out_dir.resolve()
    if out_dir.exists() and (not out_dir.is_dir() or any(out_dir.iterdir())):
        raise FileExistsError(f"OUT_DIR must be new or empty: {out_dir}")
    if not math.isfinite(budget_gib) or budget_gib <= 0:
        raise ValueError("budget_gib must be finite and positive")
    if not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("timeout_s must be finite and positive")
    if not (out_dir.parent / ".").is_dir():
        raise FileNotFoundError(f"output parent does not exist: {out_dir.parent}")
    gzserver = shutil.which("gzserver")
    xvfb_run = shutil.which("xvfb-run")
    gz = shutil.which("gz")
    if not gzserver or not xvfb_run or not gz:
        raise FileNotFoundError("requires gzserver, gz, and xvfb-run on PATH")
    source_world = scene_dir / "field.world"
    if not source_world.is_file():
        raise FileNotFoundError(f"missing source world: {source_world}")
    budget_bytes = int(budget_gib * 1024**3)
    estimate = _estimated_bytes(source_world.stat().st_size, budget_bytes)
    if budget_bytes < estimate["estimated_acquisition_bytes"]:
        raise ValueError(
            f"budget {budget_gib:g} GiB is below estimated acquisition size "
            f"{estimate['estimated_acquisition_bytes'] / 1024**3:.3f} GiB"
        )
    # Disk check before creating OUT_DIR and again after lock acquisition.
    free = _available_bytes(out_dir.parent)
    required = RESERVE_BYTES + budget_bytes
    if free < required:
        raise OSError(
            f"insufficient free disk: {free / 1024**3:.2f} GiB available; "
            f"need 15 GiB reserve + {budget_gib:g} GiB budget"
        )

    lock_handle = _lock()
    server: subprocess.Popen[str] | None = None
    stats: subprocess.Popen[str] | None = None
    shutdown = "not_started"
    try:
        prior = _host_gzservers()
        if prior:
            raise RuntimeError(
                f"refusing to start: host already has gzserver PID(s) {prior}"
            )
        free = _available_bytes(out_dir.parent)
        if free < required:
            raise OSError(
                "free disk space dropped below the 15 GiB reserve plus acquisition budget"
            )
        out_dir.mkdir(parents=True, exist_ok=True)
        derived_world = prepare(scene_dir, out_dir)
        port = _choose_port()
        env = os.environ.copy()
        env.update(
            {
                "HOME": str(out_dir),
                "GAZEBO_MASTER_URI": f"http://127.0.0.1:{port}",
                "GAZEBO_IP": "127.0.0.1",
                "GAZEBO_MODEL_DATABASE_URI": "",
                "LIBGL_ALWAYS_SOFTWARE": "1",
                "MESA_LOADER_DRIVER_OVERRIDE": "llvmpipe",
                "ROS_LOCALHOST_ONLY": "1",
            }
        )
        started = time.monotonic()
        log_path = out_dir / "gzserver.log"
        with log_path.open("w", encoding="utf-8") as log:
            server = subprocess.Popen(
                [xvfb_run, "-a", gzserver, "--verbose", str(derived_world)],
                cwd=out_dir,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            _wait_master(port, server)
            stats = subprocess.Popen(
                [gz, "stats", "-p"],
                cwd=out_dir,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
            stat_lines: deque[str] = deque(maxlen=200)
            stats_path = out_dir / "gz_stats.csv"
            raw_stats = stats_path.open("w", encoding="utf-8")
            reader = threading.Thread(
                target=_stats_reader, args=(stats, stat_lines, raw_stats), daemon=True
            )
            reader.start()
            latest_sim: float | None = None
            latest_real: float | None = None
            max_rss = 0
            complete = False
            deadline = started + timeout_s
            while time.monotonic() < deadline:
                if server.poll() is not None:
                    log.flush()
                    raise RuntimeError(
                        f"gzserver exited early with status {server.returncode}"
                    )
                if _available_bytes(out_dir) < RESERVE_BYTES:
                    raise OSError(
                        "acquisition stopped to preserve the hard 15 GiB free-space reserve"
                    )
                max_rss = max(max_rss, _process_group_rss_bytes(server.pid))
                for line in tuple(stat_lines):
                    sim_value, real_value = _read_stat_values(line)
                    if sim_value is not None:
                        latest_sim = sim_value
                    if real_value is not None:
                        latest_real = real_value
                counts = _counts(out_dir)
                complete = (
                    latest_sim is not None
                    and latest_sim >= MIN_SIM_TIME_S
                    and all(count >= MIN_FRAME_SETS for count in counts.values())
                )
                if complete:
                    break
                time.sleep(0.2)
            observed_counts = _counts(out_dir)
            wall_elapsed = time.monotonic() - started
            shutdown = _kill_group(server)
            stats.terminate()
            try:
                stats.wait(timeout=2)
            except subprocess.TimeoutExpired:
                stats.kill()
                stats.wait(timeout=2)
            reader.join(timeout=1)
            raw_stats.close()
            if server.returncode != 0:
                raise RuntimeError(
                    f"Unclean Gazebo exit {server.returncode} ({shutdown})"
                )
            if not complete:
                raise TimeoutError(
                    f"acquisition timed out after {timeout_s:g}s: sim_time={latest_sim}, "
                    f"JPEG counts={observed_counts}"
                )
            manifest_path = out_dir / "benchmark.json"
            manifest = {
                "schema": "geozigzag.phase3b.benchmark.v1",
                "status": "captured",
                "source_scene": str(scene_dir),
                "derived_world": str(derived_world),
                "gazebo_master_uri": env["GAZEBO_MASTER_URI"],
                "frames_per_camera": observed_counts,
                "sim_time_s": latest_sim,
                "real_time_s": latest_real,
                "wall_elapsed_s": wall_elapsed,
                "peak_process_group_rss_bytes": max_rss,
                "minimum_sim_time_s": MIN_SIM_TIME_S,
                "minimum_frame_sets": MIN_FRAME_SETS,
                "disk_free_before_bytes": free,
                "disk_reserve_bytes": RESERVE_BYTES,
                "budget_bytes": budget_bytes,
                **estimate,
                "shutdown": shutdown,
                "gazebo_log": str(log_path),
                "raw_stats_csv": str(stats_path),
            }
            manifest_path.write_text(
                json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8"
            )
            return manifest_path
    finally:
        if server is not None and server.poll() is None:
            shutdown = _kill_group(server)
        if stats is not None and stats.poll() is None:
            stats.terminate()
            try:
                stats.wait(timeout=2)
            except subprocess.TimeoutExpired:
                stats.kill()
                stats.wait(timeout=2)
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)
        lock_handle.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "scene_dir",
        type=Path,
        help="generated scene directory with field.world and scene.json",
    )
    parser.add_argument("out_dir", type=Path, help="new dedicated output directory")
    parser.add_argument(
        "--budget-gib",
        type=float,
        default=1.0,
        help="reserved output budget in GiB (default: 1; plus a hard 15 GiB free-space reserve)",
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=DEFAULT_TIMEOUT_S,
        help=f"bounded capture timeout in seconds (default: {DEFAULT_TIMEOUT_S:g})",
    )
    args = parser.parse_args(argv)
    try:
        manifest = run(
            args.scene_dir,
            args.out_dir,
            budget_gib=args.budget_gib,
            timeout_s=args.timeout_s,
        )
    except (OSError, RuntimeError, ValueError, TimeoutError) as exc:
        print(f"benchmark: error: {exc}", file=sys.stderr)
        return 2
    print(manifest)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
