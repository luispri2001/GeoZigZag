"""Supervise the separately staged, local simulation. Manual/PTY ARM remains required."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pty
import re
import select
import shutil
import socket
import subprocess as sp
import sys
import time

from experiments.phase26.viewpoints.capture import stop, wait_for
from .runtime import GIB
from .stage import make_staged
from .capture import HERE

_ARM_RE = re.compile(r"ARM ([0-9a-f]{8})")


def run_controller_with_pty(
    cmd: list[str],
    *,
    env: dict[str, str],
    log_path: Path,
    recorder_proc: sp.Popen | None = None,
    sim_proc: sp.Popen | None = None,
    root_for_disk: Path | None = None,
    deadline_s: float = 1200.0,
    min_free_bytes: int = 16 * GIB,
) -> int:
    """Spawn mission controller attached to a real PTY and complete ARM handshake."""
    directory = log_path.parent
    if (len(cmd) != 5 or cmd[:4] != ["bash", str(HERE / "isolated.sh"), "mission", str(directory)]
            or env.get("GZZ3_SCENE") != "maize" or env.get("PATH") != "/usr/bin:/bin"
            or sim_proc is None or recorder_proc is None or root_for_disk is None
            or sim_proc.poll() is not None or recorder_proc.poll() is not None
            or not directory.resolve().is_relative_to(root_for_disk.resolve())):
        raise ValueError("PTY requires the isolated local maize supervisor")
    pre = json.loads((directory / "preflight.json").read_text())
    if (pre.get("status") != "PASS" or not pre.get("gates") or not all(pre["gates"].values())
            or hashlib.sha256((directory / "mission.json").read_bytes()).hexdigest() != cmd[-1]):
        raise ValueError("Missing simulator preflight or changed mission")
    master_fd, slave_fd = pty.openpty()
    armed = False
    buf = ""
    deadline = time.monotonic() + deadline_s
    try:
        with log_path.open("x", encoding="utf-8", buffering=1) as log:
            proc = sp.Popen(
                cmd,
                env=env,
                stdin=slave_fd,
                stdout=slave_fd,
                stderr=slave_fd,
                close_fds=True,
                start_new_session=True,
            )
            os.close(slave_fd)
            slave_fd = -1
            try:
                while proc.poll() is None:
                    if recorder_proc is not None and recorder_proc.poll() is not None:
                        raise RuntimeError("Recorder exited unexpectedly")
                    if sim_proc is not None and sim_proc.poll() is not None:
                        raise RuntimeError("Simulator exited unexpectedly")
                    if root_for_disk is not None and shutil.disk_usage(root_for_disk).free < min_free_bytes:
                        raise RuntimeError("Storage reserve reached")
                    if time.monotonic() > deadline:
                        raise RuntimeError("Mission wall deadline exceeded")
                    ready, _, _ = select.select([master_fd], [], [], 0.25)
                    if ready:
                        try:
                            chunk = os.read(master_fd, 4096).decode("utf-8", errors="replace")
                        except OSError:
                            chunk = ""
                        if chunk:
                            log.write(chunk)
                            if not armed:
                                buf += chunk
                                m = _ARM_RE.search(buf)
                                if m:
                                    # Wait briefly so recorder DDS discovery is stable.
                                    time.sleep(1.0)
                                    os.write(master_fd, f"ARM {m.group(1)}\n".encode("ascii"))
                                    armed = True
                # Drain remaining output
                while True:
                    ready, _, _ = select.select([master_fd], [], [], 0.1)
                    if not ready:
                        break
                    try:
                        chunk = os.read(master_fd, 4096).decode("utf-8", errors="replace")
                    except OSError:
                        break
                    if not chunk:
                        break
                    log.write(chunk)
                return int(proc.returncode)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(20)
                    except sp.TimeoutExpired:
                        proc.kill()
                        proc.wait(5)
    finally:
        if slave_fd >= 0:
            os.close(slave_fd)
        os.close(master_fd)


def execute(
    root: Path,
    path: Path,
    stage: Path,
    digest: str,
    *,
    candidate_path: Path | None = None,
    fixes_path: Path | None = None,
    replay_manifest_path: Path | None = None,
    cornfield_opts_path: Path | None = None,
    reviewed_world: Path | None = None,
    record_video: bool = True,
    auto_arm_pty: bool = False,
    video_fps: float = 10.0,
    video_key_interval_s: float = 25.0,
    deadline_s: float = 1500.0,
) -> int:
    if not auto_arm_pty and not sys.stdin.isatty():
        raise RuntimeError("Need a terminal (or --auto-arm-pty)")
    if shutil.disk_usage(root).free < 19 * GIB:
        raise RuntimeError("Need a 4 GiB budget above the 15 GiB storage floor")
    candidate_path = Path(candidate_path).resolve() if candidate_path else (root / "replay03/candidate_imu.json").resolve()
    fixes_path = Path(fixes_path).resolve() if fixes_path else (root / "fixes01/corner_fixes.json").resolve()
    replay_manifest_path = Path(replay_manifest_path).resolve() if replay_manifest_path else (candidate_path.parent / "manifest.json").resolve()
    if hashlib.sha256(candidate_path.read_bytes()).hexdigest() != digest:
        raise RuntimeError("Mission changed")
    if not json.loads((stage.parent / "comparison.json").read_text())["scenario_only_pass"]:
        raise RuntimeError("Rejected geometry")
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1", 11566))
    if sp.run(["pgrep", "-x", "gzserver"]).returncode == 0 or (path / "world").exists():
        raise RuntimeError("Active Gazebo or reused output")
    env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        GZZ_SIM_INSTALL=str(root / "install"),
        GZZ_POSE_PLUGIN=str(root / "libgzz_pose.so"),
        GZZ3_CONTACTS=str(root / "libcontacts.so"),
        GZZ3_SCENE="maize",
    )
    if cornfield_opts_path is not None:
        env["GZZ3_CORNFIELD_OPTS"] = str(Path(cornfield_opts_path).resolve(strict=True))
    path.mkdir(parents=True, exist_ok=False)
    status = dict(
        candidate_sha256=digest,
        stage_sha256=hashlib.sha256(stage.read_bytes()).hexdigest(),
        candidate_path=str(candidate_path),
        fixes_path=str(fixes_path),
        auto_arm_pty=bool(auto_arm_pty),
        record_video=bool(record_video),
    )
    sim = rec = vid = controller = None
    with (path / "display.log").open("x") as log:
        display = sp.Popen(
            ["Xvfb", "-displayfd", "1", "-nolisten", "tcp", "-screen", "0", "1024x768x24"],
            stdout=sp.PIPE, stderr=log, start_new_session=True,
        )

    def start(action, *args):
        with (path / (action + ".log")).open("x") as log:
            return sp.Popen(
                ["bash", str(HERE / "isolated.sh"), action, str(path), *args],
                env=env, stdin=sp.DEVNULL, stdout=log, stderr=sp.STDOUT, start_new_session=True,
            )

    try:
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("Display timeout")
        env["DISPLAY"] = ":" + str(int(display.stdout.readline()))
        sim = start("launch", str(stage), "true" if record_video else "false")
        wait_for(sim, path / "launch.log", "Publishing odom transforms", 60)
        # Compare static scenario assets outside the sensor/control processes.
        if reviewed_world is not None:
            from xml.etree import ElementTree as ET
            def models(world):
                return [ET.tostring(x) for x in ET.parse(world).findall("./world/model")]
            expected = models(reviewed_world)
            if not expected or expected != models(path / "world/field.world"):
                raise RuntimeError("Staged world differs from the reviewed field")
            status["reviewed_models_sha256"] = hashlib.sha256(b"".join(expected)).hexdigest()
        rec = start("mission_record")
        wait_for(rec, path / "mission_record.log", "Subscribed to topic '/wildboar_sim/odom'", 25)
        if record_video:
            vid = start("video", f"{video_fps:.2f}", f"{video_key_interval_s:.2f}")
        sp.run(["bash", str(HERE / "isolated.sh"), "preflight", str(path)], env=env, check=True, timeout=25)
        pre = json.loads((path / "preflight.json").read_text())
        if pre["status"] != "PASS" or not all(pre["gates"].values()):
            raise RuntimeError("Preflight failed")
        mission_digest = make_staged(
            root, path, stage.parent, pre,
            candidate_path=candidate_path,
            fixes_path=fixes_path,
            replay_manifest_path=replay_manifest_path,
        )
        status["mission_sha256"] = mission_digest
        mission_cmd = ["bash", str(HERE / "isolated.sh"), "mission", str(path), mission_digest]
        if auto_arm_pty:
            status["controller_rc"] = run_controller_with_pty(
                mission_cmd,
                env=env,
                log_path=path / "controller.log",
                recorder_proc=rec,
                sim_proc=sim,
                root_for_disk=root,
                deadline_s=deadline_s,
            )
        else:
            controller = sp.Popen(mission_cmd, env=env)
            deadline = time.monotonic() + deadline_s
            while controller.poll() is None:
                if (rec.poll() is not None or sim.poll() is not None or
                        shutil.disk_usage(root).free < 16 * GIB or time.monotonic() > deadline):
                    raise RuntimeError("Runtime supervision failed")
                time.sleep(0.25)
            status["controller_rc"] = controller.returncode
        time.sleep(2.1)
    finally:
        if controller and controller.poll() is None:
            controller.terminate()
            controller.wait(20)
        for key, proc in (("video", vid), ("recorder", rec), ("sim", sim), ("display", display)):
            status[key] = stop(proc)
        status["bag_finalized"] = (path / "bag/metadata.yaml").exists()
        status["video_recorded"] = (path / "pov.mp4").exists()
        (path / "execution.json").write_text(json.dumps(status, indent=2) + "\n")
        lease.close()
    return int(status.get("controller_rc", 2))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("path", type=Path)
    parser.add_argument("stage", type=Path)
    parser.add_argument("digest")
    parser.add_argument("--candidate", type=Path)
    parser.add_argument("--fixes", type=Path)
    parser.add_argument("--replay-manifest", type=Path)
    parser.add_argument("--cornfield-opts", type=Path)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--auto-arm-pty", action="store_true")
    parser.add_argument("--video-fps", type=float, default=10.0)
    parser.add_argument("--video-key-interval-s", type=float, default=25.0)
    parser.add_argument("--deadline-s", type=float, default=1500.0)
    args = parser.parse_args(argv)
    return execute(
        args.root.resolve(),
        args.path.resolve(),
        args.stage.resolve(),
        args.digest,
        candidate_path=args.candidate,
        fixes_path=args.fixes,
        replay_manifest_path=args.replay_manifest,
        cornfield_opts_path=args.cornfield_opts,
        record_video=not args.no_video,
        auto_arm_pty=args.auto_arm_pty,
        video_fps=args.video_fps,
        video_key_interval_s=args.video_key_interval_s,
        deadline_s=args.deadline_s,
    )


if __name__ == "__main__":
    raise SystemExit(main())
