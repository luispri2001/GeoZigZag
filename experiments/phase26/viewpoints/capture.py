"""Sequential simulator captures. Keep Xvfb alive through Gazebo shutdown."""

import json
import os
from pathlib import Path
import select
import signal
import subprocess as sp
import sys
import time

HERE = Path(__file__).parent
BASE = HERE.parent
SCENES = {
    "nominal": ("ros2/geozigzag_gazebo/config/scenarios/baseline.yaml", "0.0"),
    "holdout": (str(BASE / "holdout.yaml"), "0.6108652381980153"),
}


def wait_for(process, file, phrase, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end and process.poll() is None:
        if phrase in file.read_text(errors="replace"):
            return
        time.sleep(0.25)
    raise RuntimeError(f"{phrase!r} absent from {file}")


def stop(process, limit=14):
    if process and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(limit)
        except sp.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(5)
            except sp.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    return process.returncode if process else None


def capture(path, world, mode, *, profile=None, pose_plugin=None, sim_install=None):
    path.mkdir(parents=True)
    env = {key: os.environ[key] for key in ("HOME", "USER")}
    env.update(PATH="/usr/local/bin:/usr/bin:/bin", GZZ_SIM_CLEAN="yes")
    scenario, yaw = SCENES[world]
    spec = BASE / "straight.yaml" if mode == "longitudinal" else HERE / (mode + ".yaml")
    if profile is not None:
        spec = profile
    if pose_plugin is not None:
        env["GZZ_POSE_PLUGIN"] = str(pose_plugin)
    if sim_install is not None:
        env["GZZ_SIM_INSTALL"] = str(sim_install)
    status = {}
    sim = rec = runner = None
    with (path / "xvfb.log").open("w") as log:
        display = sp.Popen(
            [
                "Xvfb",
                "-displayfd",
                "1",
                "-nolisten",
                "tcp",
                "-screen",
                "0",
                "1024x768x24",
            ],
            stdout=sp.PIPE,
            stderr=log,
            start_new_session=True,
        )
        try:
            if not select.select([display.stdout], [], [], 5)[0]:
                raise RuntimeError("Xvfb startup timeout")
            env["DISPLAY"] = ":" + str(int(display.stdout.readline()))

            def start(action, *args):
                cmd = ["bash", str(BASE / "sim.sh"), action, str(path), scenario, *args]
                with (path / (action + ".log")).open("w") as log:
                    return sp.Popen(
                        cmd,
                        stdout=log,
                        stderr=sp.STDOUT,
                        env=env,
                        start_new_session=True,
                    )

            sim = start("launch")
            wait_for(sim, path / "launch.log", "Publishing odom transforms", 25)
            time.sleep(3)  # allow DDS discovery after camera plugin startup
            rec = start("record")
            wait_for(
                rec, path / "record.log", "All requested topics are subscribed", 15
            )
            runner = start("drive", str(spec), yaw)
            status["runner"] = runner.wait(68)
            if status["runner"] != 0:
                raise RuntimeError("Observation runner failed")
        except Exception as exc:
            status["failure"] = str(exc)
        finally:
            status["runner_shutdown"] = stop(runner)
            status["recorder"] = stop(rec)
            status["bag_finalized"] = (path / "bag/metadata.yaml").exists()
            status["launch"] = stop(sim)
            status["xvfb"] = stop(display, 4)
            (path / "capture.json").write_text(json.dumps(status, indent=2))
    print(path.name, status, flush=True)


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    for scene in SCENES:
        for mode in ("longitudinal", "transverse", "elbow", "complement"):
            if len(sys.argv) > 2 and scene != sys.argv[2]:
                continue
            if len(sys.argv) > 3 and mode != sys.argv[3]:
                continue
            capture(root / (scene + "_" + mode), scene, mode)
