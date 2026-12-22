"""One local Gazebo lease, bounded wall time, recordings outside Git."""
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess as sp
import sys
import time

from experiments.phase26.viewpoints.capture import stop, wait_for
from .runtime import check_storage, GIB

HERE = Path(__file__).resolve().parent


def capture(root, name, scene, scenario, profile, yaw):
    path = root / name
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1", 11566))
    if sp.run(["pgrep", "-x", "gzserver"]).returncode == 0:
        raise RuntimeError("Another simulator is active")
    corners = Path(profile).name == "corners.yaml"
    # Perimeter survey records navigation sensors only (2 MiB/s conservative).
    estimate = 2 * 1024**2 * 240 if corners else check_storage(shutil.disk_usage(root).free, 100)
    if shutil.disk_usage(root).free < 15 * GIB + estimate:
        raise RuntimeError("Storage reserve")
    path.mkdir()
    env = dict(HOME=os.environ["HOME"], USER=os.environ["USER"], PATH="/usr/bin:/bin",
               GZZ_SIM_INSTALL=str(root/"install"), GZZ_POSE_PLUGIN=str(root/"libgzz_pose.so"),
               GZZ3_CONTACTS=str(root/"libcontacts.so"), GZZ3_SCENE=scene)
    env["GZZ3_CORNERS"] = "1" if corners else "0"
    status = dict(estimate_bytes=estimate, scene=scene, scenario=str(scenario), profile=str(profile))
    sim = rec = runner = None
    def start(action, *args):
        with (path / (action + ".log")).open("x") as log:
            return sp.Popen(["bash", str(HERE/"isolated.sh"), action, str(path), str(scenario), *args],
                            stdout=log, stderr=sp.STDOUT, env=env, start_new_session=True)
    with (path/"display.log").open("x") as log:
        display = sp.Popen(["Xvfb", "-displayfd", "1", "-nolisten", "tcp", "-screen", "0", "1024x768x24"],
                           stdout=sp.PIPE, stderr=log, start_new_session=True)
    try:
        import select
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("Display timeout")
        env["DISPLAY"] = ":" + str(int(display.stdout.readline()))
        sim = start("launch")
        wait_for(sim, path/"launch.log", "Publishing odom transforms", 50)
        time.sleep(3)
        rec = start("record")
        wait_for(rec, path/"record.log", "All requested topics are subscribed", 18)
        runner = start("drive", str(profile), str(yaw))
        end = time.monotonic() + (225 if corners else 76)
        while runner.poll() is None:
            if rec.poll() is not None or sim.poll() is not None or time.monotonic() > end:
                raise RuntimeError("Lost recording, simulator or deadline")
            if shutil.disk_usage(root).free < 16 * GIB:
                raise RuntimeError("Storage reserve")
            time.sleep(.25)
        if runner.returncode:
            raise RuntimeError("Acquisition failed")
        status["completed"] = True
    except BaseException as exc:
        status["failure"] = str(exc)
        raise
    finally:
        for key, proc in (("runner",runner),("recorder",rec),("sim",sim),("display",display)):
            status[key] = stop(proc)
        status["finalized"] = (path/"bag/metadata.yaml").exists()
        (path/"capture.json").write_text(json.dumps(status, indent=2))
        lease.close()


if __name__ == "__main__":
    capture(Path(sys.argv[1]).resolve(), *sys.argv[2:])
