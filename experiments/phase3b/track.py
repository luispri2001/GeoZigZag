"""Isolated test and survey launch. Only the simulator receives the scene path."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess as sp
import time
from xml.etree import ElementTree as ET

from experiments.phase26.viewpoints.capture import stop, wait_for
from .benchmark import _host_gzservers, _lock


def calibration_world(source, output, domain, namespace, *, survey=False):
    if (
        domain,
        namespace,
        os.getenv("ROS_LOCALHOST_ONLY"),
        os.getenv("GAZEBO_MASTER_URI"),
    ) != (221, "/wildboar_sim", "1", "http://127.0.0.1:11566"):
        raise ValueError("Dedicated local simulator required")
    source_tree = ET.parse(source / "field.world")
    world = source_tree.find("world")
    for model in world.findall("model"):
        if not survey and model.get("name") != "soil":
            world.remove(model)
    if (
        len(world.findall("model[@name='soil']")) != 1
        or any(m.findtext("static")!="true" for m in world.findall("model"))
        or world.findall(".//plugin")
        or world.findall(".//include")
    ):
        raise ValueError("Expected a static local fixture")
    plugin = ET.SubElement(
        world,
        "plugin",
        name="track_contacts",
        filename=str(Path(os.environ["GZZ3_CONTACTS"]).resolve(strict=True)),
    )
    ET.SubElement(plugin, "output").text = str(output / "contacts.csv")
    output.mkdir(parents=True, exist_ok=False)
    path = output / "track.world"
    source_tree.write(path, encoding="unicode")
    return path


def run(scene, output, base, *, survey=None):
    lock = _lock()
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1", 11566))
    if _host_gzservers() or shutil.disk_usage(output.parent).free < 16 * 1024**3:
        raise RuntimeError("Simulator busy or storage reserve unavailable")
    output.mkdir()
    scene_info = json.loads((scene / "scene.json").read_text())
    if survey is None and scene_info["heading_deg"] != 17:
        raise ValueError("Dynamics calibration uses the 17 degree fixture")
    status = dict(scene=str(scene), terrain=scene_info.get("terrain",{"level":"T0"}),survey=str(survey) if survey else None, budget_bytes=1024**3)
    env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        GZZ_SIM_INSTALL=str(base / "install"),
    )

    def start(action):
        child = env.copy()
        if action == "launch":
            if survey:
                child["GZZ3B_SURVEY"]="1"
                child["GZZ3B_SPAWN"]=str(survey.resolve(strict=True))
            child.update(
                GZZ3B_TRACK=str(scene),
                GZZ_POSE_PLUGIN=str(base / "libgzz_pose.so"),
                GZZ3_CONTACTS=str(base / "libcontacts.so"),
            )
        with (output / (action + ".log")).open("x") as log:
            return sp.Popen(
                [
                    "bash",
                    str(Path(__file__).with_name("track.sh")),
                    action,
                    str(output),
                ],
                env=child,
                stdout=log,
                stderr=sp.STDOUT,
                start_new_session=True,
            )

    sim = drive = display = video = None
    try:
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
            start_new_session=True,
        )
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("No virtual display")
        env["DISPLAY"] = ":" + str(int(display.stdout.readline()))
        sim = start("launch")
        wait_for(sim, output / "launch.log", "Publishing odom transforms", 65)
        time.sleep(3)
        if survey:
            video=start("video")
            time.sleep(2)
        drive = start("active" if survey else "drive")
        deadline = time.monotonic() + 265
        while drive.poll() is None:
            if (
                sim.poll() is not None or (video is not None and video.poll() is not None)
                or time.monotonic() > deadline
                or shutil.disk_usage(output).free < 15.5 * 1024**3
            ):
                raise RuntimeError("Simulation, storage or time limit")
            time.sleep(0.25)
        if drive.returncode:
            raise RuntimeError("Drive failed, see drive.log")
    finally:
        for name, proc in [("drive", drive), ("video",video), ("launch", sim), ("display", display)]:
            status[name] = stop(proc)
        (output / "capture.json").write_text(json.dumps(status, indent=2))
        lease.close()
        lock.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("scene", "output", "base"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--survey", type=Path,help="Simulator-only spawn YAML for a blind headland survey")
    args = parser.parse_args()
    run(args.scene.resolve(), args.output.resolve(), args.base.resolve(),survey=args.survey)
