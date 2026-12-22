"""Supervise the separately staged, local simulation. Manual ARM remains required."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess as sp
import sys
import time

from experiments.phase26.viewpoints.capture import stop,wait_for
from .runtime import GIB
from .stage import make_staged
from .capture import HERE


def execute(root, path, stage, digest):
    if not sys.stdin.isatty() or shutil.disk_usage(root).free < 19*GIB:
        raise RuntimeError("Need a terminal and a 4 GiB budget above the storage floor")
    if hashlib.sha256((root/"replay03/candidate_imu.json").read_bytes()).hexdigest()!=digest:
        raise RuntimeError("Mission changed")
    if not json.loads((stage.parent/"comparison.json").read_text())["scenario_only_pass"]:
        raise RuntimeError("Rejected geometry")
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1",11566))
    if sp.run(["pgrep","-x","gzserver"]).returncode==0 or (path/"world").exists():
        raise RuntimeError("Active Gazebo or reused output")
    env=dict(HOME=os.environ["HOME"],USER=os.environ["USER"],PATH="/usr/bin:/bin",
             GZZ_SIM_INSTALL=str(root/"install"),GZZ_POSE_PLUGIN=str(root/"libgzz_pose.so"),
             GZZ3_CONTACTS=str(root/"libcontacts.so"),GZZ3_SCENE="maize")
    path.mkdir()
    status=dict(candidate_sha256=digest,stage_sha256=hashlib.sha256(stage.read_bytes()).hexdigest())
    sim=rec=controller=None
    with (path/"display.log").open("x") as log:
        display=sp.Popen(["Xvfb","-displayfd","1","-nolisten","tcp","-screen","0","1024x768x24"],
                         stdout=sp.PIPE,stderr=log,start_new_session=True)
    def start(action):
        with (path/(action+".log")).open("x") as log:
            return sp.Popen(["bash",str(HERE/"isolated.sh"),action,str(path),str(stage)],
                            env=env,stdin=sp.DEVNULL,stdout=log,stderr=sp.STDOUT,start_new_session=True)
    try:
        if not select.select([display.stdout],[],[],5)[0]:
            raise RuntimeError("Display timeout")
        env["DISPLAY"]=":"+str(int(display.stdout.readline()))
        sim=start("launch")
        wait_for(sim,path/"launch.log","Publishing odom transforms",50)
        rec=start("mission_record")
        wait_for(rec,path/"mission_record.log","Subscribed to topic '/wildboar_sim/odom'",20)
        sp.run(["bash",str(HERE/"isolated.sh"),"preflight",str(path)],env=env,check=True,timeout=22)
        pre=json.loads((path/"preflight.json").read_text())
        if pre["status"]!="PASS" or not all(pre["gates"].values()):
            raise RuntimeError("Preflight failed")
        digest=make_staged(root,path,stage.parent,pre)
        status["mission_sha256"]=digest
        controller=sp.Popen(["bash",str(HERE/"isolated.sh"),"mission",str(path),digest],env=env)
        deadline=time.monotonic()+1200
        while controller.poll() is None:
            if (rec.poll() is not None or sim.poll() is not None or
                shutil.disk_usage(root).free < 16*GIB or time.monotonic()>deadline):
                raise RuntimeError("Runtime supervision failed")
            time.sleep(.25)
        status["controller_rc"]=controller.returncode
        time.sleep(2.1)
    finally:
        if controller and controller.poll() is None:
            controller.terminate()
            controller.wait(20)
        for key,proc in (("recorder",rec),("sim",sim),("display",display)):
            status[key]=stop(proc)
        status["bag_finalized"]=(path/"bag/metadata.yaml").exists()
        (path/"execution.json").write_text(json.dumps(status,indent=2))
        lease.close()
    return status["controller_rc"]


if __name__=="__main__":
    raise SystemExit(execute(*[Path(p).resolve() for p in sys.argv[1:4]],sys.argv[4]))
