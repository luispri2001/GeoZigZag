"""Single-Gazebo Phase 3C end-to-end validation driven through GeoZigZag Studio API + stock Nav2.

Runs ONE isolated Gazebo instance (ROS_DOMAIN_ID=221, port 11566) with ZERO restarts,
ZERO teleportation, and ZERO operational ground truth:
  1. Start GeoZigZag Studio HTTP server (geozigzag.web_server).
  2. Connect robot via POST /api/auto-recon/robot/connect.
  3. Run active automatic reconnaissance via POST /api/auto-recon/sessions.
  4. Generate & export standard WGS84 GPS mission via POST /api/auto-recon/sessions/<id>/plan
     (original geozigzag.robot_coverage + geozigzag.export).
  5. Capture real Playwright Studio UI screenshot (studio_mission.png).
  6. Bring up stock robot_localization + Nav2 stack (phase3c_nav2.launch.py) on the SAME Gazebo.
  7. Execute standard waypoints.yaml via POST /api/auto-recon/sessions/<id>/execute (Nav2 /fromLL).
  8. Capture real Playwright Studio UI screenshot (studio_executed.png).
  9. Stop simulator cleanly and run offline GPS accuracy evaluation + frame-synchronized videos.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess as sp
import sys
import time
from typing import Any
import urllib.error
import urllib.request

from experiments.phase26.viewpoints.capture import stop, wait_for
from experiments.phase3a.runtime import GIB
from experiments.phase3b.benchmark import _host_gzservers, _lock
from experiments.phase3b.e2e import _write_simulator_spawn_yaml
from .eval_phase3c import evaluate_phase3c_run, render_synchronized_videos
from .scenarios import build_phase3c_specs, ensure_phase3c_scene


ROOT = Path(__file__).resolve().parents[2]
P3B_HERE = ROOT / "experiments" / "phase3b"
NODE_BIN = Path("/home/robotica/.lmstudio/.internal/utils/node")
PLAYWRIGHT_NODE_PATH = "/home/robotica/.cache/codex-mcp/playwright/node_modules"
CHROME_PATH = "/usr/bin/google-chrome"


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _api_json(url: str, *, method: str = "GET", body: dict | None = None, timeout: float = 15.0) -> dict[str, Any]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _capture_studio_screenshot(studio_url: str, session_id: str, out_png: Path) -> bool:
    if not NODE_BIN.is_file() or not Path(CHROME_PATH).is_file():
        return False
    js = r"""
const { chromium } = require("playwright");
(async () => {
  const [url, sessionId, outPath] = process.argv.slice(1);
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, reducedMotion: "reduce", ignoreHTTPSErrors: true });
    await page.goto(url, { waitUntil: "domcontentloaded" });
    await page.locator(".leaflet-zoom-animated").first().waitFor({ state: "attached", timeout: 10000 });
    await page.locator("#arSessionSelect").waitFor({ state: "visible", timeout: 10000 });
    await page.waitForFunction((sid) => {
      const sel = document.getElementById("arSessionSelect");
      return sel && [...sel.options].some(o => o.value === sid);
    }, sessionId, { timeout: 10000 });
    await page.locator("#arSessionSelect").selectOption(sessionId);
    await page.waitForTimeout(2200);
    await page.screenshot({ path: outPath, animations: "disabled" });
  } finally {
    await browser.close();
  }
})().catch(err => { console.error(err); process.exit(1); });
"""
    env = os.environ.copy()
    env["NODE_PATH"] = PLAYWRIGHT_NODE_PATH
    env["CHROME_PATH"] = CHROME_PATH
    try:
        sp.run(
            [str(NODE_BIN), "-e", js, f"{studio_url}?mode=coverage&source=auto_recon&terrain=off", session_id, str(out_png)],
            env=env,
            check=True,
            timeout=35,
            stdout=sp.DEVNULL,
            stderr=sp.PIPE,
        )
        return out_png.is_file()
    except Exception as exc:
        print(f"[phase3c] Studio screenshot warning ({out_png.name}): {exc}", file=sys.stderr)
        return False


def run_phase3c_scenario(
    spec_id: str,
    runs_root: Path,
    sim_base: Path,
    *,
    run_suffix: str = "",
    max_recon_wall_s: float = 340.0,
    max_exec_wall_s: float = 420.0,
    headland_m: float = 1.15,
    row_exit_margin_m: float = 0.85,
    min_spacing_m: float = 3.5,
    record_navigation: bool = False,
) -> dict[str, Any]:
    specs = {s.run_id: s for s in build_phase3c_specs()}
    if spec_id not in specs:
        raise ValueError(f"Unknown Phase 3C scenario '{spec_id}'. Available: {sorted(specs)}")
    spec = specs[spec_id]

    runs_root = Path(runs_root).resolve()
    sim_base = Path(sim_base).resolve(strict=True)
    scenes_root = runs_root / "scenes"
    scene_dir = ensure_phase3c_scene(scenes_root, spec)
    run_name = f"{spec.run_id}{run_suffix}"
    run_dir = runs_root / "e2e" / run_name
    if run_dir.exists():
        raise FileExistsError(f"Refusing to overwrite existing Phase 3C run directory: {run_dir}")

    lock = _lock()
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if _host_gzservers() or shutil.disk_usage(runs_root).free < 19 * GIB:
        lease.close()
        lock.close()
        raise RuntimeError("Simulator busy or storage reserve (<19 GiB) unavailable")
    with socket.socket() as probe_sock:
        probe_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe_sock.bind(("127.0.0.1", 11566))

    run_dir.mkdir(parents=True, exist_ok=False)
    spawn_yaml = run_dir / "spawn_sim_only.yaml"
    _write_simulator_spawn_yaml(
        scene_dir, spawn_yaml,
        spawn_y_m=spec.spawn_y_m, spawn_yaw_deg=spec.spawn_yaw_deg,
    )
    scene_meta = json.loads((scene_dir / "scene.json").read_text(encoding="utf-8"))
    sessions_dir = run_dir / "studio_sessions"
    sessions_dir.mkdir(parents=True, exist_ok=True)
    session_id = f"p3c-{spec.run_id}"
    studio_port = _free_port()
    base_url = f"http://127.0.0.1:{studio_port}"

    rec: dict[str, Any] = {
        "run_name": run_name,
        "scenario_id": spec.run_id,
        "title": spec.title,
        "stage_group": spec.stage_group,
        "stage": scene_meta["stage"],
        "rows": int(scene_meta["rows"]),
        "length_m": float(scene_meta["length_m"]),
        "pitches_m": [round(b - a, 4) for a, b in zip(scene_meta["offsets_m"], scene_meta["offsets_m"][1:])],
        "heading_deg": float(scene_meta["heading_deg"]),
        "scene_dir": str(scene_dir),
        "session_id": session_id,
        "single_gazebo_no_restart": True,
        "ground_truth_used_operationally": False,
        "executor": "nav2_gps",
        "stages": {},
        "status": "RUNNING",
    }

    def _save() -> None:
        (run_dir / "result.json").write_text(json.dumps(rec, indent=2) + "\n", encoding="utf-8")

    sim_env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        GZZ_SIM_INSTALL=str(sim_base / "install"),
        GZZ_POSE_PLUGIN=str(sim_base / "libgzz_pose.so"),
        GZZ3_CONTACTS=str(sim_base / "libcontacts.so"),
    )

    sim = vid = nav2 = srv = display = recorder = None
    exec_start_sim_s: float | None = None
    started_wall = time.time()

    def _start_track(action: str, log_name: str, extra_env: dict[str, str] | None = None) -> sp.Popen:
        child = dict(sim_env)
        if extra_env:
            child.update(extra_env)
        with (run_dir / log_name).open("x") as log:
            return sp.Popen(
                ["bash", str(P3B_HERE / "track.sh"), action, str(run_dir)],
                cwd=str(ROOT),
                stdout=log,
                stderr=sp.STDOUT,
                env=child,
                start_new_session=True,
            )

    def _start_nav2() -> sp.Popen:
        nav2_cmd = (
            f"set -eo pipefail; "
            f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 LANG=C.UTF-8; "
            f"source /opt/ros/humble/setup.bash; "
            f"source {sim_base}/install/local_setup.bash; "
            f"export ROS_LOG_DIR={run_dir}/log; "
            f"exec ros2 launch geozigzag_gazebo phase3c_nav2.launch.py use_sim_time:=True"
        )
        with (run_dir / "nav2.log").open("x") as log:
            return sp.Popen(
                ["bash", "-c", nav2_cmd],
                cwd=str(ROOT),
                stdout=log,
                stderr=sp.STDOUT,
                start_new_session=True,
            )

    def _start_studio_server() -> sp.Popen:
        srv_env = os.environ.copy()
        srv_env["PYTHONPATH"] = f"{ROOT}:{srv_env.get('PYTHONPATH', '')}".rstrip(":")
        srv_env["ROS_DOMAIN_ID"] = "221"
        srv_env["ROS_LOCALHOST_ONLY"] = "1"
        srv_env["GEOZIGZAG_EXPECTED_ROS_DOMAIN_ID"] = "221"
        srv_env["GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI"] = "http://127.0.0.1:11566"
        srv_env["GEOZIGZAG_ARTIFACT_ROOT"] = str(run_dir)
        cmd = [
            sys.executable, "-m", "geozigzag.web_server",
            "--host", "127.0.0.1",
            "--port", str(studio_port),
            "--no-auto-port",
            "--no-dem",
            "--no-catastro",
            "--auto-recon-dir", str(sessions_dir),
            "--robot-ns", "/wildboar_sim",
            "--ros-domain-id", "221",
            "--use-sim-time",
            "--sim-setup-script", str(sim_base / "install/local_setup.bash"),
        ]
        with (run_dir / "studio_server.log").open("x") as log:
            return sp.Popen(
                cmd,
                cwd=str(ROOT),
                env=srv_env,
                stdout=log,
                stderr=sp.STDOUT,
                start_new_session=True,
            )

    try:
        # 1. Xvfb + Gazebo + POV recorder
        display = sp.Popen(
            ["Xvfb", "-displayfd", "1", "-nolisten", "tcp", "-screen", "0", "1024x768x24"],
            stdout=sp.PIPE, stderr=sp.DEVNULL, start_new_session=True,
        )
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("Xvfb display timeout")
        sim_env["DISPLAY"] = ":" + str(int(display.stdout.readline()))

        sim = _start_track(
            "launch", "launch.log",
            extra_env={
                "GZZ3B_TRACK": str(scene_dir),
                "GZZ3B_SURVEY": "1",
                "GZZ3B_SPAWN": str(spawn_yaml.resolve(strict=True)),
            },
        )
        wait_for(sim, run_dir / "launch.log", "Publishing odom transforms", 80)
        time.sleep(3.0)
        vid = _start_track("video", "video.log")
        time.sleep(1.5)
        rec["stages"]["gazebo"] = "ONLINE"
        _save()

        # 2. Start GeoZigZag Studio HTTP server
        srv = _start_studio_server()
        srv_deadline = time.monotonic() + 15.0
        while time.monotonic() < srv_deadline:
            try:
                urllib.request.urlopen(f"{base_url}/web/index.html", timeout=1.5).read(64)
                break
            except Exception:
                time.sleep(0.2)
        else:
            raise RuntimeError("GeoZigZag Studio server failed to start")
        rec["stages"]["studio_server"] = "ONLINE"

        # 3. Connect robot via Studio API
        robot_status = _api_json(
            f"{base_url}/api/auto-recon/robot/connect",
            method="POST",
            body={"robot_ns": "/wildboar_sim", "ros_domain_id": 221, "use_sim_time": True},
        )
        rec["robot_connect_pre_nav2"] = robot_status
        if not robot_status.get("connected"):
            raise RuntimeError(f"Robot sensors not ready: {robot_status.get('message')}")
        rec["stages"]["robot_connect"] = "CONNECTED"
        _save()

        # 4. Run active automatic reconnaissance via Studio API
        sess = _api_json(
            f"{base_url}/api/auto-recon/sessions",
            method="POST",
            body={
                "session_id": session_id,
                "max_views": 44,
                "max_travel_m": 13.0,
                "max_elapsed_s": max_recon_wall_s - 20.0,
            },
        )
        recon_deadline = time.monotonic() + max_recon_wall_s
        while sess.get("running"):
            if sim.poll() is not None:
                raise RuntimeError("Gazebo exited during automatic reconnaissance")
            if time.monotonic() > recon_deadline:
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/cancel", method="POST")
                raise RuntimeError("Reconnaissance exceeded wall deadline")
            time.sleep(1.0)
            sess = _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}")
        rec["stages"]["reconnaissance"] = sess.get("status")
        rec["recon_reason"] = sess.get("reason")
        _save()

        if sess.get("geometry") is None:
            rec["status"] = "RECON_FAILED"
            _save()
            return rec

        # 5. Generate & export standard WGS84 GPS mission via Studio API (original geozigzag.robot_coverage)
        mission = _api_json(
            f"{base_url}/api/auto-recon/sessions/{session_id}/plan",
            method="POST",
            body={
                "point_spacing_m": 0.50,
                "headland_m": headland_m,
                "clearance_m": 0.30,
                "row_exit_margin_m": row_exit_margin_m,
                "robot_kind": "skid_steer",
                "start_corner": "auto",
            },
        )
        rec["stages"]["gps_planning"] = "PLANNED"
        rec["gps_plan_summary"] = {
            "rows": mission["coverage"]["rows"],
            "waypoints": len(mission["coverage"]["waypoints"]),
            "distance_m": round(float(mission["coverage"]["distance_m"]), 3),
            "start_corner": mission["start_corner"],
            "pitches_m": mission["geometry"]["pitches_m"],
            "minimum_wall_clearance_m": mission["coverage"]["metrics"].get("minimum_wall_clearance_m"),
            "export_urls": mission.get("export_urls", {}),
        }
        _save()

        # Verify all 4 exports download over HTTP cleanly
        for fname, rel_url in mission.get("export_urls", {}).items():
            raw = urllib.request.urlopen(f"{base_url}{rel_url}", timeout=5).read()
            if len(raw) < 20:
                raise RuntimeError(f"Exported file {fname} unexpectedly empty")
        rec["stages"]["gps_export_http"] = "VERIFIED"

        # Capture real GeoZigZag Studio screenshot #1 (reconstructed rows + GPS mission)
        if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_mission.png"):
            rec["studio_mission_png"] = str(run_dir / "studio_mission.png")

        # 6. Bring up stock robot_localization + Nav2 on the SAME live Gazebo (zero restart!)
        if record_navigation:
            from experiments.phase3d.navigation import capture
            recorder = capture(run_dir, sim_base, min_spacing_m)
        nav2 = _start_nav2()
        wait_for(nav2, run_dir / "nav2.log", "Managed nodes are active", 45)
        # Wait until /fromLL is actually answering and EKF has converged (~3s sim time)
        nav2_ready_deadline = time.monotonic() + 25.0
        post_nav2_status: dict[str, Any] = {}
        while time.monotonic() < nav2_ready_deadline:
            post_nav2_status = _api_json(
                f"{base_url}/api/auto-recon/robot/connect",
                method="POST",
                body={"robot_ns": "/wildboar_sim", "ros_domain_id": 221, "use_sim_time": True},
            )
            if post_nav2_status.get("nav2_ready") and post_nav2_status.get("fromll_ready"):
                break
            time.sleep(1.0)
        rec["robot_connect_nav2"] = post_nav2_status
        if not (post_nav2_status.get("nav2_ready") and post_nav2_status.get("fromll_ready")):
            raise RuntimeError(f"Nav2 /fromLL did not become ready: {post_nav2_status.get('message')}")
        time.sleep(2.0)
        rec["stages"]["nav2_stack"] = "ACTIVE"

        if recorder is not None:
            for topic in ("/global_odom", "/plan", "/cmd_vel_nav", "/wildboar_sim/cmd_vel"):
                wait_for(recorder, run_dir / "navigation/record.log", f"Subscribed to topic '{topic}'", 10)
            if shutil.disk_usage(run_dir).free < 17 * GIB:
                raise RuntimeError("Insufficient reserve for navigation bag")

        # Estimate sim-time boundary between recon and Nav2 execution
        decision_path = sessions_dir / session_id / "recon" / "decision.json"
        dec_data = json.loads(decision_path.read_text(encoding="utf-8"))
        if dec_data.get("history"):
            exec_start_sim_s = float(dec_data["history"][-1].get("stamp_s", 0.0)) + 1.0
        _save()

        # 7. Dispatch standard waypoints.yaml to stock Nav2 via Studio API
        ex = _api_json(
            f"{base_url}/api/auto-recon/sessions/{session_id}/execute",
            method="POST",
            body={
                "executor": "nav2",
                "min_spacing_m": min_spacing_m,
                "timeout_s": max_exec_wall_s - 15.0,
            },
        )
        exec_deadline = time.monotonic() + max_exec_wall_s
        while ex.get("running"):
            if sim.poll() is not None:
                raise RuntimeError("Gazebo exited during Nav2 GPS execution")
            if recorder is not None and (recorder.poll() is not None or shutil.disk_usage(run_dir).free < 16 * GIB):
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution/cancel", method="POST")
                raise RuntimeError("Navigation recording exited or disk reserve threatened")
            if time.monotonic() > exec_deadline:
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution/cancel", method="POST")
                raise RuntimeError("Nav2 GPS execution exceeded wall deadline")
            time.sleep(1.5)
            ex = _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution")

        if recorder is not None:
            actual = ex.get("result") or {}
            if actual.get("dispatch_ns"):
                exec_start_sim_s = actual["dispatch_ns"] * 1e-9
        rec["stages"]["nav2_execution"] = ex.get("raw_status") or ex.get("status")
        rec["execution_api_summary"] = {
            "status": ex.get("status"),
            "raw_status": ex.get("raw_status"),
            "reason": ex.get("reason"),
            "completed_goals": ex.get("completed_goals"),
            "total_waypoints": ex.get("total_waypoints"),
            "elapsed_wall_s": ex.get("elapsed_wall_s"),
        }
        rec["status"] = "MISSION_COMPLETE" if ex.get("raw_status") == "MISSION_COMPLETE" else f"EXEC_{str(ex.get('raw_status') or ex.get('status')).upper()}"
        _save()

        # Capture real GeoZigZag Studio screenshot #2 (completed Nav2 GPS trace on map!)
        if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_executed.png"):
            rec["studio_executed_png"] = str(run_dir / "studio_executed.png")

    except Exception as exc:
        rec["status"] = "ERROR"
        rec["failure"] = str(exc)
        _save()
        raise
    finally:
        if recorder is not None:
            rec.setdefault("process_rc", {})["recorder"] = stop(recorder)
        for name, proc in [("nav2", nav2), ("studio_server", srv), ("video", vid), ("gazebo", sim), ("xvfb", display)]:
            rec.setdefault("process_rc", {})[name] = stop(proc)
        rec["total_wall_s"] = round(time.time() - started_wall, 2)
        lease.close()
        lock.close()
        # Offline evaluation & frame-synchronized videos
        try:
            sess_path = sessions_dir / session_id
            if (run_dir / "world" / "poses.csv").is_file() and sess_path.is_dir():
                rec["evaluation"] = evaluate_phase3c_run(
                    run_dir, scene_dir, sess_path, exec_start_sim_s=exec_start_sim_s
                )
                rec["videos"] = render_synchronized_videos(
                    run_dir, scene_dir, sess_path, exec_start_sim_s=exec_start_sim_s
                )
        except Exception as eval_exc:
            rec["eval_error"] = str(eval_exc)
        _save()

    return rec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario_id")
    parser.add_argument("--runs-root", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3c_runs"))
    parser.add_argument("--sim-base", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3c_runs/sim_base"))
    parser.add_argument("--suffix", default="")
    parser.add_argument("--min-spacing-m", type=float, default=3.5)
    parser.add_argument("--record-navigation", action="store_true")
    args = parser.parse_args(argv)
    rec = run_phase3c_scenario(
        args.scenario_id,
        args.runs_root,
        args.sim_base,
        run_suffix=args.suffix,
        min_spacing_m=args.min_spacing_m,
        record_navigation=args.record_navigation,
    )
    ev = rec.get("evaluation") or {}
    print(json.dumps({
        "run_name": rec["run_name"],
        "status": rec["status"],
        "recon_gps": ev.get("recon_gps"),
        "execution_nav2": {k: v for k, v in (ev.get("execution_nav2") or {}).items() if k != "per_aisle"},
        "videos": rec.get("videos"),
    }, indent=2))
    return 0 if rec["status"] == "MISSION_COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
