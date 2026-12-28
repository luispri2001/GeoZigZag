"""Single-Gazebo Phase 3D frozen-configuration experimental validation runner.

Uses a versioned Studio stack, optionally replaying a fixed sensor-only plan:
  GeoZigZag Studio HTTP API -> Active Recon -> Original WGS84 Coverage & Export -> Stock Nav2 (/fromLL).
Preserves ALL outcomes (successes and failures), Studio screenshots, 3-layer metrics,
per-aisle margin profiles, and 1-to-1 frame-synchronized videos on the 2 TB drive.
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
from experiments.phase3c.eval_phase3c import render_synchronized_videos
from experiments.phase3c.run_e2e_studio import _api_json, _capture_studio_screenshot, _free_port
from .eval_phase3d import evaluate_phase3d_run
from .scenarios import Scenario3D, build_phase3d_specs, ensure_phase3d_scene


ROOT = Path(__file__).resolve().parents[2]
P3B_HERE = ROOT / "experiments" / "phase3b"


def run_phase3d_scenario(
    spec: Scenario3D,
    runs_root: Path,
    sim_base: Path,
    *,
    run_suffix: str = "",
    record_navigation: bool = False,
    spacing: float = 3.5,
    frozen: Path | None = None,
    arm: str = "baseline",
    survey: str = "full",
    stride: int = 3,
    adaptive: bool = False,
) -> dict[str, Any]:
    runs_root = Path(runs_root).resolve()
    sim_base = Path(sim_base).resolve(strict=True)
    scene_dir = ensure_phase3d_scene(runs_root / "scenes", spec)
    run_name = f"{spec.run_id}{run_suffix}"
    run_dir = runs_root / "e2e" / run_name
    if run_dir.exists():
        raise FileExistsError(f"Refusing to overwrite existing Phase 3D run directory: {run_dir}")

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
    sessions_dir = run_dir / "studio_sessions"
    session_id = f"p3d-{spec.run_id}"
    spawn = dict(spawn_x_m=spec.spawn_x_m,spawn_y_m=spec.spawn_y_m,spawn_yaw_deg=spec.spawn_yaw_deg)
    if frozen:
        from .frozen import stage
        spawn=stage(frozen,sessions_dir/session_id)
    spawn_meta = _write_simulator_spawn_yaml(
        scene_dir,
        spawn_yaml,
        **spawn,
    )
    scene_meta = json.loads((scene_dir / "scene.json").read_text(encoding="utf-8"))
    sessions_dir = run_dir / "studio_sessions"
    sessions_dir.mkdir(parents=True, exist_ok=True)
    session_id = f"p3d-{spec.run_id}"
    studio_port = _free_port()
    base_url = f"http://127.0.0.1:{studio_port}"

    rec: dict[str, Any] = {
        "run_name": run_name,
        "scenario_id": spec.run_id,
        "group": spec.group,
        "title": spec.title,
        "stage": scene_meta["stage"],
        "rows": int(scene_meta["rows"]),
        "length_m": float(scene_meta["length_m"]),
        "pitches_m": [round(b - a, 4) for a, b in zip(scene_meta["offsets_m"], scene_meta["offsets_m"][1:])],
        "heading_deg": float(scene_meta["heading_deg"]),
        "seed": int(scene_meta["seed"]),
        "missing_fraction": float(spec.field.missing_fraction),
        "gaps": [list(g) for g in spec.field.gaps],
        "spawn": spawn_meta["robot_pose"],
        "operator_edits": spec.operator_edits or {},
        "frozen_config_commit": sp.check_output(["git","rev-parse","HEAD"],cwd=ROOT,text=True).strip(),
        "frozen_source":str(frozen) if frozen else None,
        "spacing_m":spacing,
        "arm":arm,
        "survey":survey,
        "stride":stride,
        "adaptive":adaptive,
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

    params = run_dir / "phase3c_nav2.yaml"
    original = sim_base / "install/geozigzag_gazebo/share/geozigzag_gazebo/config/nav2/phase3c_nav2.yaml"
    config = original.read_text()
    if arm == "zero-cost":
        if config.count("w_traversal_cost: 2.0") != 1 or spacing != 3.5:
            raise ValueError("Unexpected ThetaStar baseline")
        config = config.replace("w_traversal_cost: 2.0", "w_traversal_cost: 0.0")
    if arm in ("recovery", "distance", "recovery-both", "distance-both"):
        from .recovery import configure
        config = configure(config, run_dir, arm)
    params.write_text(config)
    _save()

    def _start_nav2() -> sp.Popen:
        nav2_cmd = (
            f"set -eo pipefail; "
            f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 LANG=C.UTF-8; "
            f"source /opt/ros/humble/setup.bash; "
            f"source {sim_base}/install/local_setup.bash; "
            f"export ROS_LOG_DIR={run_dir}/log; "
            f"exec ros2 launch geozigzag_gazebo phase3c_nav2.launch.py use_sim_time:=True params_file:={params}"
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
        srv_env["GZZ_FLANK"] = "1" if adaptive else "0"
        srv_env["GZZ_VIEW_ZERO_ONLY"] = "1" if survey == "anchor" else "0"
        srv_env["GZZ_DENSE_DEPTH"] = "1" if stride == 1 else "0"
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
        wait_for(sim, run_dir / "launch.log", "Publishing odom transforms", 90)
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

        # 3. Connect robot via Studio API (wait up to 20 s for cold-start Gazebo DDS discovery)
        robot_status: dict[str, Any] = {}
        conn_deadline = time.monotonic() + 20.0
        while time.monotonic() < conn_deadline:
            robot_status = _api_json(
                f"{base_url}/api/auto-recon/robot/connect",
                method="POST",
                body={"robot_ns": "/wildboar_sim", "ros_domain_id": 221, "use_sim_time": True},
            )
            if robot_status.get("connected") and (robot_status.get("sensors") or {}).get("gnss_fix"):
                break
            time.sleep(2.0)
        rec["robot_connect_pre_nav2"] = robot_status
        if not robot_status.get("connected"):
            raise RuntimeError(f"Robot sensors not ready: {robot_status.get('message')}")
        rec["stages"]["robot_connect"] = "CONNECTED"
        _save()

        # 4. Run active automatic reconnaissance with FROZEN budgets (44 views, 13.0 m, 300 s)
        if frozen:
            sess = _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}")
        else:
            sess = _api_json(
                f"{base_url}/api/auto-recon/sessions",
                method="POST",
                body={
                    "session_id": session_id,
                    "max_views": 80 if adaptive else 44,
                    "max_travel_m": 35.0 if adaptive else 13.0,
                    "max_elapsed_s": 700.0 if adaptive else 300.0,
                },
            )
            recon_deadline = time.monotonic() + (740.0 if adaptive else 340.0)
            live_shot_taken = False
            while sess.get("running"):
                if sim.poll() is not None:
                    raise RuntimeError("Gazebo exited during automatic reconnaissance")
                if time.monotonic() > recon_deadline:
                    _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/cancel", method="POST")
                    raise RuntimeError("Reconnaissance exceeded wall deadline")
                prog = sess.get("progress") or {}
                if not live_shot_taken and int(prog.get("observations") or 0) >= 3:
                    if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_recon_live.png"):
                        rec["studio_recon_live_png"] = str(run_dir / "studio_recon_live.png")
                    live_shot_taken = True
                time.sleep(1.0)
                sess = _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}")
        rec["stages"]["reconnaissance"] = sess.get("status")
        rec["recon_reason"] = sess.get("reason")
        _save()

        if survey != "full":
            recon = sessions_dir / session_id / "recon"
            d = json.loads((recon / "decision.json").read_text())
            rec["survey_result"] = {k: d.get(k) for k in (
                "status", "reason", "observations", "travel_m", "elapsed_wall_s", "longitudinal")}
            rec["status"] = "RECON_" + d["status"].upper()
            if survey == "anchor":
                import numpy as np
                rec["status"] = "ANCHOR_FAILED"
                if d.get("geographic_anchor") and d["status"] == "diagnostic_only":
                    with np.load(recon / "view_00.npz") as data:
                        if (str(data["pose_source"]) == "gnss_imu" and d["observations"] == 1
                                and np.isfinite(data["pose_wgs84"]).all() and not list(recon.glob("move*"))):
                            rec["status"] = "ANCHOR_VERIFIED"
            _save()
            return rec

        # Check strict recon reliability: do NOT force planning if recon abstained/failed!
        if sess.get("status") != "completed" or sess.get("geometry") is None or not (sess.get("geometry") or {}).get("reliable"):
            rec["status"] = f"RECON_{str(sess.get('status') or 'FAILED').upper()}"
            if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_mission.png"):
                rec["studio_mission_png"] = str(run_dir / "studio_mission.png")
            _save()
            return rec

        # 5. Generate & export standard WGS84 GPS mission via Studio API (frozen parameters)
        plan_body: dict[str, Any] = {
            "point_spacing_m": 0.50,
            "headland_m": 1.15,
            "clearance_m": 0.30,
            "row_exit_margin_m": 0.85,
            "robot_kind": "skid_steer",
            "start_corner": "auto",
        }
        if spec.operator_edits:
            plan_body["edits"] = dict(spec.operator_edits)
        try:
            mission = _api_json(
                f"{base_url}/api/auto-recon/sessions/{session_id}/plan",
                method="POST",
                body=plan_body,
            )
        except urllib.error.HTTPError as http_exc:
            err_msg = http_exc.read().decode("utf-8", errors="replace")
            rec["stages"]["gps_planning"] = "REJECTED"
            rec["failure"] = f"Planner rejected mission ({http_exc.code}): {err_msg}"
            rec["status"] = "SAFE_REJECTION" if "Indeterminate row length" in err_msg else "PLAN_REJECTED"
            _capture_studio_screenshot(f"{base_url}/web/index.html",session_id,run_dir/"studio_mission.png")
            _save()
            return rec

        rec["stages"]["gps_planning"] = "PLANNED"
        route_len_m = float(mission["coverage"]["distance_m"])
        rec["gps_plan_summary"] = {
            "rows": mission["coverage"]["rows"],
            "waypoints": len(mission["coverage"]["waypoints"]),
            "distance_m": round(route_len_m, 3),
            "start_corner": mission["start_corner"],
            "pitches_m": mission["geometry"]["pitches_m"],
            "row_length_m": mission["geometry"]["row_length_m"],
            "minimum_wall_clearance_m": mission["coverage"]["metrics"].get("minimum_wall_clearance_m"),
            "export_urls": mission.get("export_urls", {}),
        }
        _save()

        # Verify all 4 exports over HTTP
        for fname, rel_url in mission.get("export_urls", {}).items():
            raw = urllib.request.urlopen(f"{base_url}{rel_url}", timeout=5).read()
            if len(raw) < 20:
                raise RuntimeError(f"Exported file {fname} unexpectedly empty")
        rec["stages"]["gps_export_http"] = "VERIFIED"

        if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_mission.png"):
            rec["studio_mission_png"] = str(run_dir / "studio_mission.png")

        # 6. Bring up stock robot_localization + Nav2 on the SAME live Gazebo
        if frozen and (sessions_dir/session_id/"mission/waypoints.yaml").read_bytes()!=next(frozen.glob("studio_sessions/*/mission/waypoints.yaml")).read_bytes():
            raise ValueError("Paired GPS YAML changed")
        if record_navigation:
            from .navigation import capture
            recorder=capture(run_dir,sim_base,spacing)
        nav2 = _start_nav2()
        wait_for(nav2, run_dir / "nav2.log", "Managed nodes are active", 45)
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

        if recorder:
            for topic in ("/global_odom","/plan","/cmd_vel_nav","/wildboar_sim/cmd_vel"):
                wait_for(recorder,run_dir/"navigation/record.log",f"Subscribed to topic '{topic}'",10)
        decision_path = sessions_dir / session_id / "recon" / "decision.json"
        dec_data = json.loads(decision_path.read_text(encoding="utf-8"))
        if not frozen and dec_data.get("history"):
            exec_start_sim_s = float(dec_data["history"][-1].get("stamp_s", 0.0)) + 1.0
        _save()

        # 7. Execute standard waypoints.yaml via stock Nav2 (wall ceiling scales cleanly with route length)
        exec_timeout_s = max(480.0, route_len_m / 0.08 + 180.0)
        ex = _api_json(
            f"{base_url}/api/auto-recon/sessions/{session_id}/execute",
            method="POST",
            body={
                "executor": "nav2",
                "min_spacing_m": spacing,
                "timeout_s": exec_timeout_s - 20.0,
            },
        )
        exec_deadline = time.monotonic() + exec_timeout_s
        last_goal = 0
        changed = time.monotonic()
        while ex.get("running"):
            completed = int(ex.get("current_waypoint", ex.get("completed_goals")) or 0)
            if completed > last_goal:
                last_goal, changed = completed, time.monotonic()
            log_text = (run_dir / "nav2.log").read_text(errors="replace")
            retries = log_text.rsplit("Received request to clear entirely the local_costmap", 1)
            stuck = len(retries) == 2 and retries[-1].count("[follow_path] [ActionServer] Aborting handle") >= 25
            if stuck or time.monotonic() - changed > 120:
                rec["watchdog"] = dict(completed=completed, pending_abort_loop=stuck)
                _save()
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution/cancel", method="POST")
                raise RuntimeError("Nav2 stalled after local clear" if stuck else "No completed goal for 120 wall seconds")
            if sim.poll() is not None:
                raise RuntimeError("Gazebo exited during Nav2 GPS execution")
            if (recorder and recorder.poll() is not None) or shutil.disk_usage(run_dir).free<16*GIB:
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution/cancel",method="POST")
                raise RuntimeError("Storage or recorder failure")
            if time.monotonic() > exec_deadline:
                _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution/cancel", method="POST")
                raise RuntimeError(f"Nav2 GPS execution exceeded {exec_timeout_s:.0f} s wall ceiling")
            time.sleep(1.5)
            ex = _api_json(f"{base_url}/api/auto-recon/sessions/{session_id}/execution")

        if (ex.get("result") or {}).get("dispatch_ns"):
            exec_start_sim_s=ex["result"]["dispatch_ns"]*1e-9
        rec["stages"]["nav2_execution"] = ex.get("raw_status") or ex.get("status")
        rec["execution_api_summary"] = {
            "status": ex.get("status"),
            "raw_status": ex.get("raw_status"),
            "reason": ex.get("reason"),
            "completed_goals": ex.get("completed_goals"),
            "total_waypoints": ex.get("total_waypoints"),
            "elapsed_wall_s": ex.get("elapsed_wall_s"),
        }
        rec["status"] = (
            "MISSION_COMPLETE"
            if ex.get("raw_status") == "MISSION_COMPLETE"
            else f"EXEC_{str(ex.get('raw_status') or ex.get('status')).upper()}"
        )
        _save()

        if _capture_studio_screenshot(f"{base_url}/web/index.html", session_id, run_dir / "studio_executed.png"):
            rec["studio_executed_png"] = str(run_dir / "studio_executed.png")

    except Exception as exc:
        rec["status"] = "ERROR"
        rec["failure"] = str(exc)
        _save()
    finally:
        if recorder:
            rec.setdefault("process_rc",{})["recorder"]=stop(recorder)
        for name, proc in [("nav2", nav2), ("studio_server", srv), ("video", vid), ("gazebo", sim), ("xvfb", display)]:
            rec.setdefault("process_rc", {})[name] = stop(proc)
        rec["total_wall_s"] = round(time.time() - started_wall, 2)
        lease.close()
        lock.close()
        try:
            sess_path = sessions_dir / session_id
            # A watchdog may bypass the normal API completion branch. Never
            # slice a replay with timestamps from the archived survey clock.
            action_file = sess_path / "execution/execution_result.json"
            if action_file.is_file():
                action = json.loads(action_file.read_text())
                if action.get("dispatch_ns"):
                    exec_start_sim_s = action["dispatch_ns"] * 1e-9
            if (run_dir / "world" / "poses.csv").is_file() and sess_path.is_dir():
                rec["evaluation"] = evaluate_phase3d_run(
                    run_dir,
                    scene_dir,
                    sess_path,
                    exec_start_sim_s=exec_start_sim_s,
                    operator_edits=spec.operator_edits,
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
    parser.add_argument("scenarios", nargs="+", help="Scenario IDs or 'ALL'")
    parser.add_argument("--runs-root", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3d_runs"))
    parser.add_argument("--sim-base", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3d_runs/sim_base"))
    parser.add_argument("--suffix", default="")
    parser.add_argument("--record-navigation",action="store_true")
    parser.add_argument("--spacing",type=float,choices=[1.8,3.5],default=3.5)
    parser.add_argument("--frozen",type=Path)
    parser.add_argument("--arm",choices=["baseline","zero-cost","recovery","distance","recovery-both","distance-both"],default="baseline")
    parser.add_argument("--survey", choices=["full", "anchor", "recon"], default="full")
    parser.add_argument("--stride", type=int, choices=[1, 3], default=3)
    parser.add_argument("--adaptive", action="store_true")
    args = parser.parse_args(argv)
    if args.frozen and (args.survey != "full" or args.stride != 3 or args.adaptive):
        parser.error("Archived navigation cannot be used for a live sensor test")

    all_specs = build_phase3d_specs()
    by_id = {s.run_id: s for s in all_specs}
    from .scenarios import depth_boundary, shifted_start
    by_id["D11b_shifted_start"] = shifted_start()
    by_id["D10b_depth_boundary"] = depth_boundary()
    selected = all_specs if args.scenarios == ["ALL"] else [by_id[s] for s in args.scenarios]

    summaries = []
    for spec in selected:
        print(f"=== PHASE 3D: {spec.run_id} ({spec.title}) ===", flush=True)
        rec = run_phase3d_scenario(spec, args.runs_root, args.sim_base, run_suffix=args.suffix,record_navigation=args.record_navigation,spacing=args.spacing,frozen=args.frozen,arm=args.arm,survey=args.survey,stride=args.stride,adaptive=args.adaptive)
        ev = rec.get("evaluation") or {}
        summary = {
            "run_name": rec["run_name"],
            "status": rec["status"],
            "classification": ev.get("classification"),
            "reconstruction": {
                k: (ev.get("reconstruction") or {}).get(k)
                for k in ("status", "detected_rows", "true_rows", "mean_row_err_m", "bearing_err_deg", "detected_row_length_m", "true_row_length_m", "observations", "travel_m")
            },
            "gps_generation": {
                k: (ev.get("gps_generation") or {}).get(k)
                for k in ("planned", "waypoint_count", "gps_row_wp_rmse_vs_gt_aisle_m", "planned_min_wall_clearance_m", "all_4_exports_valid")
            },
            "nav2_tracking": {
                k: (ev.get("nav2_tracking") or {}).get(k)
                for k in ("status", "nav2_goals_completed", "nav2_goals_total", "aisles_visited", "aisles_total", "mean_aisle_rmse_m", "min_overall_disk_clearance_m", "min_overall_wheel_clearance_m")
            },
            "crop_contacts": ((ev.get("nav2_tracking") or {}).get("contacts") or {}).get("crop_contact_events"),
            "video_sync": (rec.get("videos") or {}).get("synchronized"),
        }
        summaries.append(summary)
        print(json.dumps(summary, indent=2), flush=True)
        time.sleep(2.0)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
