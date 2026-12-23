"""Single-Gazebo end-to-end Phase 3B agricultural runner.

Runs ONE isolated Gazebo instance (ROS_DOMAIN_ID=221, port 11566) with ZERO restarts,
ZERO teleportation, and ZERO operational ground truth:
  1. Sensor-only GNSS+IMU anchor snapshot at initial headland pose.
  2. Blind adaptive bilateral headland reconnaissance (``active.run``) — no prior
     row count, spacing, field width, or orientation.
  3. Sensor-only live GNSS+IMU post-recon pose snapshot.
  4. Variable-pitch per-aisle mission planning + reconstructed-geometry headland
     rotation certification (``mission.plan_variable_pitch_mission``).
  5. Autonomous navigation on the SAME live Gazebo instance via the guarded
     Phase 2/3A controller (``feedback.py`` + preflight + PTY ARM).
  6. Offline evaluation (Objective B single-view vs multiperspective ablation,
     Objective C/D per-aisle metrics, contacts, terrain attitude) + plots + videos.
"""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess as sp
import sys
import time
from typing import Any

import yaml

from experiments.phase26.viewpoints.capture import stop, wait_for
from experiments.phase3a.continuous import validate_live_snapshot, wrap_angle
from experiments.phase3a.execute import run_controller_with_pty
from experiments.phase3a.runtime import GIB
from .benchmark import _host_gzservers, _lock
from .eval_e2e import evaluate_run, render_e2e_videos
from .mission import plan_variable_pitch_mission
from .terrain import height as terrain_height

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
P3A_HERE = ROOT / "experiments/phase3a"


def _write_simulator_spawn_yaml(
    scene_dir: Path,
    out_path: Path,
    *,
    spawn_x_m: float | None = None,
    spawn_y_m: float = -0.20,
    spawn_yaw_deg: float = 0.0,
) -> dict[str, Any]:
    """Build simulator-only spawn YAML from scene metadata (never read by robot)."""
    scene = json.loads((scene_dir / "scene.json").read_text())
    length_m = float(scene["length_m"])
    half = length_m / 2.0
    headland_neg = float(scene.get("headland_m", [3.0, 3.0])[0])
    # Place robot comfortably in the near headland ~1.85 m before the crop tips.
    x_m = float(spawn_x_m) if spawn_x_m is not None else -(half + min(2.0, max(1.5, headland_neg - 0.9)))
    y_m = float(spawn_y_m)
    level = scene.get("terrain", {}).get("level", "T0")
    z_ground = terrain_height(scene, level, x_m, y_m) if level != "T0" else 0.0
    z_m = round(max(0.0, z_ground + (0.025 if level != "T0" else 0.0)), 4)
    offsets = scene["offsets_m"]
    width_m = max(6.0, float(offsets[-1] - offsets[0]) + 4.0)
    payload = {
        "name": f"phase3b_{scene_dir.name}",
        "seed": int(scene["seed"]),
        "field": {
            "length_m": round(length_m + sum(scene.get("headland_m", [3.0, 3.0])), 3),
            "width_m": round(width_m, 3),
            "heading_deg": float(scene["heading_deg"]),
        },
        "rows": {
            "count": int(scene["rows"]),
            "length_m": length_m,
            "spacing_m": float(scene.get("pitch_m", 1.0)),
            "height_m": float(scene.get("height_m", 0.7)),
        },
        "robot_pose": {
            "x_m": round(x_m, 4),
            "y_m": round(y_m, 4),
            "z_m": z_m,
            "yaw_deg": round(float(spawn_yaw_deg), 3),
        },
    }
    out_path.write_text(yaml.safe_dump(payload, sort_keys=False))
    return payload


def _capture_first_gnss_origin(timeout_s: float = 12.0) -> list[float]:
    """Read one live NavSatFix from the robot's GNSS receiver to anchor the local tangent frame."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import NavSatFix

    rclpy.init(args=None)
    node = Node("phase3b_gnss_origin_reader")
    fix: list[float] = []

    def _on_fix(msg: NavSatFix) -> None:
        if not fix and msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
            fix.extend([float(msg.latitude), float(msg.longitude)])

    node.create_subscription(NavSatFix, "/wildboar_sim/gnss/fix", _on_fix, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline and not fix:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if len(fix) != 2:
        raise RuntimeError("Timed out reading initial live GNSS fix")
    return fix


def _snapshot_live_pose_subprocess(
    origin_lat_lon: list[float] | None,
    out_path: Path,
    *,
    timeout_s: float = 25.0,
) -> dict[str, Any]:
    if origin_lat_lon is None:
        code = (
            "import json; from pathlib import Path; "
            "from experiments.phase3b.e2e import _capture_first_gnss_origin; "
            "from experiments.phase3a.live_pose import snapshot_live_pose; "
            "ll = _capture_first_gnss_origin(); "
            "snap = snapshot_live_pose(ll, timeout_s=12.0); "
            f"Path({str(out_path)!r}).write_text(json.dumps(snap, indent=2, allow_nan=False) + '\\n')"
        )
    else:
        code = (
            "import json; from pathlib import Path; "
            "from experiments.phase3a.live_pose import snapshot_live_pose; "
            f"snap = snapshot_live_pose([{origin_lat_lon[0]!r}, {origin_lat_lon[1]!r}], timeout_s=12.0); "
            f"Path({str(out_path)!r}).write_text(json.dumps(snap, indent=2, allow_nan=False) + '\\n')"
        )
    cmd = (
        f"set -eo pipefail; source /opt/ros/humble/setup.bash; "
        f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 PYTHONPATH={ROOT}:${{PYTHONPATH:-}}; "
        f"python3 -c {code!r}"
    )
    sp.run(["bash", "-c", cmd], check=True, timeout=timeout_s)
    snap = json.loads(out_path.read_text())
    validate_live_snapshot(snap)
    return snap


def run_e2e(
    scene_dir: Path,
    run_dir: Path,
    sim_base: Path,
    *,
    spawn_x_m: float | None = None,
    spawn_y_m: float = -0.20,
    spawn_yaw_deg: float = 0.0,
    recon_only: bool = False,
    max_recon_wall_s: float = 340.0,
    headland_m: float = 1.15,
    render_videos: bool = True,
) -> dict[str, Any]:
    scene_dir = Path(scene_dir).resolve(strict=True)
    run_dir = Path(run_dir).resolve()
    sim_base = Path(sim_base).resolve(strict=True)
    if run_dir.exists():
        raise FileExistsError(f"Refusing to reuse existing run directory: {run_dir}")

    lock = _lock()
    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if _host_gzservers() or shutil.disk_usage(run_dir.parent).free < 19 * GIB:
        lease.close()
        raise RuntimeError("Simulator busy or storage reserve (<19 GiB) unavailable")
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1", 11566))

    run_dir.mkdir(parents=True, exist_ok=False)
    spawn_yaml = run_dir / "spawn_sim_only.yaml"
    spawn_meta = _write_simulator_spawn_yaml(
        scene_dir, spawn_yaml,
        spawn_x_m=spawn_x_m, spawn_y_m=spawn_y_m, spawn_yaw_deg=spawn_yaw_deg,
    )
    scene_meta = json.loads((scene_dir / "scene.json").read_text())
    started = time.time()
    rec: dict[str, Any] = {
        "run_name": run_dir.name,
        "scene_dir": str(scene_dir),
        "stage": scene_meta["stage"],
        "terrain_level": scene_meta.get("terrain", {}).get("level", "T0"),
        "rows": scene_meta["rows"],
        "length_m": scene_meta["length_m"],
        "pitches_m": [
            round(b - a, 4) for a, b in zip(scene_meta["offsets_m"], scene_meta["offsets_m"][1:])
        ],
        "heading_deg": scene_meta["heading_deg"],
        "continuous_single_gazebo": True,
        "restarted_gazebo": False,
        "teleported": False,
        "ground_truth_used_operationally": False,
        "recon_only": bool(recon_only),
        "stages": {},
    }

    def _save() -> None:
        (run_dir / "result.json").write_text(json.dumps(rec, indent=2, allow_nan=False) + "\n")

    env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        GZZ_SIM_INSTALL=str(sim_base / "install"),
        GZZ_POSE_PLUGIN=str(sim_base / "libgzz_pose.so"),
        GZZ3_CONTACTS=str(sim_base / "libcontacts.so"),
    )

    sim = vid = recon_proc = m_rec = display = None

    def _start_track(action: str, log_name: str, extra_env: dict[str, str] | None = None) -> sp.Popen:
        child = dict(env)
        if extra_env:
            child.update(extra_env)
        with (run_dir / log_name).open("x") as log:
            return sp.Popen(
                ["bash", str(HERE / "track.sh"), action, str(run_dir)],
                stdout=log, stderr=sp.STDOUT, env=child, start_new_session=True,
            )

    def _start_p3a(action: str, log_name: str, *args: str) -> sp.Popen:
        child = dict(env, GZZ3_SCENE="maize")
        with (run_dir / log_name).open("x") as log:
            return sp.Popen(
                ["bash", str(P3A_HERE / "isolated.sh"), action, str(run_dir), *args],
                stdout=log, stderr=sp.STDOUT, env=child, start_new_session=True,
            )

    try:
        display = sp.Popen(
            ["Xvfb", "-displayfd", "1", "-nolisten", "tcp", "-screen", "0", "1024x768x24"],
            stdout=sp.PIPE, stderr=sp.DEVNULL, start_new_session=True,
        )
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("Xvfb display timeout")
        env["DISPLAY"] = ":" + str(int(display.stdout.readline()))

        # Launch ONE Gazebo instance with Phase 3B procedural maize + terrain.
        sim = _start_track(
            "launch", "launch.log",
            extra_env={
                "GZZ3B_TRACK": str(scene_dir),
                "GZZ3B_SURVEY": "1",
                "GZZ3B_SPAWN": str(spawn_yaml.resolve(strict=True)),
            },
        )
        wait_for(sim, run_dir / "launch.log", "Publishing odom transforms", 75)
        time.sleep(3.0)
        vid = _start_track("video", "video.log")
        time.sleep(1.5)

        # Stage 1a: Sensor-only initial GNSS+IMU anchor (before any motion).
        origin_snap = _snapshot_live_pose_subprocess(None, run_dir / "survey_origin.json")
        origin_ll = origin_snap["origin_lat_lon"]
        rec["stages"]["survey_origin_anchor"] = "PASS"
        _save()

        # Stage 1b: Blind adaptive bilateral headland reconnaissance.
        recon_proc = _start_track("active", "active.log")
        deadline = time.monotonic() + max_recon_wall_s
        while recon_proc.poll() is None:
            if sim.poll() is not None:
                raise RuntimeError("Gazebo exited during reconnaissance")
            if time.monotonic() > deadline:
                raise RuntimeError("Reconnaissance wall deadline exceeded")
            if shutil.disk_usage(run_dir).free < 16 * GIB:
                raise RuntimeError("Storage reserve reached during reconnaissance")
            time.sleep(0.25)
        if recon_proc.returncode != 0:
            raise RuntimeError(f"Adaptive reconnaissance exited with rc={recon_proc.returncode}")
        decision = json.loads((run_dir / "survey/decision.json").read_text())
        rec["stages"]["reconnaissance"] = decision.get("status", "unknown")
        rec["recon_summary"] = {
            "status": decision.get("status"),
            "reason": decision.get("reason"),
            "observations": decision.get("observations"),
            "travel_m": decision.get("travel_m"),
            "elapsed_wall_s": decision.get("elapsed_wall_s"),
            "detected_rows": len((decision.get("final_fit") or {}).get("offsets_m", [])),
            "bilateral_rows": sum(bool(b) for b in (decision.get("final_fit") or {}).get("bilateral", [])),
            "reliable": bool((decision.get("final_fit") or {}).get("reliable")),
        }
        _save()

        final_fit = decision.get("final_fit") or {}
        if recon_only or not final_fit.get("reliable"):
            rec["status"] = "RECON_COMPLETE" if recon_only else "RECON_ABSTAINED"
            _save()
        else:
            # Stage 2: Live sensor-only post-recon pose snapshot in the same GNSS frame.
            live_snap = _snapshot_live_pose_subprocess(origin_ll, run_dir / "live_pose.json")
            e0, n0 = float(origin_snap["enu_m"][0]), float(origin_snap["enu_m"][1])
            yaw0 = float(origin_snap["yaw_rad"])
            e1, n1 = float(live_snap["enu_m"][0]), float(live_snap["enu_m"][1])
            yaw1 = float(live_snap["yaw_rad"])
            c0, s0 = math.cos(yaw0), math.sin(yaw0)
            live_pose_in_survey = (
                c0 * (e1 - e0) + s0 * (n1 - n0),
                -s0 * (e1 - e0) + c0 * (n1 - n0),
                wrap_angle(yaw1 - yaw0),
            )
            rec["live_pose_in_survey"] = [round(v, 4) for v in live_pose_in_survey]
            rec["stages"]["live_pose_snapshot"] = "PASS"

            # Stage 3: Sensor-only variable-pitch mission planning (ZERO GT!).
            plan = plan_variable_pitch_mission(
                final_fit,
                live_pose_in_survey=live_pose_in_survey,
                headland_m=headland_m,
            )
            (run_dir / "mission_plan.json").write_text(json.dumps(plan, indent=2, allow_nan=False) + "\n")
            rec["stages"]["planner"] = plan["status"]
            rec["plan_summary"] = {
                "status": plan["status"],
                "reason": plan["reason"],
                "navigable_aisle_count": plan.get("navigable_aisle_count", 0),
                "route_length_m": round(float(plan.get("route_length_m", 0.0)), 3),
                "waypoint_count": plan.get("waypoint_count", 0),
                "minimum_wall_clearance_m": plan.get("minimum_wall_clearance_m"),
                "headland_rotation_certified": bool(
                    (plan.get("headland_rotation_certification") or {}).get("certified")
                ),
            }
            _save()

            if plan["status"] != "PLANNED":
                rec["status"] = "PLANNER_ABSTAINED"
                _save()
            else:
                # Stage 4: Guarded autonomous execution on the SAME live Gazebo!
                reg = {
                    "lat_lon": origin_ll,
                    "offset": [e1, n1],
                    "yaw": yaw1,
                }
                limits = dict(
                    json.loads((ROOT / "configs/phase2_nominal_mvp.json").read_text())["execution"]["controller"]
                )
                total_len = float(plan["route_length_m"])
                path_sim_deadline = max(600.0, total_len / 0.05 + 260.0)
                limits["path_sim_deadline_s"] = path_sim_deadline
                limits["path_wall_deadline_s"] = max(1200.0, 2.0 * path_sim_deadline)
                rot_cert = plan["headland_rotation_certification"]
                if rot_cert.get("certified") and float(rot_cert["bound_m"]) > float(limits["hard_cross_track_bound_m"]) + 1e-9:
                    limits["headland_rotation_drift_bound_m"] = float(rot_cert["bound_m"])
                mission = {
                    "status": "provisional_simulation_only",
                    "frame_id": "odom",
                    "row_count": int(plan["row_count"]),
                    "route_length_m": total_len,
                    "waypoints": plan["waypoints_live"],
                    "units": {"position": "m", "yaw": "rad"},
                    "rotation_anchor_policy": limits["rotation_anchor_policy"],
                    "execution_limits": limits,
                    "headland_rotation_certification": rot_cert,
                    "entry_gate": {
                        "open_headland_verified": True,
                        "reference_pose_odom": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                        "position_tolerance_m": 0.03,
                        "yaw_tolerance_rad": 0.03,
                    },
                }
                (run_dir / "registration.json").write_text(json.dumps(reg, indent=2, allow_nan=False) + "\n")
                (run_dir / "mission.json").write_text(json.dumps(mission, indent=2, allow_nan=False) + "\n")
                mission_sha = hashlib.sha256((run_dir / "mission.json").read_bytes()).hexdigest()

                m_rec = _start_p3a("mission_record", "mission_record.log")
                wait_for(m_rec, run_dir / "mission_record.log", "Subscribed to topic '/wildboar_sim/odom'", 25)
                eo = live_snap["encoder_odom"]
                pre_cmd = (
                    f"set -eo pipefail; source /opt/ros/humble/setup.bash; "
                    f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 PYTHONPATH={ROOT}:${{PYTHONPATH:-}}; "
                    f"python3 scripts/phase2/preflight_no_command.py --output {run_dir}/preflight.json "
                    f"--task-id GZZ3B-E2E --bag-entry-x-m {eo['x_m']} --bag-entry-y-m {eo['y_m']} "
                    f"--bag-entry-yaw-rad {eo['yaw_rad']} --expected-recorder-fqn /phase3a_recorder"
                )
                sp.run(["bash", "-c", pre_cmd], check=True, timeout=25, cwd=ROOT)
                pre = json.loads((run_dir / "preflight.json").read_text())
                if pre["status"] != "PASS" or not all(pre["gates"].values()):
                    raise RuntimeError(f"Preflight failed: {pre.get('gates')}")
                rec["stages"]["preflight"] = "PASS"
                _save()

                mission_cmd = ["bash", str(P3A_HERE / "isolated.sh"), "mission", str(run_dir), mission_sha]
                rc = run_controller_with_pty(
                    mission_cmd,
                    env=dict(env, GZZ3_SCENE="maize"),
                    log_path=run_dir / "controller.log",
                    recorder_proc=m_rec,
                    sim_proc=sim,
                    root_for_disk=run_dir.parent,
                    deadline_s=1800.0,
                )
                rec["controller_rc"] = rc
                rec["stages"]["execution"] = "PASS" if rc == 0 else f"FAIL_RC_{rc}"
                rec["status"] = "MISSION_COMPLETE" if rc == 0 else "EXECUTION_STOPPED"
                time.sleep(2.0)
                _save()
    except BaseException as exc:
        rec["failure"] = f"{type(exc).__name__}: {exc}"
        rec["status"] = "FAILED"
        raise
    finally:
        for name, proc in (
            ("video", vid),
            ("mission_recorder", m_rec),
            ("recon", recon_proc),
            ("sim", sim),
            ("display", display),
        ):
            if proc is not None and proc.poll() is None:
                rec[f"stop_{name}"] = stop(proc)
        rec["duration_wall_s"] = round(time.time() - started, 2)
        rec["video_recorded"] = (run_dir / "pov.mp4").is_file()
        _save()
        lease.close()
        lock.close()

    # Stage 5: Offline evaluation, plots, and topdown/combined videos.
    try:
        rec["evaluation"] = evaluate_run(run_dir, scene_dir)
        rec["stages"]["offline_eval"] = "PASS"
    except Exception as exc:
        rec["stages"]["offline_eval"] = f"FAIL: {type(exc).__name__}: {exc}"
    if render_videos:
        try:
            rec["videos"] = render_e2e_videos(run_dir, scene_dir)
            rec["stages"]["videos"] = "PASS"
        except Exception as exc:
            rec["stages"]["videos"] = f"WARN: {type(exc).__name__}: {exc}"
    _save()
    return rec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_dir", type=Path)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("sim_base", type=Path)
    parser.add_argument("--spawn-x-m", type=float, default=None)
    parser.add_argument("--spawn-y-m", type=float, default=-0.20)
    parser.add_argument("--spawn-yaw-deg", type=float, default=0.0)
    parser.add_argument("--recon-only", action="store_true")
    parser.add_argument("--max-recon-wall-s", type=float, default=280.0)
    parser.add_argument("--headland-m", type=float, default=1.15)
    parser.add_argument("--no-videos", action="store_true")
    args = parser.parse_args(argv)
    res = run_e2e(
        args.scene_dir,
        args.run_dir,
        args.sim_base,
        spawn_x_m=args.spawn_x_m,
        spawn_y_m=args.spawn_y_m,
        spawn_yaw_deg=args.spawn_yaw_deg,
        recon_only=args.recon_only,
        max_recon_wall_s=args.max_recon_wall_s,
        headland_m=args.headland_m,
        render_videos=not args.no_videos,
    )
    print(json.dumps({"status": res["status"], "stages": res["stages"], "recon": res.get("recon_summary")}, indent=2))
    return 0 if res["status"] in {"MISSION_COMPLETE", "RECON_COMPLETE"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
