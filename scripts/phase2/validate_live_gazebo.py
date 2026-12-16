#!/usr/bin/env python3
"""Isolated headless Gazebo ROS 2 live guided acquisition validation.

Must be executed inside ROS_DOMAIN_ID=223, ROS_LOCALHOST_ONLY=1,
with /opt/ros/humble, Gazebo, wildboar_description, and geozigzag_gazebo sourced.
Never touches experiments/* files or the physical robot.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from geozigzag.live_acquisition import LiveAcquisitionManager  # noqa: E402


def _kill_pg(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=wait_s)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def _wait_topics(timeout_s: float = 35.0) -> list[str]:
    import rclpy
    from rclpy.node import Node

    ctx = rclpy.Context()
    ctx.init()
    node = Node("gzz_live_val_waiter", context=ctx)
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            names = [n for n, ts in node.get_topic_names_and_types() if ts]
            if (
                "/wildboar_sim/odom" in names
                and "/wildboar_sim/camera/depth/depth_registered" in names
                and "/wildboar_sim/camera/rgb/camera_info" in names
                and "/tf" in names
            ):
                return sorted(names)
            time.sleep(0.5)
        raise TimeoutError("Timed out waiting for headless Gazebo simulation topics.")
    finally:
        node.destroy_node()
        ctx.shutdown()


def main() -> None:
    out_dir = Path.home() / ".local/share/geozigzag/phase2/artifacts/GZP2-LIVE-GUIDED-ACQ-20261216"
    out_dir.mkdir(parents=True, exist_ok=True)
    sim_tmp = Path(tempfile.mkdtemp(prefix="gzz_live_gz_"))
    (sim_tmp / "log").mkdir(exist_ok=True)
    env = os.environ.copy()
    env.update(
        {
            "ROS_DOMAIN_ID": "223",
            "ROS_LOCALHOST_ONLY": "1",
            "GAZEBO_MASTER_URI": "http://127.0.0.1:11568",
            "GAZEBO_IP": "127.0.0.1",
            "GAZEBO_MODEL_DATABASE_URI": "",
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "ROS_LOG_DIR": str(sim_tmp / "log"),
        }
    )

    # Profile: transverse pass across rows (triggers MORE_LONGITUDINAL_EVIDENCE -> CHANGE_VIEWPOINT_FIRST),
    # then 90-deg turn toward rows (triggers >=10 deg viewpoint recheck), then along-row drive -> GEOMETRY_READY.
    profile_path = sim_tmp / "live_viewpoint_profile.yaml"
    profile_path.write_text(
        "\n".join(
            [
                "name: live_viewpoint_recheck",
                "initial_pose: {x_m: -6.5, y_m: -0.5, yaw_deg: 0.0}",
                "actions:",
                "  - {type: rotate_to, yaw_deg: 25.0, speed_rad_s: 0.65, timeout_s: 13.0}",
                "  - {type: observe, label: initial_oblique, duration_s: 1.5}",
                "  - {type: rotate_to, yaw_deg: 90.0, speed_rad_s: 0.65, timeout_s: 13.0}",
                "  - {type: drive_distance, distance_m: 3.2, speed_mps: 0.35, timeout_s: 22.0}",
                "  - {type: observe, label: transverse_complete, duration_s: 2.0}",
                "  - {type: rotate_to, yaw_deg: 0.0, speed_rad_s: 0.65, timeout_s: 13.0}",
                "  - {type: observe, label: along_station, duration_s: 2.0}",
                "  - {type: drive_distance, distance_m: 2.2, speed_mps: 0.30, timeout_s: 20.0}",
                "  - {type: observe, label: along_complete, duration_s: 1.5}",
            ]
        ),
        encoding="utf-8",
    )

    scenario_path = REPO_ROOT / "experiments" / "phase28" / "wide.yaml"
    mapping_path = REPO_ROOT / "ros2" / "geozigzag_gazebo" / "config" / "mappings" / "simulation.yaml"

    launch_prefix = [] if env.get("DISPLAY") else ["xvfb-run", "-a"]
    gz_cmd = [
        *launch_prefix,
        "ros2",
        "launch",
        "geozigzag_gazebo",
        "phase2.launch.py",
        f"scenario:={scenario_path}",
        f"output_dir:={sim_tmp / 'world'}",
        "ros_domain_id:=223",
        "namespace:=wildboar_sim",
    ]

    gz_log = (out_dir / "gazebo_sim.log").open("wb")
    gz_proc: subprocess.Popen | None = None
    drive_proc: subprocess.Popen | None = None
    mgr = LiveAcquisitionManager(sessions_root=out_dir / "gazebo_sessions")
    sid: str | None = None
    timeline: list[dict[str, Any]] = []
    disconnect_alerts: list[dict[str, Any]] = []
    recording_final: dict[str, Any] | None = None

    try:
        print("[gazebo] Launching headless simulation ...", flush=True)
        gz_proc = subprocess.Popen(
            gz_cmd,
            env=env,
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        topics = _wait_topics(timeout_s=45.0)
        print(f"[gazebo] Topics active ({len(topics)} topics). Starting LiveRos2SensorSource ...", flush=True)

        sess = mgr.start_session(
            {
                "mode": "ros2_live",
                "pose_source": "auto",
                "update_interval_s": 1.2,
                "record_bag": True,
                "record_name": "gazebo_live_capture",
                "metadata": {"field_name": "gazebo_wide_sim", "operator": "automated_validation", "crop": "sim_rows"},
            }
        )
        sid = sess["session_id"]

        # Warm up 1.5 s before driving
        time.sleep(1.5)
        drive_cmd = [
            "ros2",
            "run",
            "geozigzag_gazebo",
            "observation_runner",
            "--ros-args",
            "-r",
            "__ns:=/wildboar_sim",
            "-p",
            "use_sim_time:=true",
            "-p",
            f"profile_path:={profile_path}",
            "-p",
            f"scenario_path:={scenario_path}",
            "-p",
            f"mapping_path:={mapping_path}",
            "-p",
            f"initial_world_yaw_rad:={math.radians(17.0)}",
        ]
        drive_log = (out_dir / "gazebo_drive.log").open("wb")
        try:
            print("[gazebo] Running observation profile ...", flush=True)
            drive_proc = subprocess.Popen(
                drive_cmd,
                env=env,
                stdout=drive_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            drive_deadline = time.monotonic() + 115.0
            while drive_proc.poll() is None and time.monotonic() < drive_deadline:
                cur = mgr.get_session(sid)
                snap = cur["snapshot"]
                op = snap["operator_recommendation"]
                g = snap["guidance"]
                diag = snap["diagnostics"]
                timeline.append(
                    {
                        "t_s": diag["session_elapsed_s"],
                        "processed_frames": diag["sync"]["processed_frames"],
                        "paired_frames": diag["sync"]["paired_frames"],
                        "geometry_status": snap["geometry_status"],
                        "phase29_status": g["status"],
                        "priority_step": op["priority_step"],
                        "viewpoint_first_active": op["viewpoint_first_active"],
                        "recheck_after_orientation_change": op["recheck_after_orientation_change"],
                        "yaw_deg": (snap.get("robot_pose_odom") or {}).get("yaw_deg"),
                        "common_span_m": (op.get("deficits") or {}).get("common_span_m"),
                        "walls_displayed": len(snap.get("display_walls") or []),
                        "e2e_p95_ms": diag["processing"]["end_to_end_latency_ms"]["p95"],
                        "mission_approved": snap["mission_approved"],
                        "auto_stop": snap["auto_stop"],
                        "commands_robot": snap["commands_robot"],
                    }
                )
                time.sleep(0.8)
            _kill_pg(drive_proc)
        finally:
            drive_log.close()

        # Sample one post-maneuver settled state and manually stop recording
        time.sleep(1.5)
        cur_done = mgr.get_session(sid)
        post_rec = mgr.control_session(sid, "stop_recording")
        recording_final = post_rec.get("recording")
        print(f"[gazebo] Manual bag recording stopped: {recording_final}", flush=True)

        # Shutdown Gazebo while session stays open -> verify CONNECTION_LOST (> 4.0 s) watchdog
        print("[gazebo] Stopping simulation to verify CONNECTION_LOST watchdog ...", flush=True)
        _kill_pg(gz_proc)
        gz_proc = None
        for _ in range(12):
            cur_lost = mgr.get_session(sid)
            alerts = (cur_lost["snapshot"].get("diagnostics") or {}).get("alerts") or []
            if any(a.get("code") == "CONNECTION_LOST" for a in alerts):
                disconnect_alerts = alerts
                break
            time.sleep(0.5)

        final_stop = mgr.control_session(sid, "stop")
        final_snap = cur_done["snapshot"]
        transitions: list[dict[str, Any]] = []
        last_k = None
        for entry in timeline:
            k = (
                entry["phase29_status"],
                entry["priority_step"],
                entry["recheck_after_orientation_change"],
                entry["geometry_status"],
            )
            if k != last_k:
                transitions.append(entry)
                last_k = k

        result = {
            "scenario": "experiments/phase28/wide.yaml",
            "session_id": sid,
            "drive_returncode": drive_proc.returncode if drive_proc else None,
            "final_session_status": final_stop["status"],
            "source_error": final_stop.get("source_error"),
            "safety_invariants": {
                "all_mission_approved_false": all(t["mission_approved"] is False for t in timeline),
                "all_auto_stop_false": all(t["auto_stop"] is False for t in timeline),
                "all_commands_robot_false": all(t["commands_robot"] is False for t in timeline),
            },
            "viewpoint_first_seen": any(t["priority_step"] == "CHANGE_VIEWPOINT_FIRST" for t in timeline),
            "recheck_after_orientation_seen": any(t["recheck_after_orientation_change"] for t in timeline),
            "review_mission_constraints_seen": any(t["phase29_status"] == "REVIEW_MISSION_CONSTRAINTS" for t in timeline),
            "final_before_disconnect": {
                "geometry_status": final_snap["geometry_status"],
                "phase29_status": final_snap["guidance"]["status"],
                "priority_step": final_snap["operator_recommendation"]["priority_step"],
                "geometry_model": final_snap.get("geometry_model"),
                "diagnostics": final_snap.get("diagnostics"),
            },
            "recording": recording_final,
            "disconnect_alerts_observed": disconnect_alerts,
            "transitions": transitions,
            "timeline": timeline,
        }
        report_json = out_dir / "gazebo_live_metrics.json"
        report_json.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(f"Saved: {report_json}", flush=True)
    finally:
        if sid is not None:
            try:
                mgr.control_session(sid, "stop")
            except Exception:
                pass
        mgr.shutdown_all()
        _kill_pg(drive_proc)
        _kill_pg(gz_proc)
        gz_log.close()


if __name__ == "__main__":
    main()
