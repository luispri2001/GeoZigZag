"""End-to-end continuous Phase 3A run without Gazebo restart or teleportation.

Flow in ONE single isolated Gazebo session (ROS_DOMAIN_ID=221, port 11566):
  1a. Blind RGB-D survey capture (survey/bag) starting in front of the rows.
  1b. Perimeter four-corner GNSS capture (perimeter/bag), ending on the East headland.
  2.  Blind corner reduction + blind Phase 2.8/2.9 reconstruction & B mission.
  3.  Live GNSS+IMU pose snapshot -> continuous headland approach + B mission,
      checked against the measured boundary and the evaluator-only swept gate
      (returns pass/reject only; never feeds truth into planner or controller).
  4.  Autonomous execution of approach + B on the SAME live Gazebo instance with
      all original MissionController safety guards and PTY ARM handshake intact.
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

import numpy as np
from pyproj import Geod
from shapely.geometry import LineString, Polygon
import yaml

from experiments.phase26.viewpoints.capture import stop, wait_for
from .campaign import ScenarioSpec, write_scenario_files
from .capture import HERE
from .corners import reduce_boundary
from .execute import run_controller_with_pty
from .headland_guard import certify_headland_rotation_bound
from .runtime import GIB, check_storage
from .survey.run import run_survey

ROOT = Path(__file__).resolve().parents[2]
GEOD = Geod(ellps="WGS84")


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def validate_live_snapshot(snapshot: dict[str, Any], *, max_scatter_m: float = 0.02) -> None:
    """Fail closed when the live GNSS/IMU entry pose lacks the corner quality gate."""
    enu = snapshot.get("enu_m")
    yaw = snapshot.get("yaw_rad")
    scatter = snapshot.get("max_scatter_m")
    fixes = snapshot.get("fix_count")
    odom = snapshot.get("encoder_odom")
    if (not isinstance(enu, list) or len(enu) != 2
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in enu)
            or not isinstance(yaw, (int, float)) or not math.isfinite(yaw)
            or not isinstance(scatter, (int, float)) or not math.isfinite(scatter)
            or scatter > max_scatter_m
            or not isinstance(fixes, int) or fixes < 3
            or not isinstance(odom, dict)
            or not all(isinstance(odom.get(k), (int, float)) and math.isfinite(odom[k])
                       for k in ("x_m", "y_m", "yaw_rad"))):
        raise ValueError("Live GNSS/IMU snapshot failed the 20 mm entry quality gate")


def build_continuous_route(
    b_waypoints: list[dict[str, Any]],
    *,
    survey_station_enu: tuple[float, float],
    survey_station_yaw_rad: float,
    live_enu: tuple[float, float],
    live_yaw_rad: float,
    step_m: float = 0.50,
    min_drive_leg_m: float = 0.02,
) -> tuple[list[dict[str, Any]], list[list[float]]]:
    """Transform B from survey odom into live robot odom and prepend headland approach.

    Returns ``(waypoints_live_odom, poses_live_enu)`` where live robot sits at (0, 0, 0).
    """
    if not b_waypoints:
        raise ValueError("b_waypoints must not be empty")
    cs, ss = math.cos(survey_station_yaw_rad), math.sin(survey_station_yaw_rad)
    cl, sl = math.cos(live_yaw_rad), math.sin(live_yaw_rad)

    def survey_to_live(x_s: float, y_s: float, yaw_s: float) -> tuple[float, float, float, float, float]:
        e = survey_station_enu[0] + cs * x_s - ss * y_s
        n = survey_station_enu[1] + ss * x_s + cs * y_s
        psi = yaw_s + survey_station_yaw_rad
        de, dn = e - live_enu[0], n - live_enu[1]
        x_l = cl * de + sl * dn
        y_l = -sl * de + cl * dn
        yaw_l = wrap_angle(psi - live_yaw_rad)
        return x_l, y_l, yaw_l, e, n

    b_live: list[dict[str, Any]] = []
    b_enu: list[list[float]] = []
    for w in b_waypoints:
        xl, yl, yawl, e, n = survey_to_live(float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"]))
        b_live.append({
            "x_m": xl,
            "y_m": yl,
            "yaw_rad": yawl,
            "action": str(w["action"]),
            "phase": str(w["phase"]),
        })
        b_enu.append([e, n, wrap_angle(float(w["yaw_rad"]) + survey_station_yaw_rad)])

    bx0, by0, byaw0 = b_live[0]["x_m"], b_live[0]["y_m"], b_live[0]["yaw_rad"]
    dist = math.hypot(bx0, by0)
    out: list[dict[str, Any]] = []
    enu_out: list[list[float]] = []

    def _push(xl: float, yl: float, yawl: float, action: str, phase: str) -> None:
        out.append({
            "sequence": len(out),
            "x_m": float(xl),
            "y_m": float(yl),
            "yaw_rad": float(wrap_angle(yawl)),
            "action": action,
            "phase": phase,
        })
        enu_out.append([
            float(live_enu[0] + cl * xl - sl * yl),
            float(live_enu[1] + sl * xl + cl * yl),
            float(wrap_angle(yawl + live_yaw_rad)),
        ])

    if dist > min_drive_leg_m:
        hdg = math.atan2(by0, bx0)
        # Avoid a single near-reversal on skid-steer. Project the approach
        # on B's entry axis, then travel across the headland to the start.
        # Both drives and all pivots remain subject to the full swept gate.
        via = []
        if abs(hdg) > math.radians(120):
            ux, uy = math.cos(byaw0), math.sin(byaw0)
            along = ux*bx0 + uy*by0
            corner = (ux*along, uy*along)
            if along > min_drive_leg_m and math.dist(corner,(bx0,by0)) > min_drive_leg_m:
                via.append(corner)
        x0 = y0 = 0.
        for x1,y1 in [*via,(bx0,by0)]:
            hdg = math.atan2(y1-y0,x1-x0)
            _push(x0,y0,hdg,"rotate","approach")
            n_steps = max(1,math.ceil(math.hypot(x1-x0,y1-y0)/step_m))
            for i in range(1,n_steps+1):
                frac = i/n_steps
                _push(x0+(x1-x0)*frac,y0+(y1-y0)*frac,hdg,"drive","approach")
            x0,y0 = x1,y1
        # The connector terminates at B[0]. Classify that shared endpoint as
        # field mission so evaluation splits at the actual entry into B.
        _push(bx0, by0, byaw0, "rotate", b_live[0]["phase"])
    else:
        _push(bx0, by0, byaw0, "rotate", b_live[0]["phase"])

    # The connector already reaches B[0]. Replaying a first drive waypoint
    # would make it a zero-length drive and fail the controller's route gate.
    for item in b_live[1:]:
        _push(item["x_m"], item["y_m"], item["yaw_rad"], item["action"], item["phase"])
    return out, enu_out


def complementary_actions(heading):
    """Fixed additional views in the open headland, without entering an unknown row."""
    def turn(yaw):
        return dict(type="rotate_to", yaw_deg=yaw, speed_rad_s=.65, timeout_s=15)
    return [turn(0.), dict(type="observe",label="along_station",duration_s=1.5),
            turn(-math.copysign(25.,heading)),
            dict(type="observe",label="reverse_oblique",duration_s=1.5),turn(heading)]


def write_continuous_configs(spec: ScenarioSpec, cfg_dir: Path) -> dict[str, Path]:
    paths = write_scenario_files(spec, cfg_dir)
    profile = yaml.safe_load(paths["survey_profile"].read_text())
    profile["actions"].extend(complementary_actions(math.copysign(90.,spec.survey_transverse_m)))
    paths["survey_profile"].write_text(yaml.safe_dump(profile,sort_keys=False))
    max_row_len = max(spec.cornfield_opts.get("row_lengths_m") or [spec.row_length_m])
    survey_x = spec.survey_x_m if spec.survey_x_m is not None else (-max_row_len / 2.0 - 1.15)
    L, W = spec.field_length_m, spec.field_width_m
    est_survey_end_y = spec.survey_y_m + spec.survey_transverse_m * 1.04
    north_y = W / 2.0 - 0.65
    south_y = -W / 2.0 + 0.65
    west_x = -L / 2.0 + 0.70
    east_x = L / 2.0 - 0.70

    west_leg = max(0.25, survey_x - west_x)
    vert_leg = max(0.50, north_y - south_y)
    horiz_leg = max(0.50, east_x - west_x)

    if spec.survey_transverse_m >= 0.0:
        north_leg = max(0.25, north_y - est_survey_end_y)
        # Ends at east headland (east_x, north_y) close to B[0] so continuous approach is short & clear.
        cont_corners = {
            "name": "continuous_corners",
            "initial_pose": {"x_m": round(survey_x, 4), "y_m": round(est_survey_end_y, 4), "yaw_deg": 90.0},
            "actions": [
                {"type": "drive_distance", "distance_m": round(north_leg, 4), "speed_mps": 0.35, "timeout_s": int(north_leg / 0.2 + 15)},
                {"type": "rotate_to", "yaw_deg": 180, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(west_leg, 4), "speed_mps": 0.35, "timeout_s": int(west_leg / 0.2 + 15)},
                {"type": "observe", "label": "corner_1", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": -90, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(vert_leg, 4), "speed_mps": 0.38, "timeout_s": int(vert_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_2", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": 0, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(horiz_leg, 4), "speed_mps": 0.38, "timeout_s": int(horiz_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_3", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": 90, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(vert_leg, 4), "speed_mps": 0.38, "timeout_s": int(vert_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_4", "duration_s": 2.0},
            ],
        }
    else:
        south_leg = max(0.25, est_survey_end_y - south_y)
        # Symmetric mirror for southbound transverse surveys: ends at east headland (east_x, south_y).
        cont_corners = {
            "name": "continuous_corners",
            "initial_pose": {"x_m": round(survey_x, 4), "y_m": round(est_survey_end_y, 4), "yaw_deg": -90.0},
            "actions": [
                {"type": "drive_distance", "distance_m": round(south_leg, 4), "speed_mps": 0.35, "timeout_s": int(south_leg / 0.2 + 15)},
                {"type": "rotate_to", "yaw_deg": 180, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(west_leg, 4), "speed_mps": 0.35, "timeout_s": int(west_leg / 0.2 + 15)},
                {"type": "observe", "label": "corner_1", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": 90, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(vert_leg, 4), "speed_mps": 0.38, "timeout_s": int(vert_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_2", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": 0, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(horiz_leg, 4), "speed_mps": 0.38, "timeout_s": int(horiz_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_3", "duration_s": 2.0},
                {"type": "rotate_to", "yaw_deg": -90, "speed_rad_s": 0.65, "timeout_s": 15},
                {"type": "drive_distance", "distance_m": round(vert_leg, 4), "speed_mps": 0.38, "timeout_s": int(vert_leg / 0.25 + 15)},
                {"type": "observe", "label": "corner_4", "duration_s": 2.0},
            ],
        }
    p_path = cfg_dir / "continuous_corners.yaml"
    p_path.write_text(yaml.safe_dump(cont_corners, sort_keys=False))
    paths["continuous_corners"] = p_path
    return paths


def _route_length(waypoints: list[dict[str, Any]]) -> float:
    total = 0.0
    for a, b in zip(waypoints, waypoints[1:]):
        total += math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
    return total


def run_continuous(runs_root: Path, run_name: str, spec: ScenarioSpec) -> dict[str, Any]:
    path = runs_root / "continuous" / run_name
    if path.exists():
        raise FileExistsError(f"Refusing to reuse existing continuous run dir: {path}")
    # The RGB-D runner is capped at 75 s by isolated.sh. Allow five more
    # seconds for recorder startup/flush plus 4 GiB for navigation and video.
    estimate = check_storage(shutil.disk_usage(runs_root).free, 80)
    if shutil.disk_usage(runs_root).free < 15 * GIB + estimate:
        raise RuntimeError("Insufficient storage reserve for continuous run")

    lease = Path("/tmp/geozigzag-221.lock").open("a")
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        test.bind(("127.0.0.1", 11566))
    if sp.run(["pgrep", "-x", "gzserver"]).returncode == 0:
        raise RuntimeError("Another simulator is active")

    path.mkdir(parents=True, exist_ok=False)
    survey_dir = path / "survey"
    perim_dir = path / "perimeter"
    for d in (survey_dir, perim_dir):
        d.mkdir()
    cfg = write_continuous_configs(spec, path / "configs")
    started = time.time()
    rec: dict[str, Any] = {
        "run_name": run_name,
        "scenario_id": spec.scenario_id,
        "seed": spec.seed,
        "heading_deg": spec.heading_deg,
        "continuous_single_gazebo": True,
        "restarted_gazebo": False,
        "teleported": False,
        "stages": {},
    }

    def _save():
        (path / "result.json").write_text(json.dumps(rec, indent=2, allow_nan=False) + "\n")

    env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        GZZ_SIM_INSTALL=str(runs_root / "install"),
        GZZ_POSE_PLUGIN=str(runs_root / "libgzz_pose.so"),
        GZZ3_CONTACTS=str(runs_root / "libcontacts.so"),
        GZZ3_SCENE="maize",
        GZZ3_CORNFIELD_OPTS=str(cfg["cornfield_opts"].resolve()),
        GZZ3_CORNERS="0",
    )

    sim = vid = s_rec = s_run = p_rec = p_run = m_rec = None
    with (path / "display.log").open("x") as log:
        display = sp.Popen(
            ["Xvfb", "-displayfd", "1", "-nolisten", "tcp", "-screen", "0", "1024x768x24"],
            stdout=sp.PIPE, stderr=log, start_new_session=True,
        )

    def _start(action: str, workdir: Path, log_name: str, *args: str, corners_flag: str = "0") -> sp.Popen:
        local_env = dict(env)
        local_env["GZZ3_CORNERS"] = corners_flag
        with (workdir / log_name).open("x") as log:
            return sp.Popen(
                ["bash", str(HERE / "isolated.sh"), action, str(workdir), *args],
                stdout=log, stderr=sp.STDOUT, env=local_env, start_new_session=True,
            )

    try:
        if not select.select([display.stdout], [], [], 5)[0]:
            raise RuntimeError("Display timeout")
        env["DISPLAY"] = ":" + str(int(display.stdout.readline()))

        # Launch ONE Gazebo instance for the entire flow.
        sim = _start("launch", path, "launch.log", str(cfg["survey_yaml"]), "true")
        wait_for(sim, path / "launch.log", "Publishing odom transforms", 60)
        time.sleep(3)
        vid = _start("video", path, "video.log", "8", "30")

        # Phase 1a: Blind RGB-D survey capture
        s_rec = _start("record", survey_dir, "record.log", str(cfg["survey_yaml"]), corners_flag="0")
        wait_for(s_rec, survey_dir / "record.log", "All requested topics are subscribed", 25)
        survey_yaw = math.radians(spec.heading_deg + spec.survey_yaw_deg)
        s_run = _start("drive", survey_dir, "drive.log", str(cfg["survey_yaml"]), str(cfg["survey_profile"]), str(survey_yaw))
        deadline = time.monotonic() + 95
        while s_run.poll() is None:
            if shutil.disk_usage(runs_root).free < 16 * GIB:
                raise RuntimeError("Storage reserve")
            if sim.poll() is not None or s_rec.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Survey phase failed")
            time.sleep(0.25)
        if s_run.returncode:
            raise RuntimeError(f"Survey runner failed rc={s_run.returncode}")
        stop(s_rec)
        s_rec = None
        rec["stages"]["survey_capture"] = "PASS"
        _save()

        # Phase 1b: Continuous perimeter drive (same Gazebo, NO restart)
        p_rec = _start("record", perim_dir, "record.log", str(cfg["survey_yaml"]), corners_flag="1")
        wait_for(p_rec, perim_dir / "record.log", "All requested topics are subscribed", 25)
        perim_init_yaw_deg = 90.0 if spec.survey_transverse_m >= 0.0 else -90.0
        perim_yaw = math.radians(spec.heading_deg + perim_init_yaw_deg)
        p_run = _start("drive", perim_dir, "drive.log", str(cfg["survey_yaml"]), str(cfg["continuous_corners"]), str(perim_yaw), corners_flag="1")
        deadline = time.monotonic() + 260
        while p_run.poll() is None:
            if shutil.disk_usage(runs_root).free < 16 * GIB:
                raise RuntimeError("Storage reserve")
            if sim.poll() is not None or p_rec.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Perimeter phase failed")
            time.sleep(0.25)
        if p_run.returncode:
            raise RuntimeError(f"Perimeter runner failed rc={p_run.returncode}")
        stop(p_rec)
        p_rec = None
        rec["stages"]["perimeter_capture"] = "PASS"
        _save()

        # Phase 2: Blind corner reduction & blind reconstruction (Gazebo stays alive!)
        fixes_dir = path / "fixes"
        reduce_boundary(perim_dir, survey_dir, fixes_dir)
        rec["stages"]["corners"] = "PASS"

        replay_dir = path / "replay"
        run_survey(survey_dir / "bag", replay_dir, boundary_path=fixes_dir / "boundary.json")
        cand = json.loads((replay_dir / "candidate_imu.json").read_text())
        rec["stages"]["reconstruction"] = cand["geometry"].get("status")
        planner_b = cand.get("planner") or {}
        rec["stages"]["planner_b"] = planner_b.get("status") or cand.get("planner_status")
        if rec["stages"]["reconstruction"] != "GEOMETRY_READY" or rec["stages"]["planner_b"] != "PLANNED":
            rec["status"] = "RECONSTRUCTION_OR_PLAN_ABSTAINED"
            _save()
            return rec
        _save()

        # Evaluator-only independent A + field-B comparison BEFORE taking live_pose
        # so the live entry snapshot does not go stale during offline CPU scoring.
        from .evaluation.reference import evaluate as eval_ref
        from .evaluation.compare import compare_scenario
        from .evaluation.swept import validate as swept_validate
        gt = json.loads((path / "world/ground_truth.json").read_text())
        bounds = [[p["field_m"][0], p["field_m"][1]] for p in gt["field"]["corners"]]
        survey_cfg = json.loads((ROOT / "configs/phase2_wildboar2_survey.json").read_text())
        a_plan = eval_ref(gt, bounds, survey_cfg)
        a_path = path / "A.json"
        a_path.write_text(json.dumps(a_plan, indent=2, allow_nan=False) + "\n")
        # Validate the original blind B mission against A and ground truth on
        # its own before adding the live approach connector to the full sweep.
        field_comparison = compare_scenario(
            a_path=a_path,
            output_dir=path / "score_field_b",
            survey_dir=path,
            replay_dir=replay_dir,
            fixes_path=fixes_dir / "corner_fixes.json",
            scenario_yaml=cfg["survey_yaml"],
        )
        rec["field_b_comparison"] = field_comparison
        rec["stages"]["field_b_gate"] = "PASS" if field_comparison["scenario_only_pass"] else "REJECTED"
        _save()
        if not field_comparison["scenario_only_pass"]:
            rec["status"] = "CONTINUOUS_FIELD_B_REJECTED"
            _save()
            return rec

        # Phase 3: Live sensor-only pose snapshot & continuous approach + B route
        fixes = json.loads((fixes_dir / "corner_fixes.json").read_text())
        origin_ll = fixes["origin_lat_lon"]
        snap_path = path / "live_pose.json"
        snap_cmd = (
            f"set -eo pipefail; source /opt/ros/humble/setup.bash; "
            f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 PYTHONPATH={ROOT}:${{PYTHONPATH:-}}; "
            f"python3 -m experiments.phase3a.live_pose --origin-lat {origin_ll[0]} --origin-lon {origin_ll[1]} --out {snap_path}"
        )
        sp.run(["bash", "-c", snap_cmd], check=True, timeout=25)
        live = json.loads(snap_path.read_text())
        validate_live_snapshot(live)
        rec["live_pose_snapshot"] = live

        mission_b = planner_b["mission_candidate"]
        if (mission_b["execution_authorized"] or mission_b["minimum_wall_clearance_m"] < .30
                or any(c["item"] not in {"headland_m","row_endpoints"}
                       for c in mission_b["manual_confirmation_required"])):
            raise ValueError("Unresolved mission guard before simulation")
        survey_enu = (float(fixes["initial"]["enu_m"][0]), float(fixes["initial"]["enu_m"][1]))
        survey_yaw_rad = float(fixes["initial"]["yaw_rad"])
        live_enu = (float(live["enu_m"][0]), float(live["enu_m"][1]))
        live_yaw_rad = float(live["yaw_rad"])
        waypoints_live, poses_enu = build_continuous_route(
            mission_b["waypoints"],
            survey_station_enu=survey_enu,
            survey_station_yaw_rad=survey_yaw_rad,
            live_enu=live_enu,
            live_yaw_rad=live_yaw_rad,
        )
        total_len = _route_length(waypoints_live)

        # Sensor-only reconstructed-geometry certification for headland/approach rotations.
        # Uses ONLY blind reconstructed walls, working crop polygon, and measured GNSS corners.
        cs_s, ss_s = math.cos(survey_yaw_rad), math.sin(survey_yaw_rad)
        cl_s, sl_s = math.cos(live_yaw_rad), math.sin(live_yaw_rad)
        def _survey_to_live_xy(xs: float, ys: float) -> tuple[float, float]:
            e = survey_enu[0] + cs_s * xs - ss_s * ys
            n = survey_enu[1] + ss_s * xs + cs_s * ys
            de, dn = e - live_enu[0], n - live_enu[1]
            return (cl_s * de + sl_s * dn, -sl_s * de + cl_s * dn)

        measured_bnd = json.loads((fixes_dir / "boundary.json").read_text())
        rot_cert = certify_headland_rotation_bound(
            waypoints_live,
            geometry_model=cand["geometry"].get("geometry_model") or {},
            working_polygon_xy=mission_b.get("working_polygon_xy_odom_m") or [],
            measured_boundary_xy=measured_bnd.get("vertices_xy_m") or [],
            transform_xy=_survey_to_live_xy,
        )
        rec["headland_rotation_certification"] = rot_cert
        _save()

        # Compute comparison.json in field_local for approach + B poses using true origin only inside evaluator.
        comp_origin = gt["origin"]
        hdg = math.radians(gt["field"]["heading_deg"])
        az, _, d = GEOD.inv(comp_origin["longitude_deg"], comp_origin["latitude_deg"], origin_ll[1], origin_ll[0])
        station_offset_enu = np.array([d * math.sin(math.radians(az)), d * math.cos(math.radians(az))])
        c_h, s_h = math.cos(-hdg), math.sin(-hdg)
        rot_t = np.array([[c_h, s_h], [-s_h, c_h]])
        poses_field = []
        for e, n, psi in poses_enu:
            enu_rel = np.array([e, n]) + station_offset_enu
            fx, fy = enu_rel @ rot_t
            poses_field.append([float(fx), float(fy), float(wrap_angle(psi - hdg))])

        hull = [(0.30 * math.cos(t) / math.cos(math.pi / 32), 0.30 * math.sin(t) / math.cos(math.pi / 32))
                for t in np.arange(32) * math.tau / 32]
        plants = [(p["plant_id"], *p["field_xy_m"], p["stem_collision"]["radius_m"]) for p in gt["plants"]]
        sweep_full = swept_validate(poses_field, hull, bounds, plants, 0.03 + 0.03 + 0.003)
        if sweep_full["accepted"] and rot_cert.get("certified") and rot_cert["bound_m"] > 0.03 + 1e-9:
            rot_margin = float(rot_cert["bound_m"]) + 0.03 + 0.003
            rot_reasons: list[str] = []
            for seq in rot_cert["certified_rotate_sequences"]:
                rcheck = swept_validate([poses_field[seq]], hull, bounds, plants, rot_margin)
                if not rcheck["accepted"]:
                    rot_reasons.extend(f"WP{seq}: {r}" for r in rcheck["reasons"])
            if rot_reasons:
                sweep_full = {
                    **sweep_full,
                    "accepted": False,
                    "reasons": [*sweep_full["reasons"], *rot_reasons],
                }
        score_dir = path / "score"
        score_dir.mkdir()
        comp_payload = {
            "frame": "field_local",
            "continuous": True,
            "poses": poses_field,
            "field_poses": field_comparison["poses"],
            "field_lanes": field_comparison["lanes"],
            "field_full_crop_span": field_comparison["full_crop_span"],
            "field_length_delta_m": field_comparison["length_delta_m"],
            "sweep": sweep_full,
            "scenario_only_pass": bool(sweep_full["accepted"]),
            "physical_approval": False,
            "entry": "continuous from live sensor pose without Gazebo restart",
            "station": ((station_offset_enu + np.array(live["enu_m"])) @ rot_t).tolist(),
            "yaw": float(wrap_angle(float(live["yaw_rad"]) - hdg)),
        }
        (score_dir / "comparison.json").write_text(json.dumps(comp_payload, indent=2, allow_nan=False) + "\n")
        rec["full_sweep"] = sweep_full
        rec["stages"]["full_sweep_gate"] = "PASS" if sweep_full["accepted"] else "REJECTED"
        if not sweep_full["accepted"]:
            rec["status"] = "CONTINUOUS_GATE_REJECTED"
            _save()
            return rec

        # Save registration & mission (sensor-only frame!)
        reg = {
            "lat_lon": origin_ll,
            "offset": [float(live["enu_m"][0]), float(live["enu_m"][1])],
            "yaw": float(live["yaw_rad"]),
        }
        limits = dict(json.loads((ROOT / "configs/phase2_nominal_mvp.json").read_text())["execution"]["controller"])
        path_sim_deadline = max(600.0, total_len / 0.05 + 240.0)
        limits["path_sim_deadline_s"] = path_sim_deadline
        limits["path_wall_deadline_s"] = max(1200.0, 2.0 * path_sim_deadline)
        if rot_cert.get("certified") and float(rot_cert["bound_m"]) > float(limits["hard_cross_track_bound_m"]) + 1e-9:
            limits["headland_rotation_drift_bound_m"] = float(rot_cert["bound_m"])
        mission = {
            "status": "provisional_simulation_only",
            "frame_id": "odom",
            "row_count": int(mission_b["row_count"]),
            "route_length_m": float(total_len),
            "waypoints": waypoints_live,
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
        (path / "registration.json").write_text(json.dumps(reg, indent=2, allow_nan=False) + "\n")
        (path / "mission.json").write_text(json.dumps(mission, indent=2, allow_nan=False) + "\n")
        mission_sha = hashlib.sha256((path / "mission.json").read_bytes()).hexdigest()

        # Recheck the separate navigation budget after capture and replay.
        if shutil.disk_usage(runs_root).free < 19 * GIB:
            raise RuntimeError("Insufficient reserve for mission recording")
        # Phase 4: Execute on the SAME live Gazebo!
        m_rec = _start("mission_record", path, "mission_record.log")
        wait_for(m_rec, path / "mission_record.log", "Subscribed to topic '/wildboar_sim/odom'", 25)
        eo = live["encoder_odom"]
        pre_cmd = (
            f"set -eo pipefail; source /opt/ros/humble/setup.bash; "
            f"export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 PYTHONPATH={ROOT}:${{PYTHONPATH:-}}; "
            f"python3 scripts/phase2/preflight_no_command.py --output {path}/preflight.json "
            f"--task-id GZZ3A-CONT --bag-entry-x-m {eo['x_m']} --bag-entry-y-m {eo['y_m']} "
            f"--bag-entry-yaw-rad {eo['yaw_rad']} --expected-recorder-fqn /phase3a_recorder"
        )
        sp.run(["bash", "-c", pre_cmd], check=True, timeout=25, cwd=ROOT)
        pre = json.loads((path / "preflight.json").read_text())
        if pre["status"] != "PASS" or not all(pre["gates"].values()):
            raise RuntimeError(f"Continuous preflight failed: {pre.get('gates')}")
        rec["stages"]["preflight"] = "PASS"
        _save()

        mission_cmd = ["bash", str(HERE / "isolated.sh"), "mission", str(path), mission_sha]
        rc = run_controller_with_pty(
            mission_cmd,
            env=env,
            log_path=path / "controller.log",
            recorder_proc=m_rec,
            sim_proc=sim,
            root_for_disk=runs_root,
            deadline_s=1800.0,
        )
        rec["controller_rc"] = rc
        rec["stages"]["execution"] = "PASS" if rc == 0 else f"FAIL_RC_{rc}"
        time.sleep(2.1)
    except BaseException as exc:
        rec["failure"] = f"{type(exc).__name__}: {exc}"
        rec["status"] = "FAILED"
        raise
    finally:
        for key, proc in (
            ("video", vid),
            ("mission_recorder", m_rec),
            ("survey_runner", s_run),
            ("survey_recorder", s_rec),
            ("perim_runner", p_run),
            ("perim_recorder", p_rec),
            ("sim", sim),
            ("display", display),
        ):
            if proc is not None and proc.poll() is None:
                rec[f"stop_{key}"] = stop(proc)
        rec["duration_wall_s"] = round(time.time() - started, 2)
        rec["video_recorded"] = (path / "pov.mp4").exists()
        if "status" not in rec:
            rec["status"] = "MISSION_COMPLETE" if rec["stages"].get("execution") == "PASS" else "EXECUTION_FAILED"
        _save()
        lease.close()

    # Post-execution evaluation & visualization
    if (path / "events.jsonl").is_file() and (path / "estimate.csv").is_file():
        try:
            from .evaluation.trajectory import score as score_traj
            rec["trajectory_metrics"] = score_traj(
                path, runs_root, path / "eval",
                heading_deg=spec.heading_deg,
                comparison_path=path / "score/comparison.json",
                a_path=path / "A.json",
            )
            rec["stages"]["trajectory_eval"] = "PASS"
        except Exception as exc:
            rec["stages"]["trajectory_eval"] = f"FAIL: {type(exc).__name__}: {exc}"
        try:
            from .evaluation.visualize import render_topdown_video, combine_side_by_side
            render_topdown_video(path, path / "score/comparison.json", path / "topdown.mp4", a_path=path / "A.json")
            if (path / "pov.mp4").is_file():
                combine_side_by_side(path / "pov.mp4", path / "topdown.mp4", path / "combined.mp4")
            rec["stages"]["exec_video"] = "PASS"
        except Exception as exc:
            rec["stages"]["exec_video"] = f"WARN: {type(exc).__name__}: {exc}"
        _save()
    return rec


def main(argv: list[str] | None = None) -> int:
    from .campaign import default_matrix, generalization_matrix
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_root", type=Path)
    parser.add_argument("run_name")
    parser.add_argument("--scenario-id", default="S01")
    args = parser.parse_args(argv)
    if args.scenario_id == "S01":
        spec = ScenarioSpec(
            scenario_id="S01", label="nominal", seed=301,
            field_length_m=13.0, field_width_m=6.0, heading_deg=17.0,
            row_count=3, row_length_m=7.0, row_spacing_m=1.05,
            description="Nominal 3-row maize field (seed 301, continuous)",
        )
    else:
        pool = [*default_matrix(), *generalization_matrix()]
        spec = next(s for s in pool if s.scenario_id == args.scenario_id)
    res = run_continuous(args.runs_root.resolve(), args.run_name, spec)
    print(json.dumps({"status": res["status"], "stages": res["stages"]}, indent=2))
    return 0 if res["status"] == "MISSION_COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
