from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import pytest

from experiments.phase3a.evaluation.trajectory import score
from experiments.phase3a.evaluation.visualize import (
    combine_side_by_side,
    render_campaign_summary,
    render_topdown_video,
)


def _field_to_world_enu(fx: float, fy: float, fyaw: float, heading_deg: float) -> tuple[float, float, float, float, float, float]:
    h = math.radians(heading_deg)
    c, s = math.cos(h), math.sin(h)
    east = fx * c - fy * s
    north = fx * s + fy * c
    wyaw = fyaw + h
    qz = math.sin(wyaw / 2.0)
    qw = math.cos(wyaw / 2.0)
    return east, north, 0.0, 0.0, qz, qw


def _field_to_controller_odom(fx: float, fy: float, fyaw: float, b0: tuple[float, float, float]) -> tuple[float, float, float]:
    dx = fx - b0[0]
    dy = fy - b0[1]
    c, s = math.cos(b0[2]), math.sin(b0[2])
    ox = c * dx + s * dy
    oy = -s * dx + c * dy
    oyaw = (fyaw - b0[2] + math.pi) % (2.0 * math.pi) - math.pi
    return ox, oy, oyaw


def _build_synthetic_run(
    tmp_path: Path,
    *,
    heading_deg: float = 42.0,
    include_plant_contact: bool = False,
    truncate_contacts_tail: bool = False,
    rotation_phys_drift_m: float = 0.025,
    rotation_est_drift_m: float = 0.018,
    include_approach: bool = False,
) -> tuple[Path, Path, Path]:
    run_dir = tmp_path / "run_syn"
    world_dir = run_dir / "world"
    world_dir.mkdir(parents=True)

    plants = []
    for rid, y_off in ((1, -1.05), (2, 0.0), (3, 1.05)):
        for idx, x_pos in enumerate((-3.0, -1.5, 0.0, 1.5, 3.0), start=1):
            plants.append({
                "plant_id": f"plant_r{rid:03d}_p{idx:04d}",
                "row_id": rid,
                "field_xy_m": [x_pos, y_off],
                "scale": 0.25,
                "canopy_collision": None,
                "stem_collision": {"radius_m": 0.02},
            })

    gt = {
        "field": {
            "heading_deg": heading_deg,
            "length_m": 13.0,
            "width_m": 6.0,
            "corners": [
                {"field_m": [-6.5, -3.0, 0.0]},
                {"field_m": [6.5, -3.0, 0.0]},
                {"field_m": [6.5, 3.0, 0.0]},
                {"field_m": [-6.5, 3.0, 0.0]},
            ],
        },
        "rows": [
            {"row_id": 1, "field_offset_m": -1.05, "start": {"field_m": [-3.0, -1.05, 0.0]}, "end": {"field_m": [3.0, -1.05, 0.0]}},
            {"row_id": 2, "field_offset_m": 0.0, "start": {"field_m": [-3.0, 0.0, 0.0]}, "end": {"field_m": [3.0, 0.0, 0.0]}},
            {"row_id": 3, "field_offset_m": 1.05, "start": {"field_m": [-3.0, 1.05, 0.0]}, "end": {"field_m": [3.0, 1.05, 0.0]}},
        ],
        "plants": plants,
    }
    (world_dir / "ground_truth.json").write_text(json.dumps(gt), encoding="utf-8")

    # Reference A along aisle y = -0.525 from x = -4.0 to +4.0
    a_wps = [
        {"sequence": 0, "x_m": -4.0, "y_m": -0.525, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
        {"sequence": 1, "x_m": 0.0, "y_m": -0.525, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
        {"sequence": 2, "x_m": 4.0, "y_m": -0.525, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
    ]
    a_path = tmp_path / "A.json"
    a_path.write_text(json.dumps({
        "status": "PLANNED",
        "mission_candidate": {"waypoints": a_wps},
    }), encoding="utf-8")

    # Blind mission B shifted +0.005 m laterally (y = -0.520), plus rotate waypoint at x = 4.0
    b_poses = [
        [-4.0, -0.520, 0.0],
        [0.0, -0.520, 0.0],
        [4.0, -0.520, 0.0],
        [4.0, -0.520, 1.5707963267948966],
    ]
    if include_approach:
        # Full B field-local path is aligned with the controller mission. The
        # shared connector endpoint is the first field waypoint at x=-2 m.
        b_poses = [
            [-4.0, -0.520, 0.0], [-2.0, -0.520, 0.0],
            [-2.0, -0.520, 0.0], [0.0, -0.520, 0.0],
            [4.0, -0.520, 0.0], [4.0, -0.520, 1.5707963267948966],
        ]
    b0 = tuple(b_poses[0])
    comp_path = tmp_path / "comparison.json"
    comp_path.write_text(json.dumps({
        "poses": b_poses,
        "continuous": include_approach,
        "field_poses": b_poses[2:] if include_approach else None,
        "full_crop_span": True,
        "lanes": [{"rmse_m": 0.005, "max_abs_m": 0.005}],
        "length_delta_m": 0.0,
        "sweep": {"accepted": True, "minimum_clearance_m": 0.205},
    }), encoding="utf-8")

    # Mission waypoints in controller odom rooted at b0
    mission_wps = []
    if include_approach:
        ox0, oy0, oyaw0 = _field_to_controller_odom(-4.0, -0.520, 0.0, b0)
        ox1, oy1, oyaw1 = _field_to_controller_odom(-2.0, -0.520, 0.0, b0)
        mission_wps.extend([
            {"sequence": 0, "x_m": ox0, "y_m": oy0, "yaw_rad": oyaw0, "action": "drive", "phase": "entry_connector"},
            {"sequence": 1, "x_m": ox1, "y_m": oy1, "yaw_rad": oyaw1, "action": "drive", "phase": "entry_connector"},
        ])
        start_seq = 2
        field_pts = [(-2.0, -0.520, 0.0, "rotate", "row"), (0.0, -0.520, 0.0, "drive", "row"), (4.0, -0.520, 0.0, "drive", "row"), (4.0, -0.520, 1.5707963267948966, "rotate", "headland")]
    else:
        start_seq = 0
        field_pts = [
            (-4.0, -0.520, 0.0, "rotate", "row"),
            (0.0, -0.520, 0.0, "drive", "row"),
            (4.0, -0.520, 0.0, "drive", "row"),
            (4.0, -0.520, 1.5707963267948966, "rotate", "headland"),
        ]
    for k, (fx, fy, fyaw, act, ph) in enumerate(field_pts, start=start_seq):
        ox, oy, oyaw = _field_to_controller_odom(fx, fy, fyaw, b0)
        mission_wps.append({"sequence": k, "x_m": ox, "y_m": oy, "yaw_rad": oyaw, "action": act, "phase": ph})
    (run_dir / "mission.json").write_text(json.dumps({"waypoints": mission_wps}), encoding="utf-8")

    # Timeline: t = 10s..18s driving x=-4..+4 at y=-0.508 (+0.012 m lateral wrt B, +0.017 m wrt A)
    # t = 18s..20s rotating at x=+4 with controlled physical & estimated drift
    t0_ns = 10_000_000_000
    t_drive_end_ns = 18_000_000_000
    t1_ns = 20_000_000_000
    rot_seq = mission_wps[-1]["sequence"]

    events = [{"event": "mission_start", "sim_stamp_ns": t0_ns, "waypoint_sequence": 0}]
    if include_approach:
        t_app_end = 12_000_000_000
        events.extend([
            {"event": "waypoint_started", "sim_stamp_ns": t0_ns, "waypoint_sequence": 0, "action": "drive", "phase": "entry_connector"},
            {"event": "waypoint_reached", "sim_stamp_ns": t0_ns, "waypoint_sequence": 0, "action": "drive", "phase": "entry_connector"},
            {"event": "waypoint_started", "sim_stamp_ns": t0_ns, "waypoint_sequence": 1, "action": "drive", "phase": "entry_connector"},
            {"event": "waypoint_reached", "sim_stamp_ns": t_app_end, "waypoint_sequence": 1, "action": "drive", "phase": "entry_connector"},
            {"event": "waypoint_started", "sim_stamp_ns": t_app_end, "waypoint_sequence": 2, "action": "drive", "phase": "row"},
            {"event": "waypoint_reached", "sim_stamp_ns": t_app_end, "waypoint_sequence": 2, "action": "drive", "phase": "row"},
            {"event": "waypoint_started", "sim_stamp_ns": t_app_end, "waypoint_sequence": 3, "action": "drive", "phase": "row"},
            {"event": "waypoint_reached", "sim_stamp_ns": t_drive_end_ns, "waypoint_sequence": 3, "action": "drive", "phase": "row"},
        ])
    else:
        events.extend([
            {"event": "waypoint_started", "sim_stamp_ns": t0_ns, "waypoint_sequence": 0, "action": "rotate", "phase": "row"},
            {"event": "waypoint_reached", "sim_stamp_ns": t0_ns, "waypoint_sequence": 0, "action": "rotate", "phase": "row"},
            {"event": "waypoint_started", "sim_stamp_ns": t0_ns, "waypoint_sequence": 1, "action": "drive", "phase": "row"},
            {"event": "waypoint_reached", "sim_stamp_ns": 14_000_000_000, "waypoint_sequence": 1, "action": "drive", "phase": "row"},
            {"event": "waypoint_started", "sim_stamp_ns": 14_000_000_000, "waypoint_sequence": 2, "action": "drive", "phase": "row"},
            {"event": "waypoint_reached", "sim_stamp_ns": t_drive_end_ns, "waypoint_sequence": 2, "action": "drive", "phase": "row"},
        ])

    rot_start_odom = _field_to_controller_odom(4.0, -0.504, 0.02, b0)
    rot_end_odom = _field_to_controller_odom(4.0 + rotation_est_drift_m, -0.504, 1.57, b0)
    events.extend([
        {
            "event": "waypoint_started",
            "sim_stamp_ns": t_drive_end_ns,
            "waypoint_sequence": rot_seq,
            "action": "rotate",
            "phase": "headland",
            "actual_pose": {"x_m": rot_start_odom[0], "y_m": rot_start_odom[1], "yaw_rad": rot_start_odom[2]},
        },
        {
            "event": "waypoint_reached",
            "sim_stamp_ns": t1_ns,
            "waypoint_sequence": rot_seq,
            "action": "rotate",
            "phase": "headland",
            "actual_pose": {"x_m": rot_end_odom[0], "y_m": rot_end_odom[1], "yaw_rad": rot_end_odom[2]},
        },
        {"event": "mission_complete", "sim_stamp_ns": t1_ns, "waypoint_sequence": rot_seq},
    ])
    (run_dir / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\n", encoding="utf-8")

    # Write poses.csv and estimate.csv
    with (world_dir / "poses.csv").open("w", newline="", encoding="utf-8") as pf, (run_dir / "estimate.csv").open("w", newline="", encoding="utf-8") as ef:
        pw = csv.writer(pf)
        ew = csv.writer(ef)
        pw.writerow(["stamp_ns", "bx", "by", "bz", "bqx", "bqy", "bqz", "bqw"])
        ew.writerow(["stamp_ns", "x", "y", "yaw", "fix_age_s", "v", "w"])
        n_drive = 41
        for i in range(n_drive):
            alpha = i / (n_drive - 1)
            ts = t0_ns + int(round(alpha * (t_drive_end_ns - t0_ns)))
            fx = -4.0 + 8.0 * alpha
            fy = -0.508
            fyaw = 0.0
            bx, by, qx, qy, qz, qw = _field_to_world_enu(fx, fy, fyaw, heading_deg)
            pw.writerow([ts, bx, by, 0.2, qx, qy, qz, qw])
            # Estimate offset by +0.004 m in y and +0.02 rad in yaw relative to C
            ox, oy, oyaw = _field_to_controller_odom(fx, fy + 0.004, fyaw + 0.02, b0)
            ew.writerow([ts, ox, oy, oyaw, 0.01, 1.0, 0.0])

        n_rot = 10
        for j in range(1, n_rot + 1):
            beta = j / n_rot
            ts = t_drive_end_ns + int(round(beta * (t1_ns - t_drive_end_ns)))
            fx = 4.0 + rotation_phys_drift_m * beta
            fy = -0.508
            fyaw = 1.5707963267948966 * beta
            bx, by, qx, qy, qz, qw = _field_to_world_enu(fx, fy, fyaw, heading_deg)
            pw.writerow([ts, bx, by, 0.2, qx, qy, qz, qw])
            ox, oy, oyaw = _field_to_controller_odom(4.0 + rotation_est_drift_m * beta, -0.504, fyaw + 0.02, b0)
            ew.writerow([ts, ox, oy, oyaw, 0.01, 0.0, 0.78])

    # Write contacts.csv
    contacts_path = world_dir / "contacts.csv"
    with contacts_path.open("w", newline="", encoding="utf-8") as cf:
        cw = csv.writer(cf)
        cw.writerow(["stamp_ns", "collision1", "collision2", "x", "y", "z", "points"])
        cw.writerow([12_000_000_000, "wildboar_sim::left_wheel::tire_collision", "field::link::collision", 0.0, 0.0, 0.0, 6])
        cw.writerow([13_000_000_000, "wildboar_sim::right_wheel::tire_collision", "field::link::collision", 0.5, 0.1, 0.0, 8])
        if include_plant_contact:
            px, py, *_ = _field_to_world_enu(-3.0, -1.05, 0.0, heading_deg)
            cw.writerow([14_500_000_000, "wildboar_sim::box::col", "plant_r001_p0001::plant::stem", px, py, 0.35, 3])
    if truncate_contacts_tail:
        with contacts_path.open("a", encoding="utf-8") as cf:
            cf.write("19999000000")

    return run_dir, comp_path, a_path


def test_abc_estimate_metrics_rotation_drift_and_plot_outputs(tmp_path: Path):
    run_dir, comp_path, a_path = _build_synthetic_run(
        tmp_path,
        heading_deg=42.0,
        include_plant_contact=False,
        rotation_phys_drift_m=0.025,
        rotation_est_drift_m=0.018,
    )
    out_dir = tmp_path / "eval_out"
    res = score(run_dir, None, out_dir, comparison_path=comp_path, a_path=a_path)

    assert res["completed"] is True
    assert res["mission_status"] == "mission_complete"
    assert res["heading_deg"] == pytest.approx(42.0)
    assert res["waypoints_completed"] == 4
    assert res["waypoints_total"] == 4

    # A is at y=-0.525, B at y=-0.520 => 5 mm lateral offset
    assert res["a_vs_b"]["lateral_rmse_m"] == pytest.approx(0.005, abs=1e-6)
    # C is at y=-0.508 => +12 mm lateral wrt B, +17 mm wrt A
    assert res["b_vs_c"]["lateral_rmse_m"] == pytest.approx(0.012, abs=1e-4)
    assert res["a_vs_c"]["lateral_rmse_m"] == pytest.approx(0.017, abs=1e-4)

    # Estimate vs C: 4 mm during drive, slightly differing during 2s rotation
    assert 0.003 <= res["estimate_vs_c"]["xy_rmse_m"] <= 0.012
    assert res["estimate_vs_c"]["yaw_rmse_deg"] == pytest.approx(math.degrees(0.02), abs=0.05)

    # Rotation drift on final rotate waypoint
    rot_entries = [d for d in res["rotation_drifts_m"] if d["waypoint_sequence"] == 3]
    assert len(rot_entries) == 1
    assert rot_entries[0]["max_physical_drift_m"] == pytest.approx(0.025, abs=1e-4)
    assert rot_entries[0]["max_estimated_drift_m"] == pytest.approx(0.018, abs=1e-4)

    # Contacts: wheel-ground filtered, zero crop hits
    assert res["contacts"]["ground_wheel_rows_filtered"] == 2
    assert res["contacts"]["crop_contact_rows"] == 0
    assert res["contacts"]["distinct_plants_affected"] == 0
    assert res["sweep_c"]["accepted"] is True

    # Both PNG and SVG plots emitted
    assert (out_dir / "trajectory.png").is_file()
    assert (out_dir / "trajectory.png").stat().st_size > 5_000
    assert (out_dir / "trajectory.svg").is_file()
    assert (out_dir / "trajectory.svg").stat().st_size > 5_000


def test_plant_contact_detection_and_truncated_tail_regression(tmp_path: Path):
    run_dir, comp_path, a_path = _build_synthetic_run(
        tmp_path,
        heading_deg=17.0,
        include_plant_contact=True,
        truncate_contacts_tail=True,
        include_approach=True,
    )
    out_dir = tmp_path / "eval_contact"
    res = score(run_dir, None, out_dir, comparison_path=comp_path, a_path=a_path)

    contacts = res["contacts"]
    assert contacts["truncated_tail_rows"] == 1
    assert contacts["ground_wheel_rows_filtered"] == 2
    assert contacts["crop_contact_rows"] == 1
    assert contacts["distinct_plants_affected"] == 1
    assert contacts["plant_episode_count"] == 1
    assert contacts["plant_episodes"][0]["plant_id"] == "plant_r001_p0001"
    assert contacts["plant_episodes"][0]["right_censored"] is False
    assert res["contact_records"] == 1

    # Separate approach_metrics and field_metrics reported when entry_connector waypoints exist
    assert res["approach_metrics"] is not None
    assert res["field_metrics"] is not None
    assert res["approach_metrics"]["path_length_m"] == pytest.approx(2.0, abs=0.05)
    assert res["a_vs_b"]["lateral_rmse_m"] == pytest.approx(0.005, abs=1e-6)
    assert res["b_vs_c"]["lateral_rmse_m"] == pytest.approx(0.012, abs=1e-4)
    assert res["a_vs_c"]["lateral_rmse_m"] == pytest.approx(0.017, abs=1e-4)
    assert res["full_route_metrics"]["b_vs_c"]["path_length_m"] > res["b_vs_c"]["path_length_m"]


def test_render_campaign_summary_smoke(tmp_path: Path):
    summary = {
        "scenarios": [
            {
                "scenario_id": "S02",
                "label": "rotated_seed",
                "status": "MISSION_COMPLETE",
                "stages": {
                    "perimeter": "PASS",
                    "survey_capture": "PASS",
                    "corners": "PASS",
                    "reconstruction": "GEOMETRY_READY",
                    "planner_b": "PLANNED",
                    "compare_gate": "PASS",
                    "execution": "PASS",
                },
                "comparison_summary": {
                    "scenario_only_pass": True,
                    "wall_count_error": 0,
                    "lane_count_error": 0,
                    "spacing_error_m": -0.004,
                    "direction_error_deg": 0.12,
                    "lanes": [{"rmse_m": 0.006}],
                    "sweep": {"accepted": True, "minimum_clearance_m": 0.185},
                },
                "trajectory_metrics": {
                    "completed": True,
                    "b_vs_c": {"lateral_rmse_m": 0.0031},
                    "estimate_vs_c": {"xy_rmse_m": 0.0012},
                    "sweep_c": {"accepted": True, "minimum_clearance_m": 0.178},
                    "contacts": {"distinct_plants_affected": 0, "crop_contact_rows": 0},
                },
            },
            {
                "scenario_id": "S06",
                "label": "irregular_rows",
                "status": "RECONSTRUCTION_ABSTAINED",
                "stages": {
                    "perimeter": "PASS",
                    "survey_capture": "PASS",
                    "corners": "PASS",
                    "reconstruction": "ABSTAINED_SPACING_INCONSISTENT",
                    "planner_b": None,
                    "compare_gate": "REJECTED",
                    "execution": "SKIPPED_GATE_NOT_PASSED",
                },
                "comparison_summary": {
                    "scenario_only_pass": False,
                    "wall_count_error": 0,
                    "lane_count_error": 0,
                    "spacing_error_m": 0.01,
                    "direction_error_deg": -0.25,
                    "lanes": [],
                    "sweep": None,
                },
            },
        ]
    }
    summary_path = tmp_path / "summary.json"
    summary_path.write_text(json.dumps(summary), encoding="utf-8")
    out_dir = tmp_path / "figs"
    info = render_campaign_summary(summary_path, out_dir)
    assert info["scenario_count"] == 2
    assert (out_dir / "campaign_summary.png").is_file()
    assert (out_dir / "campaign_summary.svg").is_file()


def test_topdown_and_side_by_side_video_smoke(tmp_path: Path):
    run_dir, comp_path, a_path = _build_synthetic_run(tmp_path, include_plant_contact=True)
    top1 = tmp_path / "top1.mp4"
    top2 = tmp_path / "top2.mp4"
    combined = tmp_path / "combined.mp4"
    r1 = render_topdown_video(run_dir, comp_path, top1, a_path=a_path, fps=8.0, max_frames=16)
    r2 = render_topdown_video(run_dir, comp_path, top2, a_path=a_path, fps=10.0, max_frames=10)
    sbs = combine_side_by_side(top1, top2, combined, target_height=360)
    assert r1["frames_encoded"] == 16
    assert r2["frames_encoded"] == 10
    assert combined.is_file() and combined.stat().st_size > 2_000
    assert sbs["duration_s"] >= 1.9



def test_live_entry_orientation_is_not_initial_turn_target():
    from experiments.phase3a.evaluation.trajectory import entry_pose
    comp = dict(continuous=True,station=[2.,3.],yaw=1.,poses=[[2.,3.,-2.]])
    assert list(entry_pose(comp)) == [2.,3.,1.]


def test_contact_end_stamp_handles_small_plugin_shutdown_skew(tmp_path: Path):
    from experiments.phase3a.evaluation.trajectory import _contact_end_stamp_ns

    csv_path = tmp_path / "contacts.csv"
    csv_path.write_text(
        "stamp_ns,collision1,collision2,x,y,z,points\n"
        "1000000000,wildboar_sim::wheel_1,field::link::collision,0,0,0,4\n"
        "1004000000,wildboar_sim::wheel_1,field::link::collision,0,0,0,4\n",
        encoding="utf-8",
    )
    # 130 ms shutdown flush skew (<= 500 ms pose_recorder 100-row flush cadence) advances end_stamp_ns
    assert _contact_end_stamp_ns(csv_path, 1_000_000_000) == 1_004_000_000
    assert _contact_end_stamp_ns(csv_path, 874_000_000) == 1_004_000_000
    # Skew > 500 ms fails closed by returning pose_end_ns (so analyze_contacts raises)
    assert _contact_end_stamp_ns(csv_path, 400_000_000) == 400_000_000
    # Truncated tail line falls back to prior complete contact row
    csv_path.write_text(
        "stamp_ns,collision1,collision2,x,y,z,points\n"
        "1004000000,wildboar_sim::wheel_1,field::link::collision,0,0,0,4\n"
        "1005000000,wildboar_sim::whe",
        encoding="utf-8",
    )
    assert _contact_end_stamp_ns(csv_path, 1_000_000_000) == 1_004_000_000
