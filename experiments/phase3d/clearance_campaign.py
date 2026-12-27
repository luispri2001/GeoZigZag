"""Offline three-envelope replay over Neon’s twelve frozen runs.

No ROS graph, truth consumer in planning, simulator, or hardware is started.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import shapely



SCENARIOS = {
    "D01": "D01_e03_margin_audit_r2",
    "D02": "D02_e10_margin_audit",
    "D03": "D03_narrow4_082_boundary",
    "D04": "D04_reg3_north_rot_spawn_r2",
    "D05": "D05_irreg4_nw_v10",
    "D06": "D06_gaps4_v3_south",
    "D07": "D07_vt5_sw_dense",
    "D08": "D08_rows6_irreg_west",
    "D09": "D09_rows8_reg_wide",
    "D10": "D10_long12_near_range_r2",
    "D11": "D11_long18_beyond_sensor_blind_r2",
    "D12": "D12_long18_studio_edit",
}
GRID_M = 0.05
MARGIN_M = GRID_M  # one historical 5 cm Nav2 costmap cell, reported as a diagnostic guard band


def read_pose_rows(path: Path, start_s: float) -> np.ndarray:
    def complete_rows(stream):
        for line in stream:
            if not line.endswith("\n"):
                break  # interrupted recorder can leave a partial final row
            if line.count(",") != 14:
                raise ValueError(f"Malformed interior pose row in {path}")
            yield line

    with path.open() as stream:
        next(stream)
        rows = np.loadtxt(complete_rows(stream),
                          delimiter=",", usecols=(0, 1, 2, 4, 5, 6, 7))
    rows = rows[rows[:, 0] >= start_s * 1e9]
    if len(rows) < 2 or not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError(f"insufficient monotonic execution poses in {path}")
    yaw = Rotation.from_quat(rows[:, 3:]).as_euler("xyz")[:, 2]
    return np.column_stack((rows[:, 0] * 1e-9, rows[:, 1:3], yaw))


def stems_from_world(path: Path):
    root = ET.parse(path)
    models = [m for m in root.findall("world/model") if (m.get("name") or "").startswith("plant_")]
    if not models:
        raise ValueError(f"no plant models in {path}")
    xy, radii, names = [], [], []
    for model in models:
        pose = list(map(float, model.findtext("pose").split()))
        xy.append(pose[:2])
        radii.append(float(model.findtext(".//collision/geometry/cylinder/radius")))
        names.append(model.get("name"))
    return np.asarray(xy), np.asarray(radii), names


def contacts(path: Path, plant_names: list[str]):
    records = rows = events = incomplete = 0
    active = False
    plant_set = set(plant_names)
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        for record in reader:
            records += 1
            if not all(record.get(k) for k in ("stamp_ns", "collision1", "collision2", "points")):
                incomplete += 1
                active = False
                continue
            hit = any(record[k].split("::", 1)[0] in plant_set for k in ("collision1", "collision2"))
            if hit:
                rows += 1
                if not active:
                    events += 1
            active = hit
    return dict(records=records, complete_records=records-incomplete, incomplete_records=incomplete,
                stem_contact_rows=rows, stem_contact_events=events)


def footprint_stats(poses, stems, radii, xy=None):
    if xy is None:
        return disk_stats(poses, stems, radii, 0.30)
    poly = shapely.Polygon(xy)
    if not poly.is_valid or not poly.contains(shapely.Point(0, 0)):
        raise ValueError("Invalid footprint")
    bound = np.linalg.norm(xy, axis=1).max()
    tree = cKDTree(stems)
    best = (float("inf"), 0, 0)
    below_zero = below_margin = 0
    for start in range(0, len(poses), 10000):
        p = poses[start:start + 10000, 1:4]
        nearest, _ = tree.query(p[:, :2])
        # Every closer polygon/surface pair must be inside this search radius.
        candidates = tree.query_ball_point(p[:, :2], nearest + bound + radii.max() + 1e-12)
        sizes = np.fromiter((len(c) for c in candidates), dtype=np.int64, count=len(p))
        ii = np.repeat(np.arange(len(p)), sizes)
        jj = np.concatenate(candidates).astype(np.int64)
        delta = stems[jj] - p[ii, :2]
        c, s = np.cos(p[ii, 2]), np.sin(p[ii, 2])
        pts = shapely.points(c*delta[:, 0] + s*delta[:, 1], -s*delta[:, 0] + c*delta[:, 1])
        dist = shapely.distance(poly.exterior, pts) * np.where(shapely.contains(poly, pts), -1, 1) - radii[jj]
        # The lowest gap for each sample is needed for sample counts.
        values = np.full(len(p), np.inf)
        np.minimum.at(values, ii, dist)
        below_zero += int(np.sum(values < 0))
        below_margin += int(np.sum(values < MARGIN_M))
        k = int(dist.argmin())
        if dist[k] < best[0]:
            best = (float(dist[k]), start + int(ii[k]), int(jj[k]))
    return dict(min_gap_m=best[0], stamp_s=float(poses[best[1], 0]),
                limiting_plant_index=best[2], samples_below_0_m=below_zero,
                samples_below_margin_m=below_margin)


def disk_stats(poses, stems, radii, radius):
    """Exact circle-to-circle signed gap, including each stem radius."""
    tree = cKDTree(stems)
    best = (float("inf"), 0, 0)
    below_zero = below_margin = 0
    for start in range(0, len(poses), 10000):
        p = poses[start:start + 10000, 1:3]
        nearest, _ = tree.query(p)
        candidates = tree.query_ball_point(p, nearest + radii.max() + 1e-12)
        sizes = np.fromiter((len(c) for c in candidates), dtype=np.int64, count=len(p))
        ii = np.repeat(np.arange(len(p)), sizes)
        jj = np.concatenate(candidates).astype(np.int64)
        dist = np.linalg.norm(stems[jj] - p[ii], axis=1) - radius - radii[jj]
        values = np.full(len(p), np.inf)
        np.minimum.at(values, ii, dist)
        below_zero += int(np.sum(values < 0))
        below_margin += int(np.sum(values < MARGIN_M))
        k = int(dist.argmin())
        if dist[k] < best[0]:
            best = (float(dist[k]), start + int(ii[k]), int(jj[k]))
    return dict(min_gap_m=best[0], stamp_s=float(poses[best[1], 0]),
                limiting_plant_index=best[2], samples_below_0_m=below_zero,
                samples_below_margin_m=below_margin)


def audit_one(code: str, run: Path, reference_root: Path):
    metadata = json.loads((run / "result.json").read_text())
    session = run / "studio_sessions" / metadata["session_id"]
    decision = json.loads((session / "recon/decision.json").read_text())
    execution = json.loads((session / "execution/execution_result.json").read_text())
    # Frozen replays have an independent clock. Their archived observation
    # timestamps cannot delimit the execution in the current world.
    if metadata.get("frozen_source") and not execution.get("dispatch_ns"):
        raise ValueError("Frozen replay requires a recorded dispatch timestamp")
    boundary_s = (execution["dispatch_ns"] * 1e-9 if execution.get("dispatch_ns")
                  else float(decision["history"][-1]["stamp_s"]) + 1.0)
    poses = read_pose_rows(run / "world/poses.csv", boundary_s)
    if execution.get("terminal_ns"):
        poses = poses[poses[:, 0] <= execution["terminal_ns"] * 1e-9]
        if len(poses) < 2:
            raise ValueError("No execution poses in action interval")
    stems, stem_radii, names = stems_from_world(run / "world/track.world")
    nav_cfg = reference_root / "sim_base/install/geozigzag_gazebo/share/geozigzag_gazebo/config/nav2/phase3c_nav2.yaml"
    if (run / "navigation/phase3c_nav2.yaml").exists():
        nav_cfg = run / "navigation/phase3c_nav2.yaml"
    import yaml
    config = yaml.safe_load(nav_cfg.read_text())
    raw_xy = config["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    import ast
    nav = shapely.Polygon(ast.literal_eval(raw_xy))
    model = json.loads((Path(__file__).with_name("jabali_collision.json")).read_text())
    envelopes = {"historical_disk_r0.30": None,
                 "historical_nav2_polygon": np.asarray(nav.exterior.coords)[:-1],
                 "urdf_collision_hull": np.asarray(model["xy"])}
    metrics = {key: footprint_stats(poses, stems, stem_radii, xy) for key, xy in envelopes.items()}
    for value in metrics.values():
        value["limiting_plant"] = names[value.pop("limiting_plant_index")]
        value["margin_m"] = MARGIN_M
        value["margin_basis"] = "one 0.05 m Nav2 grid cell; diagnostic threshold, not a physical safety certification"
        value["margin_shortfall"] = value["min_gap_m"] < MARGIN_M
    c = contacts(run / "world/contacts.csv", names)
    last_stamp = poses[-1, 0]
    return dict(scenario=code, run=run.name, source_status=metadata.get("status"),
                nav2_status=execution.get("status"), nav2_completed=execution.get("completed_goals"),
                nav2_total=execution.get("nav2_goal_count"), execution_window_start_s=boundary_s,
                pose_samples=len(poses), max_pose_gap_ms=float(np.diff(poses[:, 0]).max()*1000),
                pose_window_end_s=last_stamp, contacts=c, footprints=metrics)


def run_campaign(archive: Path):
    return [audit_one(code, archive / "e2e" / run, archive) for code, run in SCENARIOS.items()]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    records = run_campaign(args.archive)
    output = json.dumps(records, indent=2, allow_nan=False) + "\n"
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(output)
    else:
        print(output, end="")
