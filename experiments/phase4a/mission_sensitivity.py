"""Offline geometry sensitivity using the original coverage planner.

Archived reconstructions are planner inputs. Scene truth is used only after
planning to score the resulting paths. All distances are horizontal metres.
"""
import argparse
import csv
import json
import hashlib
import math
from pathlib import Path
import time

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon

from geozigzag.auto_recon import _compute_field_polygon_wgs84
from geozigzag.geometry import ll_to_xy
from geozigzag.robot import RobotProfile
from geozigzag.robot_coverage import generate_robot_coverage
from experiments.phase3c.eval_phase3c import _world_spherical_origin

FACTORS = {
    "orientation_deg": (-3., -1., 1., 3.),
    "lateral_m": (-.15, -.05, .05, .15),
    "pitch_m": (-.15, -.05, .05, .15),
    "length_m": (-1.5, -.5, .5, 1.5),
    "endpoint_shift_m": (-1.5, -.5, .5, 1.5),
    "headland_m": (-.5, -.25, .25, .5),
}


def planner_input(geometry, options, factor="baseline", delta=0.):
    """Build planner geometry without consulting scene truth."""
    anchor = geometry["geographic_anchor"]["origin_wgs84"]
    psi = float(geometry["row_psi_enu_rad"])
    start, end = float(geometry["s_start_m"]), float(geometry["s_end_m"])
    offsets = np.array(geometry["row_offsets_m"], dtype=float)
    headland = float(options["headland_m"])
    if factor == "orientation_deg":
        psi += math.radians(delta)
    elif factor == "lateral_m":
        offsets += delta
    elif factor == "pitch_m":
        offsets += (np.arange(len(offsets)) - (len(offsets)-1)/2) * delta
    elif factor == "length_m":
        end += delta
    elif factor == "endpoint_shift_m":
        start += delta
        end += delta
    elif factor == "headland_m":
        headland += delta
    elif factor != "baseline":
        raise ValueError(factor)
    clearance = float(options["clearance_m"])
    exit_margin = float(options["row_exit_margin_m"])
    from geozigzag.auto_recon import row_sq_to_wgs84
    def point(s, q):
        return row_sq_to_wgs84(s, q, anchor, psi)
    polygon = _compute_field_polygon_wgs84(anchor, psi, start, end, offsets.tolist(),
        headland_m=headland, clearance_m=clearance, row_exit_margin_m=exit_margin)
    walls = [[point(start, q), point(end, q)] for q in offsets]
    lanes = [point((start+end)/2, (a+b)/2) for a,b in zip(offsets, offsets[1:])]
    # The archived disabled aisles are respected.
    enabled = [a["aisle_index"] for a in geometry["aisles"] if a["enabled"]]
    return dict(vertices=polygon, row_spacing_m=float(np.median(np.diff(offsets))),
        point_spacing_m=float(options["point_spacing_m"]),
        row_direction_deg=(90-math.degrees(psi)) % 360,
        start_corner=options["start_corner"],
        robot=RobotProfile(kind=options["robot_kind"], clearance_m=clearance,
                           headland_m=headland),
        crop_walls=walls, lane_anchors=[lanes[i] for i in enabled])


def score(plan, scene, truth, origin):
    """Evaluate planned centerlines against fixed scene geometry, using a disk.

    Coverage is the fraction of nominal true aisle length within 0.15 m of a
    row-phase path. Stem intersections use a 0.30 m disk and finite radii.
    """
    def xy(ll):
        return np.array([ll_to_xy(*p, *origin) for p in ll])
    waypoints = plan["waypoints"]
    coords = xy([[w["latitude"], w["longitude"]] for w in waypoints])
    route = LineString(coords)
    row_segments = [LineString(coords[i:i+2]) for i in range(len(coords)-1)
                    if waypoints[i]["phase"] == waypoints[i+1]["phase"] == "row"
                    and np.linalg.norm(coords[i+1]-coords[i]) > 1e-8]
    rows = shapely.union_all(row_segments)
    heading = math.radians(scene["heading_deg"])
    u = np.array([math.cos(heading), math.sin(heading)])
    v = np.array([-u[1], u[0]])
    half = scene["length_m"]/2
    offsets = scene["offsets_m"]
    true_lanes = [LineString([-half*u + (a+b)/2*v, half*u + (a+b)/2*v])
                  for a,b in zip(offsets, offsets[1:])]
    fractions = [line.intersection(rows.buffer(.15)).length / line.length for line in true_lanes]
    lane_mid = [Point((np.asarray(line.coords[0])+np.asarray(line.coords[1]))/2) for line in true_lanes]
    center_error = float(np.mean([p.distance(rows) for p in lane_mid]))
    stems = shapely.points([p["east_m"] for p in truth["plants"]],
                           [p["north_m"] for p in truth["plants"]])
    gaps = shapely.distance(stems, route) - np.array([p["radius_m"] for p in truth["plants"]]) - .30
    boundary = Polygon([x*u+y*v for x,y in scene["boundary"]])
    allowed = boundary.buffer(-.30)
    turns = [LineString(coords[i:i+2]) for i in range(len(coords)-1)
             if "headland" in (waypoints[i]["phase"], waypoints[i+1]["phase"])
             and np.linalg.norm(coords[i+1]-coords[i]) > 1e-8]
    return dict(enabled_aisles=len(plan["row_paths"]), route_m=float(route.length),
        centerline_error_m=center_error, min_stem_gap_m=float(gaps.min()),
        crop_intersections=int(np.sum(gaps < 0)),
        coverage_fraction=float(np.mean(fractions)),
        usable_aisles=int(sum(f >= .9 for f in fractions)),
        headland_violations=int(sum(not allowed.buffer(1e-6).covers(t) for t in turns)))


def evaluate_run(mission_path, scene_dir):
    mission = json.loads(mission_path.read_text())
    scene = json.loads((scene_dir/"scene.json").read_text())
    truth = json.loads((scene_dir/"ground_truth.json").read_text())
    origin = _world_spherical_origin(scene_dir)
    geometry, options = mission["geometry"], mission["planning_options"]
    # Archived start corner is fixed for all perturbations.
    options = dict(options, start_corner=mission["start_corner"])
    result = []
    digest = hashlib.sha256(mission_path.read_bytes()).hexdigest()
    scene_digest = hashlib.sha256((scene_dir/"scene.json").read_bytes()).hexdigest()
    truth_digest = hashlib.sha256((scene_dir/"ground_truth.json").read_bytes()).hexdigest()
    for factor, delta in [("baseline", 0.)] + [(k,d) for k,ds in FACTORS.items() for d in ds]:
        start = time.perf_counter()
        row = dict(run=mission_path.parents[3].name, scenario=scene_dir.name,
                   factor=factor, delta=delta, seed=scene["seed"], mission_sha256=digest,
                   scene_sha256=scene_digest, truth_sha256=truth_digest)
        try:
            plan = generate_robot_coverage(**planner_input(geometry, options, factor, delta))
            row.update(status="planned", **score(plan, scene, truth, origin))
        except (ValueError, RuntimeError) as exc:
            row.update(status="rejected", reason=str(exc))
        row["elapsed_s"] = time.perf_counter()-start
        result.append(row)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    records = []
    # One archived blind reconstruction per distinct scene, prefer full missions.
    selected = {}
    candidates = []
    for p in sorted(args.root.glob("*/e2e/*/studio_sessions/*/mission/mission.json")):
        result = json.loads((p.parents[3]/"result.json").read_text())
        if result.get("operator_edits"):
            continue
        scene = Path(result["scene_dir"])
        if not (scene/"field.world").exists() or not (scene/"ground_truth.json").exists():
            continue
        if not result.get("evaluation", {}).get("gps_generation", {}).get("planned"):
            continue
        candidates.append((result.get("status") != "MISSION_COMPLETE",
                           bool(result.get("frozen_source")), str(p), p, scene))
    for _, _, _, p, scene in sorted(candidates):
        selected.setdefault(scene.name, (p, scene))
    for p, scene in selected.values():
        records.extend(evaluate_run(p, scene))
    keys = list(dict.fromkeys(k for row in records for k in row))
    with args.output.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


if __name__ == "__main__":
    main()
