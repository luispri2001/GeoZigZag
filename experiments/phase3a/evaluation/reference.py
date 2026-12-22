"""Private reference for regular straight rows. Never import from the blind path."""
from collections.abc import Mapping
import json
import math
from pathlib import Path
import sys
import numpy as np
from geozigzag.phase2_field_planner import plan_mission_from_geometry
from .swept import validate


def _walls_from_rows(rows):
    walls = []
    for row in rows:
        start_obj = row.get("start") or row.get("theoretical_start")
        end_obj = row.get("end") or row.get("theoretical_end")
        if start_obj is None or end_obj is None:
            raise ValueError("Ground-truth row is missing start/end field_m coordinates")
        p0 = [float(v) for v in start_obj["field_m"][:2]]
        p1 = [float(v) for v in end_obj["field_m"][:2]]
        x0, x1 = sorted((p0[0], p1[0]))
        if x0 >= x1 and row.get("theoretical_start") and row.get("theoretical_end"):
            x0, x1 = sorted((
                float(row["theoretical_start"]["field_m"][0]),
                float(row["theoretical_end"]["field_m"][0]),
            ))
        if x0 >= x1:
            raise ValueError("Row has zero longitudinal extent")
        if "field_offset_m" in row and row["field_offset_m"] is not None:
            y = float(row["field_offset_m"])
        else:
            if abs(p1[1] - p0[1]) > 1e-4:
                raise ValueError("This reference requires straight rows")
            y = 0.5 * (p0[1] + p1[1])
        walls.append(dict(
            offset_m=-y,
            s_interval_m=[x0, x1],
            endpoints_xy_odom_m=[[x0, y], [x1, y]],
        ))
    return walls


def _walls_from_plants(plants):
    walls = []
    for rid in sorted({p["row_id"] for p in plants}):
        pts = sorted([float(p["field_xy_m"][0]), float(p["field_xy_m"][1])]
                     for p in plants if p["row_id"] == rid)
        if len(pts) < 2 or any(abs(y - pts[0][1]) > 1e-8 for x, y in pts):
            raise ValueError("This reference requires straight rows")
        walls.append(dict(
            offset_m=-pts[0][1],
            s_interval_m=[pts[0][0], pts[-1][0]],
            endpoints_xy_odom_m=[pts[0], pts[-1]],
        ))
    return walls


def geometry(truth):
    is_truth_dict = isinstance(truth, Mapping)
    if is_truth_dict and "rows" in truth and truth["rows"] is not None:
        walls = _walls_from_rows(truth["rows"])
    elif is_truth_dict:
        walls = _walls_from_plants(truth["plants"])
    else:
        walls = _walls_from_plants(truth)

    walls.sort(key=lambda w: w["offset_m"])
    if len(walls) < 2:
        if is_truth_dict:
            return dict(
                status="IRREGULAR_UNIFORM_PLANNER_ABSTAINED",
                reason="Fewer than two crop rows cannot define a uniform inter-row aisle",
                evaluation_frame="field_local",
                sweep=None,
                row_count=len(walls),
                lane_count=max(0, len(walls) - 1),
                walls=walls,
            )
        raise ValueError("Reference requires at least two crop rows")

    gaps = np.diff([w["offset_m"] for w in walls])
    if any(g <= 0 for g in gaps):
        raise ValueError("Row offsets must be strictly distinct")
    if not np.allclose(gaps, gaps[0], atol=1e-4):
        return dict(
            status="IRREGULAR_UNIFORM_PLANNER_ABSTAINED",
            reason=(
                "Reference uniform-spacing planner abstained on irregular row spacings: "
                f"{[round(float(g), 4) for g in gaps]} m"
            ),
            evaluation_frame="field_local",
            sweep=None,
            row_count=len(walls),
            lane_count=len(walls) - 1,
            walls=walls,
            spacings_m=[float(g) for g in gaps],
        )

    lo = max(w["s_interval_m"][0] for w in walls)
    hi = min(w["s_interval_m"][1] for w in walls)
    if lo >= hi:
        raise ValueError("No common support")
    spacing = float(np.mean(gaps))
    return dict(
        walls=walls,
        row_direction_deg=90.,
        row_spacing_m=spacing,
        common_longitudinal_extent_m=[float(lo), float(hi)],
        lane_count=len(walls) - 1,
        row_anchor_xy_odom_m=[float((lo + hi) / 2), float(-walls[0]["offset_m"] - float(gaps[0]) / 2)],
        endpoints_all_observed=True,
        coordinate_frame="odom",
    )


def evaluate(truth, bounds, config):
    plants = truth["plants"]
    if any(p["canopy_collision"] for p in plants):
        raise ValueError("Stem-only evaluation cannot certify physical canopy meshes")
    geom = geometry(truth)
    if geom.get("status") == "IRREGULAR_UNIFORM_PLANNER_ABSTAINED":
        result = dict(geom)
        result["planner_request"] = {"vertices_xy": bounds}
        return result
    plan = plan_mission_from_geometry(geom, config=config, field_boundary_xy=bounds)
    plan["evaluation_frame"] = "field_local"
    if plan["status"] != "PLANNED":
        return plan
    mission = plan["mission_candidate"]
    poses = [(w["x_m"], w["y_m"], w["yaw_rad"]) for w in mission["waypoints"]]
    obstacles = [(p["plant_id"], *p["field_xy_m"], p["stem_collision"]["radius_m"]) for p in plants]
    # Circumscribed polygon contains the Phase 2 0.25 m footprint disc.
    hull = [(.25 * math.cos(a) / math.cos(math.pi / 32), .25 * math.sin(a) / math.cos(math.pi / 32))
            for a in np.arange(32) * math.tau / 32]
    plan["sweep"] = validate(poses, hull, bounds, obstacles, config["planner"]["clearance_m"] - .25)
    plan["sweep"]["scope"] = "reference only, excludes approach and tracking uncertainty"
    return plan


if __name__ == "__main__":
    gt, polygon, output = map(Path, sys.argv[1:])
    config = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text())
    plan = evaluate(json.loads(gt.read_text()), json.loads(polygon.read_text()), config)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as f:
        json.dump(plan, f, allow_nan=False, indent=2)
    print(plan["status"], plan.get("reason"), str(plan.get("sweep"))[:240])
