"""Private reference for regular straight rows. Never import from the blind path."""
import json
import math
from pathlib import Path
import sys
import numpy as np
from geozigzag.phase2_field_planner import plan_mission_from_geometry
from .swept import validate


def geometry(plants):
    walls = []
    for rid in sorted({p["row_id"] for p in plants}):
        pts = sorted(p["field_xy_m"] for p in plants if p["row_id"] == rid)
        if len(pts) < 2 or any(abs(y-pts[0][1]) > 1e-8 for x,y in pts):
            raise ValueError("This reference requires straight rows")
        walls.append(dict(offset_m=-pts[0][1], s_interval_m=[pts[0][0], pts[-1][0]],
                          endpoints_xy_odom_m=[pts[0],pts[-1]]))
    walls.sort(key=lambda w:w["offset_m"])
    gaps = np.diff([w["offset_m"] for w in walls])
    if not len(gaps) or gaps[0] <= 0 or not np.allclose(gaps,gaps[0]):
        raise ValueError("Reference cannot represent irregular spacing as uniform")
    lo = max(w["s_interval_m"][0] for w in walls)
    hi = min(w["s_interval_m"][1] for w in walls)
    if lo >= hi:
        raise ValueError("No common support")
    return dict(walls=walls, row_direction_deg=90., row_spacing_m=float(gaps[0]),
                common_longitudinal_extent_m=[lo,hi], lane_count=len(walls)-1,
                row_anchor_xy_odom_m=[(lo+hi)/2,-walls[0]["offset_m"]-float(gaps[0])/2],
                endpoints_all_observed=True, coordinate_frame="odom")


def evaluate(truth, bounds, config):
    plants = truth["plants"]
    if any(p["canopy_collision"] for p in plants):
        raise ValueError("Stem-only evaluation cannot certify physical canopy meshes")
    plan = plan_mission_from_geometry(geometry(plants), config=config, field_boundary_xy=bounds)
    plan["evaluation_frame"] = "field_local"
    if plan["status"] != "PLANNED":
        return plan
    mission = plan["mission_candidate"]
    poses = [(w["x_m"],w["y_m"],w["yaw_rad"]) for w in mission["waypoints"]]
    obstacles = [(p["plant_id"],*p["field_xy_m"],p["stem_collision"]["radius_m"]) for p in plants]
    # Circumscribed polygon contains the Phase 2 0.25 m footprint disc.
    hull = [(.25*math.cos(a)/math.cos(math.pi/32), .25*math.sin(a)/math.cos(math.pi/32))
            for a in np.arange(32)*math.tau/32]
    plan["sweep"] = validate(poses,hull,bounds,obstacles,config["planner"]["clearance_m"]-.25)
    plan["sweep"]["scope"] = "reference only, excludes approach and tracking uncertainty"
    return plan


if __name__ == "__main__":
    gt, polygon, output = map(Path, sys.argv[1:])
    config = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text())
    plan = evaluate(json.loads(gt.read_text()),json.loads(polygon.read_text()),config)
    with output.open("x") as f:
        json.dump(plan,f,allow_nan=False,indent=2)
    print(plan["status"],plan.get("reason"),str(plan.get("sweep"))[:240])
