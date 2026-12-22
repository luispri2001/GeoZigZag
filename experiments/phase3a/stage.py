"""Simulation-specific adapter. Do not write to the offline planner candidate."""
import hashlib
import json
import math
from pathlib import Path
from .feedback import registration


def make_staged(root, path, score, pre):
    if pre["status"] != "PASS" or not pre["gates"] or not all(pre["gates"].values()):
        raise ValueError("No current disarmed preflight")
    read = lambda p: json.loads(p.read_text())
    review = read(score/"comparison.json")
    candidate = read(root/"replay03/candidate_imu.json")
    mission = candidate["planner"]["mission_candidate"]
    if not (review["scenario_only_pass"] and review["full_crop_span"] and review["kinematic"]
            and review["sweep"]["accepted"] and review["sweep"]["minimum_clearance_m"]>.063
            and mission["row_count"]==2 and mission["minimum_wall_clearance_m"]>=.30
            and candidate["planner"]["status"]=="PLANNED" and not mission["execution_authorized"]):
        raise ValueError("Missing simulator safety evidence")
    if any(r["item"] not in {"headland_m","row_endpoints"} for r in mission["manual_confirmation_required"]):
        raise ValueError("Additional unresolved operator decision")
    fixes = read(root/"fixes01/corner_fixes.json")
    if hashlib.sha256((root/"fixes01/corner_fixes.json").read_bytes()).hexdigest()!=read(root/"replay03/manifest.json")["boundary_sha256"]:
        raise ValueError("Measured boundary evidence changed")
    first = mission["waypoints"][0]
    entry = registration(fixes, first)
    a = first["yaw_rad"]
    c,s = math.cos(a),math.sin(a)
    out = []
    if len(mission["waypoints"])!=len(review["poses"]):
        raise ValueError("Wrong number of reviewed waypoints")
    for w,q in zip(mission["waypoints"],review["poses"]):
        h = review["yaw"]
        x,y = w["x_m"],w["y_m"]
        check = [review["station"][0]+x*math.cos(h)-y*math.sin(h),
                 review["station"][1]+x*math.sin(h)+y*math.cos(h),w["yaw_rad"]+h]
        if math.dist(check,q)>1e-8:
            raise ValueError("Waypoint differs from reviewed pose")
        dx,dy = x-first["x_m"], y-first["y_m"]
        out.append(dict(sequence=len(out),x_m=c*dx+s*dy,y_m=-s*dx+c*dy,
                        yaw_rad=math.remainder(w["yaw_rad"]-a,math.tau),
                        action=w["action"] if out else "rotate",phase=w["phase"]))
    limits = read(Path("configs/phase2_nominal_mvp.json"))["execution"]["controller"]
    staged = dict(status="provisional_simulation_only",frame_id="odom",row_count=mission["row_count"],
                  route_length_m=mission["route_length_m"],waypoints=out,
                  units=dict(position="m",yaw="rad"),rotation_anchor_policy=limits["rotation_anchor_policy"],
                  execution_limits=limits,entry_gate=dict(open_headland_verified=True,
                  reference_pose_odom=dict(x_m=0.,y_m=0.,yaw_rad=0.),
                  position_tolerance_m=.03,yaw_tolerance_rad=.03))
    for name,obj in [("registration",entry),("mission",staged)]:
        with (path/(name+".json")).open("x") as f:
            json.dump(obj,f,allow_nan=False,indent=2)
    return hashlib.sha256((path/"mission.json").read_bytes()).hexdigest()
