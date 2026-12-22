"""Simulation-specific adapter. Do not write to the offline planner candidate."""
import hashlib
import json
import math
from pathlib import Path
from .feedback import registration


def make_staged(
    root,
    path,
    score,
    pre,
    *,
    candidate_path: Path | None = None,
    fixes_path: Path | None = None,
    replay_manifest_path: Path | None = None,
):
    if pre["status"] != "PASS" or not pre["gates"] or not all(pre["gates"].values()):
        raise ValueError("No current disarmed preflight")
    read = lambda p: json.loads(p.read_text())
    candidate_path = Path(candidate_path) if candidate_path else Path(root) / "replay03/candidate_imu.json"
    fixes_path = Path(fixes_path) if fixes_path else Path(root) / "fixes01/corner_fixes.json"
    replay_manifest_path = Path(replay_manifest_path) if replay_manifest_path else candidate_path.parent / "manifest.json"
    review = read(Path(score) / "comparison.json")
    candidate = read(candidate_path)
    mission = candidate["planner"]["mission_candidate"]
    if not (review["scenario_only_pass"] and review["full_crop_span"] and review["kinematic"]
            and review["sweep"]["accepted"] and review["sweep"]["minimum_clearance_m"] > .063
            and mission["row_count"] >= 1 and mission["minimum_wall_clearance_m"] >= .30
            and candidate["planner"]["status"] == "PLANNED" and not mission["execution_authorized"]):
        raise ValueError("Missing simulator safety evidence")
    if any(r["item"] not in {"headland_m", "row_endpoints"} for r in mission["manual_confirmation_required"]):
        raise ValueError("Additional unresolved operator decision")
    fixes = read(fixes_path)
    if hashlib.sha256(fixes_path.read_bytes()).hexdigest() != read(replay_manifest_path)["boundary_sha256"]:
        raise ValueError("Measured boundary evidence changed")
    first = mission["waypoints"][0]
    entry = registration(fixes, first)
    a = first["yaw_rad"]
    c, s = math.cos(a), math.sin(a)
    out = []
    if len(mission["waypoints"]) != len(review["poses"]):
        raise ValueError("Wrong number of reviewed waypoints")
    for w, q in zip(mission["waypoints"], review["poses"]):
        h = review["yaw"]
        x, y = w["x_m"], w["y_m"]
        check = [review["station"][0] + x * math.cos(h) - y * math.sin(h),
                 review["station"][1] + x * math.sin(h) + y * math.cos(h), w["yaw_rad"] + h]
        if math.dist(check, q) > 1e-8:
            raise ValueError("Waypoint differs from reviewed pose")
        dx, dy = x - first["x_m"], y - first["y_m"]
        out.append(dict(sequence=len(out), x_m=c * dx + s * dy, y_m=-s * dx + c * dy,
                        yaw_rad=math.remainder(w["yaw_rad"] - a, math.tau),
                        action=w["action"] if out else "rotate", phase=w["phase"]))
    limits = dict(read(Path("configs/phase2_nominal_mvp.json"))["execution"]["controller"])
    path_sim_deadline = max(600.0, float(mission["route_length_m"]) / 0.05 + 180.0)
    limits["path_sim_deadline_s"] = path_sim_deadline
    limits["path_wall_deadline_s"] = max(1200.0, 2.0 * path_sim_deadline)
    staged = dict(status="provisional_simulation_only", frame_id="odom", row_count=mission["row_count"],
                  route_length_m=mission["route_length_m"], waypoints=out,
                  units=dict(position="m", yaw="rad"), rotation_anchor_policy=limits["rotation_anchor_policy"],
                  execution_limits=limits, entry_gate=dict(open_headland_verified=True,
                  reference_pose_odom=dict(x_m=0., y_m=0., yaw_rad=0.),
                  position_tolerance_m=.03, yaw_tolerance_rad=.03))
    for name, obj in [("registration", entry), ("mission", staged)]:
        with (Path(path) / (name + ".json")).open("x") as f:
            json.dump(obj, f, allow_nan=False, indent=2)
    return hashlib.sha256((Path(path) / "mission.json").read_bytes()).hexdigest()
