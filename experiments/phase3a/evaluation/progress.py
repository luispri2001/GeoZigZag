"""Offline aisle-specific progress and drive error from actual waypoint intervals."""
import json
from pathlib import Path

import numpy as np

from .trajectory import pose_field, read_numeric_csv, wrap


def aisle_metrics(waypoints, route, events, times, actual, crop_span):
    """Report longitudinal extent per commanded aisle, including unvisited aisles.

    This measures traversal along the field axis. Tracking error and contact
    evidence must be interpreted separately. A stopped robot gets no credit
    for the other aisles even if its first traversal covered the full field.
    """
    route = np.asarray(route, float)
    lo, hi = crop_span
    if hi <= lo or len(route) != len(waypoints):
        raise ValueError("Invalid crop span or mission alignment")
    groups, windows = [], {}
    for i, w in enumerate(waypoints):
        if w["phase"] != "row":
            continue
        if not i or waypoints[i-1]["phase"] != "row":
            groups.append([])
        if w["action"] == "drive" and i:
            groups[-1].append(i)
    active = None
    for event in events:
        if event["event"] == "waypoint_started":
            active = (event["waypoint_sequence"], event["sim_stamp_ns"])
        elif active and event["event"] in ("waypoint_reached", "mission_failed",
                                           "mission_complete", "stop_unverified", "stop_requested"):
            windows[active[0]] = (active[1], event["sim_stamp_ns"])
            active = None
    fractions, lateral, heading = [], [], []
    for group in groups:
        x = []
        for i in group:
            if i not in windows:
                continue
            start, end = windows[i]
            p = actual[np.searchsorted(times,start):np.searchsorted(times,end,side="right")]
            if not len(p):
                continue
            x.extend([p[:,0].min(), p[:,0].max()])
            d = route[i,:2] - route[i-1,:2]
            theta = np.arctan2(d[1], d[0])
            errors = p[:,:2] - route[i-1,:2]
            lateral.extend(errors[:,1]*np.cos(theta) - errors[:,0]*np.sin(theta))
            heading.extend(np.degrees(wrap(p[:,2]-theta)))
        fractions.append(float(max(0., min(hi,max(x))-max(lo,min(x)))/(hi-lo)) if x else 0.)
    def rms(values):
        return float(np.sqrt(np.mean(np.square(values)))) if values else None
    return dict(fractions=fractions, mean=float(np.mean(fractions)) if fractions else None,
                drive_lateral_rmse_m=rms(lateral), drive_heading_rmse_deg=rms(heading),
                samples=len(lateral))


def audit(run: Path, comparison: Path):
    def read(name):
        return json.loads((run/name).read_text())
    gt = read("world/ground_truth.json")
    rows, health = read_numeric_csv(run/"world/poses.csv", ("stamp_ns","bx","by","bqx","bqy","bqz","bqw"))
    t = np.array([r["stamp_ns_int"] for r in rows])
    if len(t) == 0 or np.any(np.diff(t) < 0):
        raise ValueError("Missing or regressing physics trace")
    x,y,a,b,c,d = np.asarray([[r[k] for k in ("bx","by","bqx","bqy","bqz","bqw")] for r in rows]).T
    poses = pose_field(x,y,np.arctan2(2*(d*c+a*b), 1-2*(b*b+c*c)),gt["field"]["heading_deg"])
    plants = [p["field_xy_m"][0] for p in gt["plants"]]
    events = [json.loads(line) for line in (run/"events.jsonl").read_text().splitlines() if line.strip()]
    result = aisle_metrics(read("mission.json")["waypoints"],json.loads(comparison.read_text())["poses"],
                           events,t,poses,(min(plants),max(plants)))
    return dict(**result, physics_health=health, terminal=events[-1]["event"],
                settled_stop_verified=events[-1].get("settled_stop_verified",False))
