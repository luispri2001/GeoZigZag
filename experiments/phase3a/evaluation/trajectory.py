"""Score a staged Phase 3A simulation trajectory against frozen A/B references.

Gazebo poses and plant centers are read only from the simulator evaluator output.
Controller estimates are read from their own CSV and are never used to define GT.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def wrap(angle):
    return (np.asarray(angle) + math.pi) % (2 * math.pi) - math.pi


def field_transform(points, heading_deg=17.0):
    """Convert simulator ENU coordinates into nominal field-local coordinates."""
    p = np.asarray(points, dtype=float)
    c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    return p @ np.array([[c, -s], [s, c]])


def pose_field(x, y, yaw, heading_deg=17.0):
    xy = field_transform(np.column_stack((x, y)), heading_deg)
    return np.column_stack((xy, wrap(np.asarray(yaw) - math.radians(heading_deg))))


def route_errors(actual, route):
    """Closest ordered route-segment distance and heading, robust to sparse samples."""
    actual, route = np.asarray(actual, float), np.asarray(route, float)
    if actual.ndim != 2 or actual.shape[1] < 3 or len(actual) == 0:
        raise ValueError("actual must be a non-empty Nx3 pose array")
    if route.ndim != 2 or route.shape[1] < 3 or len(route) < 2:
        raise ValueError("route must contain at least two Nx3 poses")
    starts, delta = route[:-1, :2], np.diff(route[:, :2], axis=0)
    lengths2 = np.sum(delta * delta, axis=1)
    keep = lengths2 > 1e-10
    starts, delta, lengths2 = starts[keep], delta[keep], lengths2[keep]
    if len(starts) == 0:
        raise ValueError("route has no translational segment")
    unit = delta / np.sqrt(lengths2)[:, None]
    # Resolve ties in sequence order. This matters at corners and overlapping turns.
    along = np.empty(len(actual))
    lateral = np.empty(len(actual))
    heading_error = np.empty(len(actual))
    nearest = np.empty(len(actual), dtype=int)
    for i, pose in enumerate(actual):
        rel = pose[:2] - starts
        t = np.clip(np.sum(rel * delta, axis=1) / lengths2, 0.0, 1.0)
        projected = starts + t[:, None] * delta
        dist2 = np.sum((pose[:2] - projected) ** 2, axis=1)
        j = int(np.argmin(dist2))
        nearest[i] = j
        along[i] = t[j] * math.sqrt(lengths2[j])
        lateral[i] = unit[j, 0] * (pose[1] - projected[j, 1]) - unit[j, 1] * (pose[0] - projected[j, 0])
        heading_error[i] = float(wrap(pose[2] - math.atan2(unit[j, 1], unit[j, 0])))
    return dict(lateral_m=lateral, heading_rad=heading_error, segment_index=nearest)


def summarize(actual, errors, start_ns=None, end_ns=None):
    lat, hdg = errors["lateral_m"], errors["heading_rad"]
    distance = float(np.sum(np.linalg.norm(np.diff(actual[:, :2], axis=0), axis=1))) if len(actual) > 1 else 0.0
    dt = None if start_ns is None or end_ns is None else max(0.0, (end_ns-start_ns)*1e-9)
    return dict(samples=int(len(actual)), path_length_m=distance,
                lateral_rmse_m=float(np.sqrt(np.mean(lat*lat))),
                lateral_max_abs_m=float(np.max(np.abs(lat))),
                heading_rmse_deg=float(np.degrees(np.sqrt(np.mean(hdg*hdg)))),
                heading_max_abs_deg=float(np.degrees(np.max(np.abs(hdg)))),
                duration_s=dt,
                turns=int(np.count_nonzero(np.diff(errors["segment_index"]) > 0)))


def read_csv(path):
    with Path(path).open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"empty CSV: {path}")
    return rows


def score(run, runs_root, output, heading_deg=17.0, robot_radius_m=0.30):
    run, runs_root, output = map(Path, (run, runs_root, output))
    comparison = json.loads((runs_root/"score01/comparison.json").read_text())
    a_data = json.loads((runs_root/"A01.json").read_text())["mission_candidate"]
    a = np.array([[w["x_m"], w["y_m"], w["yaw_rad"]] for w in a_data["waypoints"]], float)
    b = np.asarray(comparison["poses"], float)

    events = [json.loads(s) for s in (run/"events.jsonl").read_text().splitlines() if s.strip()]
    starts = [e for e in events if e["event"] == "mission_start"]
    ends = [e for e in events if e["event"] in ("mission_complete", "mission_failed", "stop_unverified")]
    if len(starts) != 1 or not ends:
        raise ValueError("expected one mission_start and a terminal mission event")
    t0, t1 = starts[0]["sim_stamp_ns"], ends[-1]["sim_stamp_ns"]
    poses = read_csv(run/"world/poses.csv")
    truth_all = np.array([[float(r["stamp_ns"]), float(r["bx"]), float(r["by"]),
                           math.atan2(2*(float(r["bqw"])*float(r["bqz"])+float(r["bqx"])*float(r["bqy"])),
                                      1-2*(float(r["bqy"])**2+float(r["bqz"])**2))]
                          for r in poses])
    sel = (truth_all[:, 0] >= t0) & (truth_all[:, 0] <= t1)
    truth = pose_field(truth_all[sel, 1], truth_all[sel, 2], truth_all[sel, 3], heading_deg)
    times = truth_all[sel, 0].astype(np.int64)
    if len(truth) < 2:
        raise ValueError("fewer than two ground-truth samples during mission")

    # The estimate frame starts at the first B pose with its planned yaw. No GT values enter this transform.
    est_rows = read_csv(run/"estimate.csv")
    est_t = np.array([int(r["stamp_ns"]) for r in est_rows])
    est_xy = np.array([[float(r["x"]), float(r["y"])] for r in est_rows])
    est_yaw = np.array([float(r["yaw"]) for r in est_rows])
    good = (est_t >= t0) & (est_t <= t1)
    c, s = math.cos(b[0, 2]), math.sin(b[0, 2])
    est_abs = np.column_stack((b[0, 0] + c*est_xy[:,0]-s*est_xy[:,1],
                               b[0, 1] + s*est_xy[:,0]+c*est_xy[:,1],
                               wrap(est_yaw+b[0,2])))
    estimate = est_abs[good]
    estimate_t = est_t[good]
    if len(estimate) < 2:
        raise ValueError("fewer than two estimate samples during mission")

    errors = route_errors(truth, b)
    est_errors = route_errors(estimate, b)
    status = ends[-1]["event"]
    gt = json.loads((run/"world/ground_truth.json").read_text())
    plants = np.array([p["field_xy_m"] for p in gt["plants"]], float)
    # Clearance is center-to-stem surface minus a conservative circular robot envelope.
    nearest_stem_center = np.min(np.linalg.norm(truth[:,None,:2]-plants[None,:,:], axis=2),axis=1)
    radii = np.array([p["stem_collision"]["radius_m"] for p in gt["plants"]])
    nearest_stem_surface = np.min(np.linalg.norm(truth[:,None,:2]-plants[None,:,:],axis=2)-radii[None,:],axis=1)
    clearance = nearest_stem_surface-robot_radius_m
    contacts = read_csv(run/"world/contacts.csv")
    crop_records = [r for r in contacts if r.get("plant", "") or r.get("model", "").startswith("plant_")]
    result = dict(evidence="simulated", run=run.name, mission_status=status,
                  completed=status=="mission_complete", mission_start_ns=t0, mission_end_ns=t1,
                  ground_truth=summarize(truth, errors, t0, t1),
                  sensor_estimate=summarize(estimate, est_errors, int(estimate_t[0]), int(estimate_t[-1])),
                  references=dict(A_waypoints=int(len(a)), B_waypoints=int(len(b)),
                                  A_B_reference_lanes=comparison["lanes"],
                                  B_minimum_planned_clearance_m=comparison["sweep"]["minimum_clearance_m"]),
                  plant_clearance=dict(minimum_center_to_stem_surface_m=float(np.min(nearest_stem_surface)),
                                       robot_envelope_radius_m=robot_radius_m,
                                       minimum_after_robot_envelope_m=float(np.min(clearance)),
                                       below_envelope_samples=int(np.count_nonzero(clearance<0))),
                  contact_records=int(len(crop_records)),
                  limitations=["Mission entry staging and its approach are outside this score.",
                                "The circular robot envelope is a declared screening radius, not a full body collision model."])
    output.mkdir(parents=True, exist_ok=True)
    (output/"trajectory_metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    plot(output/"trajectory.png", a, b, truth, estimate, errors, plants)
    return result


def plot(path, a, b, truth, estimate, errors, plants):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, err_ax) = plt.subplots(1,2,figsize=(12,5),gridspec_kw={"width_ratios":[1.25,1]})
    ax.scatter(plants[:,0], plants[:,1], s=10, marker="|", color="#4b7f35", label="simulated plants")
    ax.plot(a[:,0],a[:,1],"--",color="#6b7280",lw=1,label="A reference")
    ax.plot(b[:,0],b[:,1],":",color="#2563eb",lw=1.5,label="B blind mission")
    ax.plot(truth[:,0],truth[:,1],color="#dc2626",lw=2,label="C Gazebo ground truth")
    if len(estimate): ax.plot(estimate[:,0],estimate[:,1],color="#f59e0b",lw=1,label="GNSS/IMU estimate")
    ax.set_aspect("equal",adjustable="datalim"); ax.set_xlabel("Field x (m)"); ax.set_ylabel("Field y (m)")
    ax.legend(fontsize=8); ax.grid(alpha=.25)
    err_ax.plot(errors["lateral_m"],color="#dc2626",label="ground truth")
    err_ax.axhline(.03,color="#111827",ls="--",lw=1,label="3 cm controller bound")
    err_ax.axhline(-.03,color="#111827",ls="--",lw=1)
    err_ax.set_xlabel("Ground-truth sample index"); err_ax.set_ylabel("Signed lateral error (m)")
    err_ax.grid(alpha=.25); err_ax.legend(fontsize=8)
    fig.suptitle("Phase 3A staged simulation trajectory")
    fig.tight_layout(); fig.savefig(path,dpi=160); plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path); p.add_argument("runs_root",type=Path); p.add_argument("output",type=Path)
    p.add_argument("--heading-deg",type=float,default=17.0); p.add_argument("--robot-radius-m",type=float,default=.30)
    args=p.parse_args(); print(json.dumps(score(args.run,args.runs_root,args.output,args.heading_deg,args.robot_radius_m),indent=2))


if __name__ == "__main__":
    main()
