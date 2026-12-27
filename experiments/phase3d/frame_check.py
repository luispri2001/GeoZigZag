"""Offline cross-check of the two sensor cloud representations and endpoint gate."""

import argparse
import json
from pathlib import Path

import numpy as np

from experiments.phase3b.active_fit import _validate
from geozigzag.longitudinal import assess


def check(run):
    (recon,) = run.glob("studio_sessions/*/recon")
    decision = json.loads((recon / "decision.json").read_text())
    fit = decision["final_fit"]
    views = []
    error = 0.
    for file in sorted(recon.glob("view_*.npz")):
        with np.load(file) as data:
            if (str(data["local_frame"]) != "current_base_link_FLU_ground_relative"
                    or str(data["points_frame"]) != "first_observation_base_link_FLU_ground_relative"):
                raise ValueError(f"Unknown archive frame in {file}")
            pose = data["pose"]
            points = data["points"].astype(float)
            xy, z, _, _ = _validate([dict(points=data["local"], pose=pose, stamp_s=data["stamp_s"])])[0]
            error = max(error, float(abs(np.column_stack((xy, z)) - points).max()))
            views.append(dict(pose=pose, points=points))
    if not views or len(views) != decision["observations"] or error > 1e-5:
        raise ValueError(f"Missing views or frame mismatch in {run}")
    baseline = assess(fit, views)
    for angle, translation in ((0., [-11., 0.]), (1.37, [7., -13.]), (-2.87, [-31., 29.])):
        c, s = np.cos(angle), np.sin(angle)
        rot = np.array([[c, -s], [s, c]])
        theta = fit["angle_rad"] + angle
        du, dv = np.array([[np.cos(theta), np.sin(theta)], [-np.sin(theta), np.cos(theta)]]) @ translation
        updated = dict(fit, angle_rad=theta, spans_m=(np.array(fit["spans_m"]) + du).tolist(),
                       offsets_m=(np.array(fit["offsets_m"]) + dv).tolist())
        moved = []
        for v in views:
            cloud = v["points"].copy()
            cloud[:, :2] = cloud[:, :2] @ rot.T + translation
            moved.append(dict(points=cloud, pose=[*(rot @ v["pose"][:2] + translation), v["pose"][2] + angle]))
        result = assess(updated, moved)
        for key in baseline:
            if isinstance(baseline[key], float):
                if not np.isclose(result[key], baseline[key], atol=1e-9, rtol=0):
                    raise ValueError(f"{run}: changed {key}")
            elif baseline[key] != result[key]:
                raise ValueError(f"{run}: changed {key}")
    return dict(run=run.name, views=len(views), max_abs_xyz_m=error, transforms=3, endpoint=baseline)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    print(json.dumps([check(run) for run in args.runs], indent=2, allow_nan=False))
