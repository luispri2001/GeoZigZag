"""Post-hoc only. Register encoder odom by known spawn, never fitted alignment."""

import json
from pathlib import Path
import sys
import math
import matplotlib.pyplot as plt
import numpy as np
from shapely.geometry import LineString, box
from shapely.ops import unary_union


def score(root, name, ax):
    truth = json.loads((root / name / "world/ground_truth.json").read_text())
    windows = json.loads((root / (name + ".windows.json")).read_text())
    windows.append(json.loads((root / name / "reference.json").read_text()))
    cfg = truth["parameters"]
    spawn = cfg["robot_pose"]
    assert spawn["yaw_deg"] == 0 and cfg["rows"]["count"] == 3
    x0, y0 = spawn["x_m"], spawn["y_m"]
    half = cfg["rows"]["length_m"] / 2
    ys = [row["start"]["field_m"][1] for row in truth["rows"]]
    widths = cfg["rows"]["thickness_m"] / 2
    centers = [(a + b) / 2 for a, b in zip(ys, ys[1:])]
    labels = {
        section["row"]: section["field_x_m"] for section in truth["missing_sections"]
    }
    walls = []
    for i, y in enumerate(ys, 1):
        spans = (
            [(-half, half)]
            if i not in labels
            else [(-half, labels[i][0]), (labels[i][1], half)]
        )
        for lo, hi in spans:
            walls.append(box(lo, y - widths, hi, y + widths))
            ax.fill(*walls[-1].exterior.xy, color="#387650")

    scores = []
    for w in windows:
        g = w["geometry"].get("geometry_model")
        m = (w.get("planner") or {}).get("mission_candidate")
        result = dict(
            budget=w["budget"], frames=w["n_images"], status=w["geometry"]["status"]
        )
        scores.append(result)
        if not g:
            continue
        angle = 90 - g["row_direction_deg"]
        x, y = g["row_anchor_xy_odom_m"]
        phase = y + y0 - (x + x0) * math.tan(math.radians(angle)) - centers[-1]
        result.update(
            angle_error_deg=angle,
            spacing_error_m=g["row_spacing_m"] - cfg["rows"]["spacing_m"],
            first_lane_error_at_center_m=phase,
        )
        if not m:
            continue
        route = LineString([(p["x_m"] + x0, p["y_m"] + y0) for p in m["waypoints"]])
        rows = unary_union(
            [
                LineString([(x + x0, y + y0) for x, y in line])
                for line in m["row_paths_odom_m"]
            ]
        )
        # Sample only the target lane axes within the crop region.
        samples = [(x, y) for y in centers for x in np.linspace(-half, half, 201)]
        from shapely.geometry import Point

        errors = [rows.distance(Point(pt)) for pt in samples]
        result.update(
            min_crop_distance_m=route.distance(unary_union(walls)),
            clearance_pass=route.distance(unary_union(walls)) >= 0.30,
            max_target_to_row_m=max(errors),
            axis_fraction_within_20cm=sum(e <= 0.20 for e in errors) / len(errors),
            waypoints=len(m["waypoints"]),
        )
        if w["budget"] in (2, None):
            ax.plot(
                *route.xy,
                label="Full" if w["budget"] is None else "2 m",
                linestyle="-" if w["budget"] is None else "--"
            )
    ax.set(title=name, xlabel="Field x (m)", ylabel="Field y (m)", aspect="equal")
    ax.legend(loc="upper right")
    return scores


if __name__ == "__main__":
    root = Path(sys.argv[1])
    fig, axes = plt.subplots(2, 1, figsize=(10, 6), layout="constrained")
    results = {
        name: score(root, name, ax) for name, ax in zip(["nominal", "holdout"], axes)
    }
    (root / "scores.json").write_text(json.dumps(results, indent=2))
    fig.savefig(root / "missions.png", dpi=160)
