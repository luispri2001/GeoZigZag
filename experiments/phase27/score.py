"""Evaluate geometry and planner inputs after both pose-dependent fits."""

from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linear_sum_assignment
from shapely.geometry import LineString, Point, box
from shapely.ops import unary_union

from experiments.phase23_minimum_acquisition.run import (
    CONFIG,
    plan_mission_from_geometry,
)


def supplied(model, policy, cfg):
    spawn = cfg["robot_pose"]
    x0, y0 = spawn["x_m"], spawn["y_m"]
    x_limit, y_limit = cfg["field"]["length_m"] / 2, cfg["field"]["width_m"] / 2
    crop_limit = cfg["rows"]["length_m"] / 2
    boundary = [
        (x - x0, y - y0)
        for x, y in [
            (-x_limit, -y_limit),
            (x_limit, -y_limit),
            (x_limit, y_limit),
            (-x_limit, y_limit),
        ]
    ]
    if policy in ("boundary", "headland_scalar"):
        overrides = (
            {"headland_m": x_limit - crop_limit}
            if policy == "headland_scalar"
            else None
        )
        return plan_mission_from_geometry(
            model, config=CONFIG, field_boundary_xy=boundary, overrides=overrides
        )
    extended = deepcopy(model)
    theta = math.radians(model["row_direction_deg"])
    along = np.array([math.sin(theta), math.cos(theta)])
    normal = np.array([math.cos(theta), -math.sin(theta)])
    if abs(along[0]) < 1e-6:
        return {"status": "ABSTAINED_ENDPOINT_PLANES_PARALLEL"}
    all_spans = []
    for wall in extended["walls"]:
        # Confirmed endpoint planes x=±crop_limit. Lateral locations come from the fit.
        offset = float(wall["offset_m"])
        s = sorted(
            (x - x0 - normal[0] * offset) / along[0] for x in (-crop_limit, crop_limit)
        )
        endpoints = [(u * along + offset * normal).tolist() for u in s]
        wall.update(
            endpoints_xy_odom_m=endpoints,
            s_interval_m=s,
            observed_segments_xy=[endpoints],
            observed_coverage_intervals_m=[s],
        )
        all_spans.append(s)
    lo = max(s[0] for s in all_spans)
    hi = min(s[1] for s in all_spans)
    if lo >= hi:
        return {"status": "ABSTAINED_NO_COMMON_ENDPOINT_EXTENT"}
    extended["common_longitudinal_extent_m"] = [lo, hi]
    return plan_mission_from_geometry(
        extended,
        config=CONFIG,
        field_boundary_xy=boundary,
        overrides=(
            {"headland_m": x_limit - crop_limit} if policy == "all_scalar" else None
        ),
    )


def score(case, extraction, ax, sources=None):
    truth = json.loads((case / "world/ground_truth.json").read_text())
    cfg = truth["parameters"]
    spawn = cfg["robot_pose"]
    registration = np.array([spawn["x_m"], spawn["y_m"]])
    ys = np.array([r["start"]["field_m"][1] for r in truth["rows"]])
    axes = (ys[1:] + ys[:-1]) / 2
    h = cfg["rows"]["length_m"] / 2
    t = cfg["rows"]["thickness_m"] / 2
    missing = {x["row"]: x["field_x_m"] for x in truth["missing_sections"]}
    walls = []
    for i, y in enumerate(ys, 1):
        spans = (
            [(-h, h)] if i not in missing else [(-h, missing[i][0]), (missing[i][1], h)]
        )
        for a, b in spans:
            wall = box(a, y - t, b, y + t)
            walls.append(wall)
            ax.fill(*wall.exterior.xy, color="#387650", alpha=0.7)
    polygon = unary_union(walls)
    targets = [Point(x, y) for x in np.linspace(-h, h, 201) for y in axes]
    rows = []
    for source, color in sources or (
        ("tf", "#874675"),
        ("oracle", "#235e9c"),
        ("oracle_tf_z", "#bd6b16"),
    ):
        path = extraction / (source + ".fit.json")
        if not path.exists():
            rows.append(
                dict(case=case.name, source=source, geometry_status="NO_MATCHED_FRAMES")
            )
            continue
        fit = json.loads(path.read_text())
        model = fit["geometry"].get("geometry_model")
        stat = dict(
            case=case.name,
            source=source,
            geometry_status=fit["geometry"]["status"],
            pairs=fit["n_images"],
            travel_m=fit["distance_m"],
            fit_s=fit["robust_fit_s"],
            extraction_s=fit["estimated_replay_perception_s"],
        )
        if not model:
            rows.append(stat)
            continue
        direction = (90 - model["row_direction_deg"] + 90) % 180 - 90
        slope = math.tan(math.radians(direction))
        endpoints = (
            np.asarray([w["endpoints_xy_odom_m"] for w in model["walls"]])
            + registration
        )
        distances = abs(endpoints.mean(axis=1)[:, 1, None] - ys)
        tol = float(np.min(np.diff(ys))) / 2
        costs = np.column_stack(
            [distances, np.full((len(endpoints), len(endpoints)), tol)]
        )
        assoc = {
            int(i): int(j)
            for i, j in zip(*linear_sum_assignment(costs))
            if j < len(ys) and costs[i, j] < tol
        }
        ids = [assoc.get(i) for i in range(len(endpoints))]
        first_lane = (
            min(ids[:2])
            if all(i is not None for i in ids[:2]) and abs(ids[0] - ids[1]) == 1
            else None
        )
        anch = np.asarray(model["row_anchor_xy_odom_m"]) + registration
        phase = (
            None
            if first_lane is None
            else float(anch[1] - anch[0] * slope - axes[first_lane])
        )
        endpoint_error = [
            np.max(abs(np.sort(endpoints[i, :, 0]) - [-h, h])) for i in assoc
        ]
        stat.update(
            angle_deg=direction,
            spacing_m=model["row_spacing_m"],
            spacing_error_m=model["row_spacing_m"] - cfg["rows"]["spacing_m"],
            anchor_m=phase,
            field_end_excursion_m=(
                None if phase is None else abs(phase) + h * abs(slope)
            ),
            row_ids=[None if j is None else j + 1 for j in ids],
            matched=len(assoc),
            max_endpoint_error_m=(
                None if not endpoint_error else float(max(endpoint_error))
            ),
            walls=len(endpoints),
        )
        for points in endpoints:
            ax.plot(*points.T, color=color, alpha=0.7, lw=2)
        for policy in ("inferred", "boundary", "ends", "headland_scalar", "all_scalar"):
            plan = (
                fit["planner"] if policy == "inferred" else supplied(model, policy, cfg)
            )
            result = dict(
                stat,
                policy=policy,
                planning_status=plan["status"],
                reason=plan.get("reason"),
            )
            rows.append(result)
            mission = plan.get("mission_candidate")
            if not mission:
                continue
            route = LineString(
                [
                    np.array([p["x_m"], p["y_m"]]) + registration
                    for p in mission["waypoints"]
                ]
            )
            lanes = unary_union(
                [
                    LineString(np.asarray(line) + registration)
                    for line in mission["row_paths_odom_m"]
                ]
            )
            d = [lanes.distance(p) for p in targets]
            headlands = unary_union(
                [
                    box(
                        -cfg["field"]["length_m"] / 2,
                        -cfg["field"]["width_m"] / 2,
                        -h,
                        cfg["field"]["width_m"] / 2,
                    ),
                    box(
                        h,
                        -cfg["field"]["width_m"] / 2,
                        cfg["field"]["length_m"] / 2,
                        cfg["field"]["width_m"] / 2,
                    ),
                ]
            )
            turns = unary_union(
                [
                    LineString(np.asarray(line) + registration)
                    for line in mission["headland_paths_odom_m"]
                    if len(line) > 1
                ]
            )
            outside = None if turns.is_empty else turns.difference(headlands).length

            result.update(
                clearance_m=route.distance(polygon),
                coverage_20cm=sum(x <= 0.20 for x in d) / len(d),
                max_axis_distance_m=max(d),
                turn_outside_measured_headlands_m=outside,
                waypoints=len(mission["waypoints"]),
            )
            if policy == "inferred":
                ax.plot(*route.xy, color=color, ls="--", label=source)
            if policy == "ends":
                ax.plot(
                    *route.xy, color=color, ls=":", label=source + " boundary + ends"
                )
    ax.set(title=case.name, aspect="equal", xlabel="Field x (m)", ylabel="Field y (m)")
    if ax.get_legend_handles_labels()[0]:
        ax.legend(fontsize=7)
    return rows


if __name__ == "__main__":
    root, out = map(Path, sys.argv[1:])
    fig, axs = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    rows = []
    for mode, ax in zip(
        ("longitudinal", "transverse", "elbow", "complement"), axs.flat
    ):
        if (out / mode).exists():
            rows.extend(score(root / mode, out / mode, ax))
    fig.savefig(out / "overlay.png", dpi=170)
    (out / "scores.json").write_text(json.dumps(rows, indent=2, allow_nan=False))
    with (out / "scores.csv").open("w") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row))
        )
        writer.writeheader()
        writer.writerows(rows)
