"""Fit frozen causal windows, then score against field geometry in a separate pass."""

import argparse
from bisect import bisect_right
import sqlite3
from nav_msgs.msg import Odometry
from collections import Counter
import csv
import json
import math
from pathlib import Path
import time

import matplotlib.pyplot as plt
import numpy as np
from shapely.geometry import LineString, Point, box
from shapely.ops import unary_union
from scipy.optimize import linear_sum_assignment

from experiments.adaptive_acquisition_poc import evaluate as poc
from experiments.phase26 import compare, replay, session


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False))


def encoder_path(path, topic):
    with sqlite3.connect(
        session.db3_for_bag(path).as_uri() + "?mode=ro", uri=True
    ) as db:
        raw = db.execute(
            "select data from messages join topics on topics.id=topic_id where name=? order by timestamp,messages.id",
            (topic,),
        )
        encoder = [session.deserialize_message(data, Odometry) for data, in raw]
    odom_stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in encoder]
    if odom_stamps != sorted(odom_stamps) or not odom_stamps:
        raise ValueError("Encoder budget requires monotonic timestamps")
    odom_xy = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in encoder]
    return odom_stamps, odom_xy


def fit(path, out):
    start = time.perf_counter()
    if not (out / "frames.jsonl").exists():
        replay.extract(path, out / "frames.jsonl")
    health = session.inspect(path)
    dump(out.parent / (out.name + ".json"), health)
    compare.compare(out, out.parent, False)
    frames = [json.loads(line) for line in (out / "frames.jsonl").open()]
    # Exposure budget from encoder distance, independently of TF eligibility.
    # This stream allocates fixed budgets only. It never feeds reconstruction.
    odom_stamps, odom_xy = encoder_path(path, health["topics"]["odom"])
    cumulative = [0.0]
    for before, after in zip(odom_xy, odom_xy[1:]):
        cumulative.append(cumulative[-1] + math.dist(before, after))
    traveled = [
        cumulative[max(0, bisect_right(odom_stamps, f["stamp_ns"]) - 1)] for f in frames
    ]
    traveled = [d - traveled[0] for d in traveled]
    started = next((i for i, d in enumerate(traveled) if d >= 0.03), None)
    stop = next((i for i, d in enumerate(traveled) if d >= 2.0), None)
    windows = json.loads((out.parent / (out.name + ".windows.json")).read_text())
    windows = [dict(w, method="full") for w in windows if w["budget"] is None]
    requests = [("distance_2m", 0, None if stop is None else stop + 1)]
    if started is not None:
        max_stamp = frames[started]["stamp_ns"] + 10_000_000_000
        end = next(
            (i for i, f in enumerate(frames) if f["stamp_ns"] >= max_stamp), None
        )
        requests += [("time_10s", started, end), ("frames_80", started, started + 80)]
    for name, i, j in requests:
        if j is not None and j <= len(frames) and j > i:
            windows.append(
                dict(
                    compare.fit(
                        frames[i:j], "fixed", None, traveled[j - 1] - traveled[i]
                    ),
                    method=name,
                )
            )
        else:
            windows.append(dict(method=name, geometry={"status": "UNAVAILABLE"}))
    by_stamp = {f["stamp_ns"]: i for i, f in enumerate(frames)}
    for w in windows:
        if "frames_first_ns" not in w:
            continue
        i, j = (by_stamp[w[k]] for k in ("frames_first_ns", "frames_last_ns"))
        pts = compare.positions(frames[i : j + 1])
        w["distance_m"] = traveled[j] - traveled[i]
        w["budget_seconds"] = (w["frames_last_ns"] - w["frames_first_ns"]) / 1e9
        w["pose_extent_xy_m"] = np.ptp(pts, axis=0).tolist() if pts else [0, 0]
    trace = json.loads((out.parent / (out.name + ".trace.json")).read_text())["trace"]
    dump(out / "advice.json", advisory(windows[0], trace[-1]["cases"]["8x12m"]))
    dump(out / "fixed.json", windows)
    dump(
        out / "runtime.json",
        dict(
            wall_seconds=time.perf_counter() - start,
            frame_status=dict(Counter(f["status"] for f in frames)),
        ),
    )


def advisory(window, block):
    """Report observable evidence and next viewpoints. No approval or threshold changes."""
    geometry = poc.geometry(window) or {}
    reasons = []
    walls = geometry.get("walls", [])
    if not window.get("valid_pairs"):
        reasons.append(
            ("SENSORS", "Verify camera timing and pose before collecting more data")
        )
    if not walls:
        reasons.append(
            ("ORIENTATION", "Face along a visible row to obtain a longer segment")
        )
    elif geometry.get("fragmented_longitudinal_coverage"):
        reasons.append(("ORIENTATION", "Obtain continuous along-row support"))
    if not geometry.get("spacing_corroborated_multi_gap"):
        reasons.append(("SPACING", "Observe multiple adjacent gaps from the headland"))
    phase_change = abs((block.get("block_delta") or {}).get("anchor_phase_delta_m", 0))
    if len(walls) < 3 or phase_change > poc.ANCHOR_PHASE_LIMIT_M:
        reasons.append(
            (
                "ANCHOR",
                "Reobserve a shared row end from the side to confirm lane identity",
            )
        )
    if block["status"] not in ("CONSTRAINTS", "SUFFICIENT_EXPERIMENTAL"):
        reasons.append(
            ("DIVERSITY", "Seek new row evidence in a spatially separated view")
        )
    reasons.append(
        ("CONSTRAINTS", "Confirm boundary, crop ends and headland separately")
    )
    return dict(reasons=reasons, shadow=True, mission_approved=False)


def score(dataset, source, ax):
    truth = json.loads((dataset / "world/ground_truth.json").read_text())
    cfg = truth["parameters"]
    spawn = cfg["robot_pose"]
    assert spawn["yaw_deg"] == 0
    x0, y0 = spawn["x_m"], spawn["y_m"]
    half = cfg["rows"]["length_m"] / 2
    ys = np.array([r["start"]["field_m"][1] for r in truth["rows"]])
    centers = (ys[1:] + ys[:-1]) / 2
    thickness = cfg["rows"]["thickness_m"] / 2
    gaps = {r["row"]: r["field_x_m"] for r in truth["missing_sections"]}
    walls = []
    for i, y in enumerate(ys, 1):
        spans = (
            [(-half, half)]
            if i not in gaps
            else [(-half, gaps[i][0]), (gaps[i][1], half)]
        )
        for lo, hi in spans:
            wall = box(lo, y - thickness, hi, y + thickness)
            walls.append(wall)
            ax.fill(*wall.exterior.xy, color="#387650", alpha=0.7)
    wall_shape = unary_union(walls)
    axis_points = [Point(x, y) for y in centers for x in np.linspace(-half, half, 201)]
    trace = json.loads((source.parent / (source.name + ".trace.json")).read_text())[
        "trace"
    ]
    cases = trace[-1]["cases"]
    _, xy = encoder_path(dataset / "bag", session.SIM["odom"])
    path = np.asarray(xy) + [x0, y0]
    ax.plot(*path.T, color="#24588d", label="Encoder trajectory")
    ax.scatter(*path[0], color="#24588d", s=12)
    rows = []
    for w in json.loads((source / "fixed.json").read_text()):
        g = poc.geometry(w)
        m = (w.get("planner") or {}).get("mission_candidate")
        row = dict(
            dataset=source.name,
            method=w["method"],
            status=w["geometry"]["status"],
            frames=w.get("n_images"),
            seconds=w.get("budget_seconds"),
            metres=w.get("distance_m"),
            valid_pairs=w.get("valid_pairs"),
            observations=w.get("observation_count"),
            fit_s=w.get("robust_fit_s"),
            projection_s=w.get("estimated_replay_perception_s"),
            along_view_m=(w.get("pose_extent_xy_m") or [None, None])[0],
            across_view_m=(w.get("pose_extent_xy_m") or [None, None])[1],
        )
        rows.append(row)
        if w["method"] == "full":
            row.update(
                original_stops=sum(
                    c["original"] == "STOP_EXPERIMENTAL" for c in cases.values()
                ),
                block_constraints=sum(
                    c["status"] == "CONSTRAINTS" for c in cases.values()
                ),
            )
        if not g:
            continue
        cov = g.get("longest_contiguous_observed_span_m")
        angle = (90 - g["row_direction_deg"] + 90) % 180 - 90
        slope = math.tan(math.radians(angle))
        x, y = g["row_anchor_xy_odom_m"]
        anchor_y = y + y0 - (x + x0) * slope
        endpoints = [
            np.asarray(wall["endpoints_xy_odom_m"]) + [x0, y0] for wall in g["walls"]
        ]
        midpoints = np.mean(endpoints, axis=1)
        costs = abs(midpoints[:, 1, None] - ys)
        tolerance = float(min(np.diff(ys))) / 2
        # Dummy columns allow false walls to remain unmatched.
        assignment = np.column_stack(
            [costs, np.full((len(endpoints), len(endpoints)), tolerance)]
        )
        assigned = {
            int(i): int(j)
            for i, j in zip(*linear_sum_assignment(assignment))
            if j < len(ys) and costs[i, j] < tolerance
        }
        ids = [
            assigned[i] + 1 if i in assigned else None for i in range(len(endpoints))
        ]
        bias = [float(midpoints[i, 1] - ys[j]) for i, j in assigned.items()]
        support_error = [
            abs(float(pt[1] - ys[j]))
            for i, j in assigned.items()
            for pt in endpoints[i]
        ]
        if w["method"] == "full":
            for a, b in endpoints:
                ax.plot([a[0], b[0]], [a[1], b[1]], color="#e99428", lw=2)
        distinct = len(assigned)
        lane = (
            min(ids[:2]) - 1
            if all(i is not None for i in ids[:2]) and abs(ids[0] - ids[1]) == 1
            else None
        )
        phase = None if lane is None else anchor_y - centers[lane]
        row.update(
            walls=len(ids),
            associated_rows=distinct,
            association=";".join(map(str, ids)),
            gaps=len(g.get("spacings_m") or []),
            multi_gap=g["spacing_corroborated_multi_gap"],
            span_m=cov,
            lateral_wall_support_m=float(
                np.ptp([wall["offset_m"] for wall in g["walls"]])
            ),
            orientation_error_deg=angle,
            spacing_error_m=g["row_spacing_m"] - cfg["rows"]["spacing_m"],
            anchor_m=phase,
            true_first_lane_index=lane,
            unmatched_walls=len(ids) - distinct,
            unmatched_target_rows=len(ys) - distinct,
            anchor_vs_upper_lane_m=anchor_y - centers[-1],
            wall_mid_bias_m=bias,
            max_observed_wall_error_m=max(support_error, default=None),
            anchor_extrapolate_max_m=(
                None
                if phase is None
                else max(abs(phase + sign * half * slope) for sign in (-1, 1))
            ),
            rows_per_m=distinct / max(0.001, row["metres"]),
            rows_per_s=distinct / max(0.001, row["seconds"]),
            rows_per_100_pairs=100 * distinct / row["frames"],
        )
        if m:
            route = LineString([(p["x_m"] + x0, p["y_m"] + y0) for p in m["waypoints"]])
            lanes = unary_union(
                [
                    LineString([(x + x0, y + y0) for x, y in line])
                    for line in m["row_paths_odom_m"]
                ]
            )
            distances = [lanes.distance(p) for p in axis_points]
            row.update(
                clearance_m=route.distance(wall_shape),
                clearance_pass=route.distance(wall_shape) >= 0.30,
                max_lane_distance_m=max(distances),
                axis_coverage=sum(e <= 0.20 for e in distances) / len(distances),
            )
            if w["method"] == "full":
                ax.plot(*route.xy, color="#812f59", ls="--", label="Candidate route")
    field = box(
        -cfg["field"]["length_m"] / 2,
        -cfg["field"]["width_m"] / 2,
        cfg["field"]["length_m"] / 2,
        cfg["field"]["width_m"] / 2,
    )
    ax.plot(*field.exterior.xy, color="#777777", lw=0.6)
    ax.set(
        title=source.name.replace("_", " "),
        xlabel="Field x (m)",
        ylabel="Field y (m)",
        aspect="equal",
    )
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["fit", "score"])
    parser.add_argument("out", type=Path)
    parser.add_argument("datasets", type=Path, nargs="+")
    a = parser.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if a.action == "fit":
        for dataset in a.datasets:
            out = a.out / dataset.name
            out.mkdir(exist_ok=True)
            fit(dataset / "bag", out)
    else:
        fig, axes = plt.subplots(
            math.ceil(len(a.datasets) / 2),
            2,
            squeeze=False,
            figsize=(11, 3 * math.ceil(len(a.datasets) / 2)),
            layout="constrained",
        )
        rows = [
            row
            for dataset, ax in zip(a.datasets, axes.flat)
            for row in score(dataset, a.out / dataset.name, ax)
        ]
        from matplotlib.lines import Line2D

        handles, labels = axes.flat[0].get_legend_handles_labels()
        handles.extend(
            [Line2D([], [], color="#387650"), Line2D([], [], color="#e99428")]
        )
        axes.flat[0].legend(
            handles,
            labels + ["Simulated crop", "Reconstructed walls"],
            loc="lower right",
            fontsize=7,
        )
        fig.savefig(a.out / "trajectories.png", dpi=160)
        dump(a.out / "scores.json", rows)
        with (a.out / "scores.csv").open("w") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row))
            )
            writer.writeheader()
            writer.writerows(rows)
