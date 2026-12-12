"""Summarize acquisition replays and render comparisons in the baseline frame."""
import argparse
import csv
import json
import math
from itertools import groupby
from pathlib import Path
import re

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linear_sum_assignment
from shapely.geometry import LineString

NAMES = {"125000": "Straight", "125159": "Roundtrip 1", "125243": "Roundtrip 2",
         "124935": "Static", "125506": "Full 1", "125527": "Full 2"}
PASS = "PLAN_READY_EXECUTION_DISABLED"


def read(path):
    return json.loads(path.read_text()) if path.exists() else {}


def extract(path):
    plan = path / "run/planning"
    manifest = read(path / "run/manifest.json")
    geom = read(plan / "field_geometry.json")
    mission = read(plan / "mission_candidate.json")
    exp = read(plan / "experimental_mission_candidate.json")
    parameters = read(plan / "parameter_summary.json")
    timing = (path / "time.txt").read_text() if (path / "time.txt").exists() else ""

    def measure(label, converter=float):
        match = re.search(re.escape(label) + r": (.+)", timing)
        return converter(match[1]) if match else None

    def elapsed(raw):
        return sum(float(part) * 60**i for i, part in enumerate(reversed(raw.split(":"))))

    row = {
        "bag": NAMES[path.parent.name[-6:]], "variant": path.name,
        "status": manifest.get("status", "ERROR"), "source": manifest.get("selected_odom_source"),
        "arbitration": manifest.get("source_arbitration_status"),
        "geometry_status": geom.get("status"), "experimental_status": exp.get("status"),
        "waypoints": mission.get("waypoint_count"), "clearance_m": mission.get("minimum_wall_clearance_m"),
        "execution_authorized": mission.get("execution_authorized"),
        "raw_candidate_wall_count": parameters.get("raw_candidate_wall_count"),
        "experimental_waypoints": exp.get("waypoint_count"),
        "experimental_clearance_m": exp.get("minimum_wall_clearance_m"),
        "seconds": measure("Elapsed (wall clock) time (h:mm:ss or m:ss)", elapsed),
        "cpu_user_s": measure("User time (seconds)"),
        "cpu_system_s": measure("System time (seconds)"),
        "rss_kib": measure("Maximum resident set size (kbytes)"),
        "raw_sha256": manifest.get("source", {}).get("db3_sha256"),
        **read(path / "input_metrics.json"),
    }
    for key in ("coordinate_frame", "wall_count", "lane_count", "row_direction_deg",
                "row_spacing_m", "row_direction_uncertainty_deg", "spacing_mad_m",
                "spacing_corroborated_multi_gap", "spacing_regularity_status",
                "longest_contiguous_observed_span_m", "common_longitudinal_extent_m",
                "common_observed_coverage_intervals_m", "endpoint_evidence_summary",
                "row_anchor_xy_odom_m", "fragmented_longitudinal_coverage"):
        row[key] = geom.get(key)
    counts = read(path / "run/reconstruction/reconstruction_preliminary.json").get("counts", {})
    row["reconstruction_counts"] = counts
    row["paired_frames"] = counts.get("paired_frames")
    row["pose_resolved_frames"] = counts.get("tf_resolved_frames")
    row["observations"] = counts.get("observations")
    row["walls"] = [wall["endpoints_xy_odom_m"] for wall in geom.get("walls", [])
                    if wall.get("endpoints_xy_odom_m")]
    row["wall_details"] = geom.get("walls", [])
    row["route"] = [point for point, _ in groupby([w["x_m"], w["y_m"]] for w in mission.get("waypoints", []))]
    geographic_reference = geom.get("geographic_reference") or {}
    row["origin"] = geographic_reference.get("origin_wgs84")
    row["translation_uncertainty_m"] = geographic_reference.get("translation_uncertainty_m")
    row["gnss_yaw_uncertainty_deg"] = geographic_reference.get("yaw_uncertainty_deg")
    return row


def delta(row, ref):
    row["storage_saving_pct"] = 100 * (1 - row["db_bytes"] / ref["db_bytes"]) if row.get("db_bytes") and ref.get("db_bytes") else None
    if row["status"] == "ERROR":
        return ["pipeline error"]
    if ref["status"] == "ERROR":
        return ["no full-data reference"]
    if ref["status"] != PASS:
        return ["new automatic acceptance"] if row["status"] == PASS else []
    if row["status"] != PASS:
        return ["lost automatic plan"]
    reasons = []
    for key in ("wall_count", "lane_count"):
        if row[key] != ref[key]:
            reasons.append(key)
    if ref["spacing_corroborated_multi_gap"] and not row["spacing_corroborated_multi_gap"]:
        reasons.append("lost multi-gap corroboration")

    def limit(key, value, threshold):
        row[key] = value
        if value > threshold:
            reasons.append(key)

    limit("orientation_delta_deg", abs(math.remainder(row["row_direction_deg"] - ref["row_direction_deg"], 180)), 3)
    limit("spacing_delta_m", abs(row["row_spacing_m"] - ref["row_spacing_m"]), 0.1)
    if (row["coordinate_frame"] != ref["coordinate_frame"]
            or row["origin"] != ref["origin"]
            or (not row["origin"] and row["source"] != ref["source"])):
        return reasons + ["comparison frame differs"]
    limit("anchor_delta_m", math.dist(row["row_anchor_xy_odom_m"], ref["row_anchor_xy_odom_m"]), 0.25)
    a, b = np.array(ref["walls"]), np.array(row["walls"])
    if len(a) and len(b):
        axis = a[0, 1] - a[0, 0]
        axis /= np.linalg.norm(axis)
        normal = np.array([-axis[1], axis[0]])
        # Compare lateral displacement at the reference segment midpoint.
        midpoint = a.mean(axis=1)
        offset_b = b[:, 0] @ normal
        s_b = b[:, 0] @ axis
        slope = (np.diff(b, axis=1)[:, 0] @ normal) / (np.diff(b, axis=1)[:, 0] @ axis)
        projected = offset_b + (midpoint @ axis)[:, None] * slope - s_b * slope
        distances = abs((midpoint @ normal)[:, None] - projected)
        ii, jj = linear_sum_assignment(distances)
        row["wall_matches"] = [[int(i), int(j)] for i, j in zip(ii, jj)]
        limit("wall_offset_delta_m", float(distances[ii, jj].max()), 0.25)
        ar = np.sort(a[ii] @ axis, axis=1)
        br = np.sort(b[jj] @ axis, axis=1)
        limit("wall_endpoint_inward_m", float(np.maximum(0, np.maximum(br[:, 0] - ar[:, 0], ar[:, 1] - br[:, 1])).max()), 0.50)
    if row["common_longitudinal_extent_m"] and ref["common_longitudinal_extent_m"]:
        # These values are in each estimator's direction, so span is the comparable scalar.
        row["support_loss_m"] = ref["longest_contiguous_observed_span_m"] - row["longest_contiguous_observed_span_m"]
    if len(row["route"]) >= 2 and len(ref["route"]) >= 2:
        route = LineString(row["route"])
        limit("route_hausdorff_m", route.hausdorff_distance(LineString(ref["route"])), 0.50)
        if len(a):
            row["route_to_reference_wall_m"] = min(route.distance(LineString(wall)) for wall in a)
    else:
        reasons.append("missing route")
    if row["clearance_m"] is None or ref["clearance_m"] is None or row["execution_authorized"] is not False:
        reasons.append("missing clearance or offline flag")
    else:
        limit("clearance_loss_m", ref["clearance_m"] - row["clearance_m"], 0.05)
    return reasons


def save_figures(rows, root):
    candidates = [r for r in rows if r["variant"] != "original"]
    colors = dict(zip(NAMES.values(), plt.get_cmap("tab10").colors))
    metrics = [
        ("storage_saving_pct", "route_hausdorff_m", "SQLite saving (%)", "Route Hausdorff (m)"),
        ("retained_pairs", "seconds", "Retained RGB-D pairs", "Replay wall time (s)"),
        ("orientation_delta_deg", "spacing_delta_m", "Axial orientation difference (°)", "Spacing difference (m)"),
        ("support_loss_m", "wall_endpoint_inward_m", "Contiguous support loss (m)", "Largest inward wall endpoint change (m)"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), layout="constrained")
    for ax, (x, y, xl, yl) in zip(axes.flat, metrics):
        for name, color in colors.items():
            items = [r for r in candidates if r["bag"] == name and r.get(x) is not None and r.get(y) is not None]
            ax.scatter([r[x] for r in items], [r[y] for r in items], s=20, color=color, label=name)
        ax.set(xlabel=xl, ylabel=yl)
        ax.grid(alpha=0.25)
    axes[0, 1].legend()
    fig.savefig(root / "acquisition_tradeoffs.png", dpi=150)
    plt.close(fig)
    ordered = list(dict.fromkeys(r["variant"] for r in rows))
    fig, ax = plt.subplots(figsize=(max(10, len(ordered) * .63), 4), layout="constrained")
    table = np.full((len(colors), len(ordered)), np.nan)
    for r in rows:
        i, j = list(colors).index(r["bag"]), ordered.index(r["variant"])
        table[i, j] = 3 if r["status"] == "ERROR" else (2 if r["screening_failures"] else 1) if r["status"] == PASS else 0
    ax.imshow(table, aspect="auto", cmap=plt.matplotlib.colors.ListedColormap(["#e9bd7a", "#70b898", "#cf7266", "#9d81b0"]), vmin=0, vmax=3)
    ax.set_xticks(range(len(ordered)), ordered, rotation=50, ha="right")
    ax.set_yticks(range(len(colors)), list(colors))
    ax.set_title("Automatic plan (green) · plan with comparison failure (red) · abstained (amber) · error (purple)")
    fig.savefig(root / "acceptance_matrix.png", dpi=150)
    plt.close(fig)


def overlay(rows, variants, root):
    primary = [name for name in NAMES.values() if any(r["bag"] == name and r["status"] == PASS for r in rows)]
    if not primary:
        return
    fig, axes = plt.subplots(1, len(primary), figsize=(5 * len(primary), 6), squeeze=False, layout="constrained")
    for ax, name in zip(axes.flat, primary):
        for r in rows:
            if r["bag"] != name or r["variant"] not in variants or not r["route"]:
                continue
            line, = ax.plot(*np.array(r["route"]).T, label=r["variant"], alpha=.8)
            for w in r["walls"]:
                ax.plot(*np.array(w).T, linestyle="--", color=line.get_color(), alpha=.7)
        ax.set(title=name, xlabel="East (m)", ylabel="North (m)", aspect="equal")
        ax.legend()
    fig.savefig(root / "wall_mission_overlays.png", dpi=150)
    plt.close(fig)


def pareto(rows, root):
    limits = {"orientation_delta_deg": 3, "spacing_delta_m": .1, "anchor_delta_m": .25,
              "wall_offset_delta_m": .25, "wall_endpoint_inward_m": .5,
              "route_hausdorff_m": .5, "clearance_loss_m": .05}
    summary = []
    for variant in sorted({r["variant"] for r in rows}):
        group = [r for r in rows if r["variant"] == variant]
        primary = [r for r in group if r["bag"] in {"Straight", "Roundtrip 1", "Roundtrip 2"}]
        if len(group) != 6 or any(r["screening_failures"] for r in group):
            continue
        if not all(r["status"] == PASS and all(r.get(k) is not None for k in limits)
                   and r.get("db_bytes") and r.get("seconds") for r in primary):
            continue
        score = max(round(r[k] / limit, 12) for r in primary for k, limit in limits.items())
        summary.append({"variant": variant, "total_primary_db_bytes": sum(r["db_bytes"] for r in primary),
                        "total_primary_wall_s": sum(r["seconds"] for r in primary),
                        "worst_normalized_geometric_deviation": score})
    fields = ("total_primary_db_bytes", "total_primary_wall_s", "worst_normalized_geometric_deviation")
    for item in summary:
        item["pareto_front"] = not any(
            all(other[k] <= item[k] for k in fields) and any(other[k] < item[k] for k in fields)
            for other in summary
        )
    (root / "pareto.json").write_text(json.dumps(summary, indent=2))
    if summary:
        fig, ax = plt.subplots(figsize=(8, 5), layout="constrained")
        for item in summary:
            x, y = item[fields[0]] / 1e9, item[fields[1]]
            point = ax.scatter(x, y, c=[item[fields[2]]], cmap="viridis", vmin=0, vmax=1,
                               s=70, marker="o" if item["pareto_front"] else "x")
            ax.annotate(item["variant"], (x, y), xytext=(5, 5), textcoords="offset points")
        fig.colorbar(point, ax=ax, label="Worst deviation as fraction of screening limit")
        ax.set(xlabel="Three primary bags, total SQLite size (GB)",
               ylabel="Three primary replays, total wall time (s)")
        fig.savefig(root / "pareto.png", dpi=150)
        plt.close(fig)


def main(root, finalists):
    rows = []
    for folder in sorted((root / "runs").iterdir()):
        ref = extract(folder / "original")
        for path in sorted(folder.iterdir()):
            if not (path / "time.txt").exists() or not (path / "time.txt").stat().st_size:
                continue
            row = extract(path)
            row["screening_failures"] = delta(row, ref)
            rows.append(row)
    (root / "comparisons.json").write_text(json.dumps(rows, indent=2, allow_nan=False))
    flat = [{key: value for key, value in r.items() if not isinstance(value, (dict, list))}
            | {"screening_failures": " / ".join(r["screening_failures"])} for r in rows]
    with (root / "comparisons.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted({key for row in flat for key in row}))
        writer.writeheader()
        writer.writerows(flat)
    save_figures(rows, root)
    pareto(rows, root)
    overlay(rows, ["original", *finalists], root)
    for variant in sorted(set(r["variant"] for r in rows)):
        group = [r for r in rows if r["variant"] == variant]
        if len(group) < 6:
            continue
        failures = [r["bag"] + ": " + ", ".join(r["screening_failures"]) for r in group if r["screening_failures"]]
        print(variant, "PASS" if not failures else " | ".join(failures))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--overlay", nargs="*", default=["jpeg90", "png", "hz5"])
    args = p.parse_args()
    main(args.root, args.overlay)
