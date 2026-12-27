"""Offline survey metrics. Scene truth is evaluation-only and never feeds planning.

Usage: python -m experiments.phase3d.survey_metrics RUN_DIR [--footprint FILE]
The run must contain result.json, studio_sessions, and optionally world/ logs.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from experiments.phase3c.eval_phase3c import _enu_to_field, _world_spherical_origin
from experiments.phase3d.footprint import gaps
from geozigzag.geometry import ll_to_xy


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def axis_error(angle):
    """Signed difference between unoriented lines, in radians."""
    return (angle + math.pi / 2) % math.pi - math.pi / 2


def rotate_xy(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(points) @ np.array([[c, s], [-s, c]])


def fitted_metrics(decision, scene, world_origin):
    fit = decision.get("final_fit") or {}
    anchor = decision.get("geographic_anchor") or {}
    if not fit.get("offsets_m") or not anchor.get("origin_wgs84"):
        return {"available": False}
    heading = math.radians(scene["heading_deg"])
    psi = float(anchor["origin_yaw_enu_rad"]) + float(fit["angle_rad"])
    delta = axis_error(psi - heading)
    origin = np.asarray(ll_to_xy(*anchor["origin_wgs84"], *world_origin))
    origin_field = _enu_to_field(origin.reshape(1, 2), heading)[0]
    # Match eval_phase3d's aggregate geometry: median start and 75th-percentile end.
    directed = psi - heading
    normal = np.array([-math.sin(directed), math.cos(directed)])
    offsets = np.sort(np.asarray(fit["offsets_m"], dtype=float))
    spans = np.asarray(fit.get("spans_m") or [], dtype=float)
    direction = np.array([math.cos(directed), math.sin(directed)])
    if spans.shape == (len(offsets), 2):
        mid = (float(np.median(spans[:, 0])) + float(np.percentile(spans[:, 1], 75))) / 2
        row_centres = origin_field + mid * direction + offsets[:, None] * normal
        row_ys = np.sort(row_centres[:, 1])
        reference_x = float(row_centres[:, 0].mean())
    else:
        row_ys = np.array([])
        reference_x = None
    true_offsets = np.sort(np.asarray(scene["offsets_m"], dtype=float))
    same_count = len(row_ys) == len(true_offsets)
    endpoints = []
    if spans.shape == (len(offsets), 2):
        for q, span in zip(offsets, spans):
            endpoints.extend((origin_field + direction * t + normal * q)[0] for t in span)
    half = float(scene["length_m"]) / 2
    extent = [float(min(endpoints)), float(max(endpoints))] if endpoints else None
    unc = fit.get("uncertainty_m") or []
    diag = fit.get("diagnostics") or {}
    return {
        "available": True, "row_count": len(offsets), "row_count_match": len(offsets) == len(true_offsets),
        "bearing_error_deg": math.degrees(delta),
        "lateral_reference_field_x_m": reference_x,
        "lateral_mae_m": float(np.mean(abs(row_ys - true_offsets))) if same_count else None,
        "lateral_max_m": float(np.max(abs(row_ys - true_offsets))) if same_count else None,
        "pitch_mae_m": float(np.mean(abs(np.diff(row_ys) - np.diff(true_offsets)))) if same_count else None,
        "pitch_max_m": float(np.max(abs(np.diff(row_ys) - np.diff(true_offsets)))) if same_count else None,
        "field_axis_endpoint_extent_m": extent,
        "endpoint_errors_m": [extent[0] + half, extent[1] - half] if extent else None,
        "fitted_span_median_m": float(np.median(spans[:, 1] - spans[:, 0])) if len(spans) else None,
        "longitudinal_evidence": decision.get("longitudinal"),
        "row_uncertainty_m": unc, "angular_uncertainty_deg": math.degrees(diag["angular_uncertainty_rad"]) if "angular_uncertainty_rad" in diag else None,
        "bilateral_fraction": float(np.mean(fit["bilateral"])) if fit.get("bilateral") else None,
    }


def observed_support(files, anchor, scene, world_origin, bin_m=0.25):
    """Fraction of field-row bins containing low-band points within 18 cm of a row.

    This is point support, not visibility or proof of a physical endpoint.
    """
    length = float(scene["length_m"])
    offsets = np.asarray(scene["offsets_m"], dtype=float)
    n = max(1, math.ceil(length / bin_m))
    hits = np.zeros((len(offsets), n), dtype=bool)
    origin = np.asarray(ll_to_xy(*anchor["origin_wgs84"], *world_origin))
    yaw = float(anchor["origin_yaw_enu_rad"])
    heading = math.radians(scene["heading_deg"])
    accepted = 0
    for path in files:
        with np.load(path, allow_pickle=False) as archive:
            if str(archive["points_frame"]) != "first_observation_base_link_FLU_ground_relative":
                raise ValueError(f"Unsupported point frame in {path}")
            p = archive["points"]
        accepted += 1
        p = p[np.isfinite(p).all(axis=1) & (p[:, 2] >= .05) & (p[:, 2] <= .36), :2]
        if not len(p):
            continue
        xy = _enu_to_field(rotate_xy(p, yaw) + origin, heading)
        idx = np.argmin(abs(xy[:, 1, None] - offsets[None, :]), axis=1)
        valid = (abs(xy[:, 1] - offsets[idx]) <= .18) & (xy[:, 0] >= -length / 2) & (xy[:, 0] < length / 2)
        bins = np.minimum(n - 1, ((xy[valid, 0] + length / 2) / length * n).astype(int))
        hits[idx[valid], bins] = True
    return {"definition": "low-band point support within 0.18 m of true rows; not visibility",
            "bin_width_m": length / n, "views_read": accepted, "per_row_fraction": hits.mean(axis=1).tolist(),
            "mean_fraction": float(hits.mean())}


def recognition_safety(run, decision, footprint, sample_s=0.0):
    """Evaluate all recorded simulator poses from the first to last view by default."""
    world = run / "world"
    poses_path = world / "poses.csv"
    history = decision.get("history") or []
    if not poses_path.is_file() or not history or not footprint:
        return {"available": False}
    start, end = float(history[0]["stamp_s"]), float(history[-1]["stamp_s"])
    rows = []
    last = -math.inf
    with poses_path.open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = float(row["stamp_ns"]) * 1e-9
            if start <= t <= end and t - last >= sample_s:
                rows.append([float(row[k]) for k in ("bx", "by", "bqx", "bqy", "bqz", "bqw")])
                last = t
    gt_path = Path(read_json(run / "result.json")["scene_dir"]) / "ground_truth.json"
    if not rows or not gt_path.is_file():
        return {"available": False}
    plants = read_json(gt_path)["plants"]
    data = np.asarray(rows)
    yaw = Rotation.from_quat(data[:, 2:]).as_euler("xyz")[:, 2]
    poses = np.column_stack((data[:, :2], yaw))
    gap, _ = gaps(poses, np.array([[p["east_m"], p["north_m"]] for p in plants]),
                  np.array([p["radius_m"] for p in plants]), footprint["xy"])
    contacts = world / "contacts.csv"
    crop_samples = None
    if contacts.is_file():
        crop_samples = 0
        with contacts.open(encoding="utf-8") as f:
            for row in csv.DictReader(f):
                try:
                    t = float(row["stamp_ns"]) * 1e-9
                except (TypeError, ValueError):
                    continue
                pair = ((row.get("collision1") or "") + " " + (row.get("collision2") or "")).lower()
                if start <= t <= end and "soil" not in pair and any(k in pair for k in ("maize", "stalk", "crop", "stem", "plant")):
                    crop_samples += 1
    return {"available": True, "pose_source": "recorded simulation ground truth", "sample_period_s": sample_s,
            "samples": len(gap), "min_oriented_stem_gap_m": float(gap.min()), "crop_contact_samples": crop_samples,
            "footprint_source": footprint.get("urdf_sha256", footprint.get("frame"))}


def evaluate(run, footprint=None):
    run = Path(run).resolve()
    result = read_json(run / "result.json")
    scene_dir = Path(result["scene_dir"])
    scene = read_json(scene_dir / "scene.json")
    session = run / "studio_sessions" / result["session_id"]
    decision = read_json(session / "recon" / "decision.json")
    anchor = decision.get("geographic_anchor") or {}
    files = sorted((session / "recon").glob("view_*.npz"))
    origin = _world_spherical_origin(scene_dir)
    mission_path = session / "mission" / "mission.json"
    mission = read_json(mission_path) if mission_path.is_file() else {}
    edits = result.get("operator_edits") or {}
    inputs = [run / "result.json", scene_dir / "scene.json", scene_dir / "ground_truth.json",
              scene_dir / "field.world", session / "recon" / "decision.json", *files]
    if mission_path.is_file():
        inputs.append(mission_path)
    return {"schema": "geozigzag-survey-metrics-v1", "run": result.get("run_name"),
            "evaluation_only": True, "decision_status": decision.get("status"),
            "input_sha256": {str(p): sha256(p) for p in inputs if p.is_file()},
            "observed": fitted_metrics(decision, scene, origin),
            "operator_edits": edits, "mission_row_length_m": (mission.get("geometry") or {}).get("row_length_m"),
            "mission_length_source": "operator_edit" if "row_length_m" in edits else "automatic_or_unspecified",
            "observations": decision.get("observations"), "travel_m": decision.get("travel_m"),
            "history_entries": len(decision.get("history") or []), "view_files": len(files),
            "elapsed_wall_s": decision.get("elapsed_wall_s"),
            "point_support": observed_support(files, anchor, scene, origin) if files and anchor else None,
            "recognition_safety": recognition_safety(run, decision, footprint)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--footprint", type=Path, default=Path(__file__).with_name("jabali_collision.json"))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = evaluate(args.run, read_json(args.footprint) if args.footprint.is_file() else None)
    text = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x", encoding="utf-8") as output:
            output.write(text)
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
