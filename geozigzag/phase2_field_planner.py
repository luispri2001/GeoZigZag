"""Data-driven field geometry estimation and local-metric GeoZigZag planner integration."""

from __future__ import annotations

import json
import math
import statistics
from collections import Counter, defaultdict
from copy import deepcopy
from itertools import combinations
from pathlib import Path
from typing import Any

from .field_survey.estimator import (
    _axial_difference_deg,
    _classified_endpoint_claim,
    _intersect_interval_sets,
    _merge_intervals,
    _point_coverage_intervals,
)
from .field_survey.geography import point_from_row_coordinates, row_basis
from .field_survey.models import EndpointEvidence
from .phase2_contracts import parameter_record
from .robot_coverage import local_coverage_request


def _point_projection(point: list[float] | tuple[float, ...], axis: tuple[float, float]) -> float:
    return float(point[0]) * axis[0] + float(point[1]) * axis[1]


def _percentile(values: list[float], percentile: float) -> float:
    ordered = sorted(float(v) for v in values)
    if not ordered:
        raise ValueError("Cannot compute percentile of empty sample.")
    pos = (len(ordered) - 1) * percentile
    lo, hi = math.floor(pos), math.ceil(pos)
    if lo == hi:
        return ordered[lo]
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (pos - lo)


def _load_observations_points(observations_jsonl: Path | None) -> dict[str, list[tuple[float, float, float]]]:
    if observations_jsonl is None or not observations_jsonl.is_file():
        return {}
    result: dict[str, list[tuple[float, float, float]]] = {}
    for line in observations_jsonl.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        result[str(row["observation_id"])] = [
            (float(p[0]), float(p[1]), float(p[2]))
            for p in row.get("points_odom_xyz_m", [])
        ]
    return result


def _extract_observation_points(
    record: dict[str, Any],
    obs_points_map: dict[str, list[tuple[float, float, float]]] | None = None,
) -> list[tuple[float, float, float]]:
    obs_id = str(record.get("observation_id", ""))
    pts = obs_points_map.get(obs_id) if obs_points_map else None
    if pts:
        return pts
    return [
        (float(e["point_odom_xy"][0]), float(e["point_odom_xy"][1]), 0.0)
        for e in record.get("endpoint_extrema", [])
        if isinstance(e.get("point_odom_xy"), (list, tuple))
    ]


def _discover_orientation_families(
    records: list[dict[str, Any]],
    *,
    orientation_tolerance_deg: float,
    offset_cluster_gap_m: float,
    minimum_observations_per_wall: int,
    min_wall_span_m: float,
    obs_points_map: dict[str, list[tuple[float, float, float]]] | None = None,
    max_unobserved_gap_m: float = 0.75,
) -> list[dict[str, Any]]:
    """Find distinct parallel-wall orientation families scored by geometric coherence."""
    if not records:
        return []

    pre_records = [
        (
            float(r["direction_deg_local_odom"]),
            _extract_observation_points(r, obs_points_map),
            bool(obs_points_map and obs_points_map.get(str(r.get("observation_id", "")))),
            float(r["normal_offset_local_odom_m"]),
        )
        for r in records
    ]

    def _cluster_for_angle(angle_deg: float) -> dict[str, Any] | None:
        members = [
            rec for rec in pre_records
            if _axial_difference_deg(rec[0], angle_deg) <= orientation_tolerance_deg
        ]
        if len(members) < minimum_observations_per_wall * 2:
            return None
        along, normal = row_basis(angle_deg)
        with_offset = []
        for dir_deg, pts, has_dense_pts, fallback_off in members:
            if pts:
                off = statistics.median(_point_projection(p, normal) for p in pts)
            else:
                off = fallback_off
            with_offset.append((off, pts, has_dense_pts, dir_deg))
        with_offset.sort(key=lambda item: item[0])
        clusters: list[list[tuple[float, list[tuple[float, float, float]], bool, float]]] = []
        for item in with_offset:
            if not clusters or item[0] - clusters[-1][0][0] > offset_cluster_gap_m:
                clusters.append([item])
            else:
                clusters[-1].append(item)

        valid_clusters: list[dict[str, Any]] = []
        for grp in clusters:
            if len(grp) < minimum_observations_per_wall:
                continue
            all_s = [_point_projection(p, along) for _, pts, _, _ in grp for p in pts]
            span = (max(all_s) - min(all_s)) if all_s else 0.0
            if span < min_wall_span_m:
                continue
            all_n = [_point_projection(p, normal) for _, pts, _, _ in grp for p in pts]
            off = statistics.median(all_n) if all_n else statistics.median(o for o, _, _, _ in grp)
            rmse = math.sqrt(sum((v - off) ** 2 for v in all_n) / len(all_n)) if all_n else 0.0
            dense_pts = [p for _, pts, hd, _ in grp if hd for p in pts]
            raw_intervals = (
                list(_point_coverage_intervals(dense_pts, along, max_unobserved_gap_m))
                if dense_pts
                else []
            )
            for _, pts, hd, _ in grp:
                if not hd and pts:
                    s_rec = [_point_projection(p, along) for p in pts]
                    lo, hi = min(s_rec), max(s_rec)
                    if hi > lo:
                        raw_intervals.append((lo, hi))
            merged = _merge_intervals(raw_intervals, max_unobserved_gap_m)
            cov = sum(hi - lo for lo, hi in merged)
            cont = min(1.0, cov / max(span, 1e-6))
            valid_clusters.append({
                "grp": grp,
                "obs": len(grp),
                "off": off,
                "span": span,
                "cov": cov,
                "cont": cont,
                "rmse": rmse,
            })
        if len(valid_clusters) < 2:
            return None

        # Collapse contiguous slices of a single wide structure before scoring wall multiplicity.
        valid_clusters.sort(key=lambda item: item["off"])
        mode_groups: list[list[dict[str, Any]]] = []
        for v in valid_clusters:
            if not mode_groups or v["off"] - mode_groups[-1][-1]["off"] > 1.5 * offset_cluster_gap_m:
                mode_groups.append([v])
            else:
                mode_groups[-1].append(v)
        modes: list[dict[str, float]] = []
        for grp_slices in mode_groups:
            obs_m = sum(v["obs"] for v in grp_slices)
            off_m = sum(v["off"] * v["obs"] for v in grp_slices) / obs_m
            cont_m = sum(v["cont"] * v["obs"] for v in grp_slices) / obs_m
            eff_m = obs_m * cont_m
            modes.append({"obs": float(obs_m), "off": off_m, "cont": cont_m, "eff": eff_m})

        total_obs = sum(v["obs"] for v in valid_clusters)
        total_span = sum(v["span"] for v in valid_clusters)
        total_covered_span = sum(v["cov"] for v in valid_clusters)
        spread = math.sqrt(
            sum(
                _axial_difference_deg(dir_deg, angle_deg) ** 2
                for v in valid_clusters
                for _, _, _, dir_deg in v["grp"]
            )
            / total_obs
        )

        # 1. Observation support & multi-wall balance
        effs = sorted((m["eff"] for m in modes), reverse=True)
        if len(effs) >= 2:
            rest = sum(effs[1:])
            multiwall_support = min(effs[0], 2.0 * rest) + rest
        else:
            multiwall_support = 0.1 * effs[0]
        mean_obs_per_wall = total_obs / len(valid_clusters)
        density_factor = math.sqrt(mean_obs_per_wall / max(minimum_observations_per_wall, 1))

        # 2. Longitudinal continuity
        mean_continuity = sum(v["cont"] * v["obs"] for v in valid_clusters) / total_obs
        continuity_factor = 0.25 + 0.75 * mean_continuity

        # 3. Parallelism (angular consensus + lateral collinearity)
        mean_rmse = sum(v["rmse"] * v["obs"] for v in valid_clusters) / total_obs
        parallelism_factor = (
            1.0 / (1.0 + spread / max(orientation_tolerance_deg, 1e-6))
        ) * (
            1.0 / (1.0 + mean_rmse / max(offset_cluster_gap_m, 1e-6))
        )

        # 4. Spacing coherence
        sep_ratio = len(modes) / len(valid_clusters)
        max_mode_obs = max(m["obs"] for m in modes)
        strong_modes = [m for m in modes if m["obs"] >= 0.20 * max_mode_obs]
        if len(strong_modes) >= 3:
            m_gaps = [
                strong_modes[i + 1]["off"] - strong_modes[i]["off"]
                for i in range(len(strong_modes) - 1)
            ]
            g_med = statistics.median(m_gaps)
            g_mad = statistics.median(abs(g - g_med) for g in m_gaps)
            spacing_regularity = 1.0 / (1.0 + g_mad / max(g_med, offset_cluster_gap_m))
        elif len(strong_modes) == 2:
            spacing_regularity = 1.0
        else:
            spacing_regularity = 0.2
        spacing_factor = (0.3 + 0.7 * sep_ratio) * (0.4 + 0.6 * spacing_regularity)

        quality_score = (
            multiwall_support
            * density_factor
            * continuity_factor
            * parallelism_factor
            * spacing_factor
        )
        return {
            "angle_deg": angle_deg % 180.0,
            "wall_count": len(valid_clusters),
            "distinct_mode_count": len(modes),
            "strong_mode_count": len(strong_modes),
            "observation_count": total_obs,
            "total_wall_span_m": total_span,
            "total_covered_span_m": total_covered_span,
            "angular_spread_deg": spread,
            "mean_obs_per_wall": mean_obs_per_wall,
            "mean_continuity": mean_continuity,
            "mean_line_rmse_m": mean_rmse,
            "multiwall_support": multiwall_support,
            "separation_ratio": sep_ratio,
            "spacing_regularity": spacing_regularity,
            "quality_score": quality_score,
            "score": (round(quality_score, 6), total_obs, -spread),
        }

    # Coarse 1 deg scan over [0, 180)
    candidates = []
    for deg in range(180):
        res = _cluster_for_angle(float(deg))
        if res is not None:
            candidates.append(res)
    if not candidates:
        return []

    # Group coarse candidates into distinct orientation peaks
    candidates.sort(key=lambda item: item["score"], reverse=True)
    families: list[dict[str, Any]] = []
    for cand in candidates:
        if any(_axial_difference_deg(cand["angle_deg"], f["angle_deg"]) <= orientation_tolerance_deg * 2.0 for f in families):
            continue
        # Refine peak at 0.1 deg resolution
        best = cand
        for delta in range(-10, 11):
            refined = _cluster_for_angle((cand["angle_deg"] + delta * 0.1) % 180.0)
            if refined is not None and refined["score"] > best["score"]:
                best = refined
        families.append(best)
    families.sort(key=lambda item: item["score"], reverse=True)
    return families


def _build_evidence_objects(record: dict[str, Any]) -> list[EndpointEvidence]:
    items: list[EndpointEvidence] = []
    obs_id = str(record.get("observation_id", ""))
    ts = int(record.get("timestamp_ns", 0))
    for item in record.get("endpoint_classifications", []):
        if item.get("endpoint_class") != "physical_endpoint":
            continue
        try:
            items.append(
                EndpointEvidence(
                    endpoint_class=str(item["endpoint_class"]),
                    status=str(item["status"]),
                    uncertainty_1sigma_m=float(item["uncertainty_1sigma_m"]),
                    source_observation_id=obs_id,
                    timestamp_ns=ts,
                    pixel_uv=tuple(int(v) for v in item["pixel_uv"]),
                    depth_m=float(item["depth_m"]),
                    odom_xyz_m=tuple(float(v) for v in item["odom_xyz_m"]),
                    tf_lookup_stamp_ns=int(item["tf_lookup_stamp_ns"]),
                    camera_info_stamp_ns=int(item["camera_info_stamp_ns"]),
                    visibility=str(item["visibility"]),
                    boundary_pair=dict(item["boundary_pair"]),
                    image_border_clearance_px=min(
                        int(item["pixel_uv"][0]),
                        int(item["pixel_uv"][1]),
                        int(item["boundary_pair"]["image_width_px"]) - 1 - int(item["pixel_uv"][0]),
                        int(item["boundary_pair"]["image_height_px"]) - 1 - int(item["pixel_uv"][1]),
                    ),
                    which=str(item["which"]),
                    camera_odom_xyz_m=tuple(float(v) for v in item["camera_odom_xyz_m"]) if item.get("camera_odom_xyz_m") else None,
                    outside_odom_xyz_m=tuple(float(v) for v in item["outside_odom_xyz_m"]) if item.get("outside_odom_xyz_m") else None,
                    mask_source=item.get("mask_source"),
                    inside_is_target=item.get("inside_is_target"),
                    outside_is_target=item.get("outside_is_target"),
                )
            )
        except Exception:
            continue
    return items


def _extract_trajectory_summary(odom_poses: list[dict[str, float]] | None) -> dict[str, Any]:
    """Summarize local odometry motion and dominant straight-pass compass bearing."""
    if not odom_poses:
        return {"pose_count": 0, "travel_m": 0.0, "dominant_segment_bearing_deg": None}
    xs = [float(p["x_m"]) for p in odom_poses]
    ys = [float(p["y_m"]) for p in odom_poses]
    travel_m = sum(math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(len(xs) - 1))
    # Accumulate ~1.0 m straight-ish chords for dominant pass bearing in [0, 180) deg CW from +Y.
    chord_bearings: list[tuple[float, float]] = []
    anchor_x, anchor_y = xs[0], ys[0]
    for x, y in zip(xs[1:], ys[1:]):
        dist = math.hypot(x - anchor_x, y - anchor_y)
        if dist >= 1.0:
            bearing = math.degrees(math.atan2(x - anchor_x, y - anchor_y)) % 180.0
            chord_bearings.append((bearing, dist))
            anchor_x, anchor_y = x, y
    dominant_bearing: float | None = None
    if chord_bearings:
        best_score = -1.0
        for deg in range(180):
            score = sum(w for b, w in chord_bearings if _axial_difference_deg(b, float(deg)) <= 7.5)
            if score > best_score:
                best_score = score
                dominant_bearing = float(deg)
    return {
        "pose_count": len(odom_poses),
        "travel_m": float(travel_m),
        "start_xy_m": [xs[0], ys[0]],
        "end_xy_m": [xs[-1], ys[-1]],
        "net_displacement_m": float(math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])),
        "bbox_xy_m": [min(xs), min(ys), max(xs), max(ys)],
        "dominant_segment_bearing_deg": dominant_bearing,
    }


def _partial_estimates_payload(
    *,
    traj_summary: dict[str, Any],
    orientation_families: list[dict[str, Any]] | None = None,
    row_direction_deg: float | None = None,
    direction_spread_deg: float | None = None,
    direction_status: str = "missing",
    walls: list[dict[str, Any]] | None = None,
    spacings: list[float] | None = None,
    common_lo: float | None = None,
    common_hi: float | None = None,
    clearance_m: float = 0.30,
    irregular_spacing: bool = False,
) -> dict[str, Any]:
    """Package partial data-derived estimates preserved on geometric abstention."""
    top_fam = (orientation_families or [None])[0]
    eff_dir = row_direction_deg if row_direction_deg is not None else (top_fam["angle_deg"] if top_fam else None)
    eff_spread = (
        direction_spread_deg
        if direction_spread_deg is not None
        else (top_fam["angular_spread_deg"] if top_fam else None)
    )
    eff_dir_status = (
        direction_status
        if row_direction_deg is not None
        else ("inferred" if top_fam is not None else "missing")
    )
    spacings_list = list(spacings or [])
    min_navigable = 2.0 * float(clearance_m) + 0.10
    navigable_spacings = [float(s) for s in spacings_list if float(s) > min_navigable]
    spacing_mean = statistics.mean(spacings_list) if spacings_list else None
    spacing_median = statistics.median(spacings_list) if spacings_list else None
    spacing_rms = (
        math.sqrt(sum((s - spacing_mean) ** 2 for s in spacings_list) / len(spacings_list))
        if spacings_list and spacing_mean is not None
        else None
    )
    spacing_mad = (
        statistics.median(abs(s - spacing_median) for s in spacings_list)
        if len(spacings_list) >= 2 and spacing_median is not None
        else (0.0 if spacings_list else None)
    )
    walls_list = sorted(list(walls or []), key=lambda w: float(w["offset_m"]))
    navigable_lane_offsets = [
        0.5 * (float(a["offset_m"]) + float(b["offset_m"]))
        for a, b in zip(walls_list, walls_list[1:])
        if float(b["offset_m"]) - float(a["offset_m"]) > min_navigable
    ]
    union_ext = (
        [min(float(w["s_interval_m"][0]) for w in walls_list), max(float(w["s_interval_m"][1]) for w in walls_list)]
        if walls_list
        else None
    )
    common_ext = (
        [float(common_lo), float(common_hi)]
        if common_lo is not None and common_hi is not None
        else None
    )
    return {
        "trajectory_summary": traj_summary,
        "row_direction": {
            "value_deg": float(eff_dir) if eff_dir is not None else None,
            "uncertainty_deg": float(eff_spread) if eff_spread is not None else None,
            "status": eff_dir_status,
        },
        "orientation_families_top": list((orientation_families or [])[:5]),
        "wall_candidates": walls_list,
        "wall_count": len(walls_list),
        "lane_count_from_walls": max(0, len(walls_list) - 1),
        "navigable_lane_count": len(navigable_spacings),
        "navigable_lane_offsets_m": navigable_lane_offsets,
        "subnavigable_gap_count": len(spacings_list) - len(navigable_spacings),
        "spacings_m": spacings_list,
        "navigable_spacings_m": navigable_spacings,
        "irregular_spacing_detected": bool(irregular_spacing),
        "spacing_mean_m": float(spacing_mean) if spacing_mean is not None else None,
        "spacing_median_m": float(spacing_median) if spacing_median is not None else None,
        "spacing_rms_m": float(spacing_rms) if spacing_rms is not None else None,
        "spacing_mad_m": float(spacing_mad) if spacing_mad is not None else None,
        "longitudinal_union_extent_m": union_ext,
        "common_longitudinal_extent_m": common_ext,
    }


def _associate_physical_walls(
    enriched: list[dict[str, Any]],
    *,
    offset_gap: float,
    min_obs_wall: int,
    rel_prom_min: float = 0.50,
) -> tuple[list[tuple[dict[str, float], list[dict[str, Any]], list[float]]], dict[str, Any]]:
    """Associate RGB-D line observations to physical walls via frame-deduplicated 1D KDE mode seeking."""
    bandwidth_m = max(0.05, 0.40 * offset_gap)
    min_unique_frames = max(1, min(min_obs_wall, max(2, min_obs_wall // 2)))
    base_diag: dict[str, Any] = {
        "method": "frame_deduplicated_1d_kde_peak_valley",
        "bandwidth_m": float(bandwidth_m),
        "relative_prominence_threshold": float(rel_prom_min),
        "min_unique_frames_per_wall": int(min_unique_frames),
        "raw_peak_count": 0,
        "prominent_peak_count": 0,
        "rejected_weak_peaks": 0,
        "rejected_low_support_peaks": 0,
        "duplicate_downweighted_observations": 0,
        "clutter_observations_filtered": 0,
        "kept_candidate_groups": 0,
    }
    if len(enriched) < min_obs_wall:
        return [], base_diag

    # 1. Down-weight multiple observations from the same frame falling in the same wall band.
    frame_keys = [
        int(it["record"]["frame_index"]) if "frame_index" in it["record"] else i
        for i, it in enumerate(enriched)
    ]
    by_frame: dict[int, list[tuple[int, float]]] = defaultdict(list)
    for idx, (it, fkey) in enumerate(zip(enriched, frame_keys)):
        by_frame[fkey].append((idx, float(it["offset_m"])))

    weights = [1.0] * len(enriched)
    for items in by_frame.values():
        if len(items) <= 1:
            continue
        for idx_i, off_i in items:
            neighbors = sum(1 for _, off_j in items if abs(off_j - off_i) <= offset_gap)
            weights[idx_i] = 1.0 / max(1, neighbors)
    dup_downweighted = sum(1 for w in weights if w < 0.999)

    # 2. Evaluate O(N) Gaussian KDE over a bounded +/-4*h stencil.
    offs = [float(it["offset_m"]) for it in enriched]
    step = min(0.02, bandwidth_m / 5.0)
    lo = math.floor(min(offs) / step) * step - 3.0 * bandwidth_m
    hi = math.ceil(max(offs) / step) * step + 3.0 * bandwidth_m
    n_grid = max(3, int(round((hi - lo) / step)) + 1)
    grid = [lo + i * step for i in range(n_grid)]
    kde = [0.0] * n_grid
    inv_norm = 1.0 / (bandwidth_m * math.sqrt(2.0 * math.pi))
    half_win = int(math.ceil(4.0 * bandwidth_m / step))
    for off, w in zip(offs, weights):
        center = int(round((off - lo) / step))
        i0 = max(0, center - half_win)
        i1 = min(n_grid - 1, center + half_win)
        for i in range(i0, i1 + 1):
            z = (grid[i] - off) / bandwidth_m
            kde[i] += w * math.exp(-0.5 * z * z)
    for i in range(n_grid):
        kde[i] *= inv_norm

    # 3. Extract plateau local maxima and filter by topological prominence (deterministic index tie-break).
    raw_peaks: list[tuple[int, int]] = []
    i = 1
    while i < n_grid - 1:
        if kde[i] > kde[i - 1]:
            r = i
            while r + 1 < n_grid and kde[r + 1] == kde[i]:
                r += 1
            if r < n_grid - 1 and kde[r] > kde[r + 1]:
                raw_peaks.append((i, r))
            i = r + 1
        else:
            i += 1

    peak_info: list[dict[str, float]] = []
    for left_i, right_i in raw_peaks:
        mid_idx = (left_i + right_i) // 2
        val = kde[left_i]
        l_min = val
        for j in range(left_i - 1, -1, -1):
            if kde[j] < l_min:
                l_min = kde[j]
            if (kde[j], j) > (val, mid_idx):
                break
        r_min = val
        for j in range(right_i + 1, n_grid):
            if kde[j] < r_min:
                r_min = kde[j]
            if (kde[j], j) > (val, mid_idx):
                break
        ref_col = max(l_min, r_min)
        prom = val - ref_col
        rel_prom = prom / max(val, 1e-12)
        peak_info.append({
            "idx": float(mid_idx),
            "n": float(0.5 * (grid[left_i] + grid[right_i])),
            "kde": float(val),
            "prom": float(prom),
            "rel_prom": float(rel_prom),
        })

    kept_peaks = [p for p in peak_info if p["rel_prom"] >= rel_prom_min]
    kept_peaks.sort(key=lambda p: p["n"])
    if not kept_peaks:
        base_diag.update({
            "raw_peak_count": len(raw_peaks),
            "rejected_weak_peaks": len(raw_peaks),
            "duplicate_downweighted_observations": dup_downweighted,
            "clutter_observations_filtered": len(enriched),
        })
        return [], base_diag

    # 4. Compute exact density valleys between adjacent kept peaks and assign bounded basins.
    valleys = []
    for a, b in zip(kept_peaks, kept_peaks[1:]):
        v_idx = min(range(int(a["idx"]), int(b["idx"]) + 1), key=lambda k: kde[k])
        valleys.append(float(grid[v_idx]))

    basins: list[list[tuple[dict[str, Any], float, int]]] = [[] for _ in kept_peaks]
    clutter_filtered = 0
    for it, w, fkey in zip(enriched, weights, frame_keys):
        x = float(it["offset_m"])
        b_idx = 0
        while b_idx < len(valleys) and x > valleys[b_idx]:
            b_idx += 1
        if abs(x - kept_peaks[b_idx]["n"]) <= offset_gap:
            basins[b_idx].append((it, w, fkey))
        else:
            clutter_filtered += 1

    # 5. Filter by multi-observation and multi-frame support.
    kept_groups: list[tuple[dict[str, float], list[dict[str, Any]], list[float]]] = []
    rejected_low_support = 0
    for pk, grp_items in zip(kept_peaks, basins):
        u_frames = len({fkey for _, _, fkey in grp_items})
        if len(grp_items) < min_obs_wall or u_frames < min_unique_frames:
            rejected_low_support += 1
            continue
        kept_groups.append((pk, [it for it, _, _ in grp_items], [w for _, w, _ in grp_items]))

    base_diag.update({
        "raw_peak_count": len(raw_peaks),
        "prominent_peak_count": len(kept_peaks),
        "rejected_weak_peaks": len(raw_peaks) - len(kept_peaks),
        "rejected_low_support_peaks": rejected_low_support,
        "duplicate_downweighted_observations": dup_downweighted,
        "clutter_observations_filtered": clutter_filtered,
        "kept_candidate_groups": len(kept_groups),
    })
    return kept_groups, base_diag


def _configured_planner_parameters(planner_cfg: dict[str, Any]) -> dict[str, Any]:
    return {
        "clearance_m": parameter_record(float(planner_cfg.get("clearance_m", 0.30)), "configured", "configuration.planner.clearance_m"),
        "headland_m": parameter_record(float(planner_cfg.get("headland_m", 0.50)), "configured", "configuration.planner.headland_m"),
        "point_spacing_m": parameter_record(float(planner_cfg.get("point_spacing_m", 0.50)), "configured", "configuration.planner.point_spacing_m"),
        "lateral_field_margin_m": parameter_record(float(planner_cfg.get("lateral_field_margin_m", 0.75)), "configured", "configuration.planner.lateral_field_margin_m"),
        "robot_kind": parameter_record(str(planner_cfg.get("robot_kind", "differential")), "configured", "configuration.planner.robot_kind"),
        "wheelbase_m": parameter_record(float(planner_cfg.get("wheelbase_m", 1.0)), "configured", "configuration.planner.wheelbase_m"),
        "max_steering_deg": parameter_record(float(planner_cfg.get("max_steering_deg", 35.0)), "configured", "configuration.planner.max_steering_deg"),
        "start_corner": parameter_record(str(planner_cfg.get("start_corner", "se")), "configured", "configuration.planner.start_corner"),
    }


def _clipped_common_intervals_and_longest(
    walls: list[dict[str, Any]],
) -> tuple[float, float, float, list[list[float]], float, list[float], float, bool]:
    """Intersect observed coverage intervals across walls and extract longest contiguous support."""
    common_lo = max(float(w["s_interval_m"][0]) for w in walls)
    common_hi = min(float(w["s_interval_m"][1]) for w in walls)
    common_span = float(common_hi - common_lo)

    raw_common = tuple((float(a), float(b)) for a, b in walls[0].get("observed_coverage_intervals_m") or [])
    for wall in walls[1:]:
        raw_common = _intersect_interval_sets(
            raw_common,
            [(float(a), float(b)) for a, b in wall.get("observed_coverage_intervals_m") or []],
        )

    clipped: list[list[float]] = []
    if common_hi > common_lo:
        for a, b in raw_common:
            ca = max(common_lo, float(a))
            cb = min(common_hi, float(b))
            if cb > ca + 1e-6:
                clipped.append([float(ca), float(cb)])
    elif raw_common:
        for a, b in raw_common:
            if float(b) > float(a) + 1e-6:
                clipped.append([float(a), float(b)])

    common_observed_span_m = sum(max(0.0, iv[1] - iv[0]) for iv in clipped)
    if clipped:
        best_iv = max(clipped, key=lambda iv: (iv[1] - iv[0], -abs(iv[0])))
        longest_extent = [float(best_iv[0]), float(best_iv[1])]
        longest_span_m = float(best_iv[1] - best_iv[0])
    else:
        longest_extent = [float(common_lo), float(common_lo)]
        longest_span_m = 0.0

    fragmented = (
        len(clipped) > 1
        or (bool(clipped) and (common_span - longest_span_m) > 0.25)
        or (not clipped and common_span > 0.0)
    )
    return (
        common_lo,
        common_hi,
        common_span,
        clipped,
        float(common_observed_span_m),
        longest_extent,
        longest_span_m,
        bool(fragmented),
    )


def _extract_dominant_regular_wall_pattern(
    walls: list[dict[str, Any]],
    *,
    equal_spacing_tol_m: float,
    min_navigable_spacing_m: float,
    min_common_span_m: float,
    min_dominant_weight_fraction: float = 0.80,
    max_outlier_relative_weight: float = 0.35,
) -> dict[str, Any] | None:
    """Recover a dominant regularly spaced >=3-wall subset when weak outliers break uniformity."""
    n = len(walls)
    if n < 4:
        return None
    total_weight = sum(max(0.0, float(w.get("effective_frame_weight", 0.0))) for w in walls)
    if total_weight <= 1e-9:
        return None
    max_weight = max(float(w.get("effective_frame_weight", 0.0)) for w in walls)

    candidate_index_sets: set[tuple[int, ...]] = set()
    for i in range(n):
        for j in range(i + 3, n + 1):
            if j - i < n:
                candidate_index_sets.add(tuple(range(i, j)))

    weak_indices = [
        idx
        for idx, _w in sorted(
            (
                (i, float(w.get("effective_frame_weight", 0.0)))
                for i, w in enumerate(walls)
                if float(w.get("effective_frame_weight", 0.0))
                <= float(max_outlier_relative_weight) * max_weight + 1e-9
            ),
            key=lambda item: item[1],
        )[:8]
    ]
    if weak_indices:
        all_idx = set(range(n))
        for r in range(1, min(len(weak_indices), n - 3) + 1):
            for drop_tuple in combinations(weak_indices, r):
                kept = tuple(sorted(all_idx - set(drop_tuple)))
                if len(kept) >= 3:
                    candidate_index_sets.add(kept)

    best_choice: dict[str, Any] | None = None
    best_rank: tuple[int, float, float, float] | None = None

    for kept_idx in sorted(candidate_index_sets):
        kept = [walls[i] for i in kept_idx]
        excluded = [walls[i] for i in range(n) if i not in kept_idx]
        if not excluded:
            continue

        kept_weights = [max(0.0, float(w.get("effective_frame_weight", 0.0))) for w in kept]
        kept_weight_sum = sum(kept_weights)
        weight_frac = kept_weight_sum / total_weight
        if weight_frac + 1e-9 < float(min_dominant_weight_fraction):
            continue

        median_kept_w = float(statistics.median(kept_weights))
        if median_kept_w <= 1e-9:
            continue
        if any(
            float(w.get("effective_frame_weight", 0.0))
            > float(max_outlier_relative_weight) * median_kept_w + 1e-9
            for w in excluded
        ):
            continue

        sub_spacings = [float(b["offset_m"] - a["offset_m"]) for a, b in zip(kept, kept[1:])]
        if any(s <= float(min_navigable_spacing_m) for s in sub_spacings):
            continue
        sub_mean = statistics.mean(sub_spacings)
        if max(abs(s - sub_mean) for s in sub_spacings) > float(equal_spacing_tol_m):
            continue
        sub_rms = math.sqrt(sum((s - sub_mean) ** 2 for s in sub_spacings) / len(sub_spacings))

        c_lo, c_hi, c_span, _clipped, _obs_sum, _long_ext, long_span_m, _frag = (
            _clipped_common_intervals_and_longest(kept)
        )
        if c_span < float(min_common_span_m) or long_span_m < float(min_common_span_m):
            continue

        rank = (len(kept), float(weight_frac), float(long_span_m), -float(sub_rms))
        if best_rank is None or rank > best_rank:
            best_rank = rank
            kept_copies = [deepcopy(w) for w in kept]
            for new_i, w in enumerate(kept_copies):
                w["wall_index"] = new_i
            excluded_copies = []
            for ex in excluded:
                ex_c = deepcopy(ex)
                ex_w = float(ex_c.get("effective_frame_weight", 0.0))
                ex_c["exclusion_reason"] = "outlier_outside_dominant_regular_pattern"
                ex_c["obstacle_type"] = "excluded_parallel_structure"
                ex_c["relative_weight_to_dominant_median"] = float(ex_w / median_kept_w)
                excluded_copies.append(ex_c)
            best_choice = {
                "kept_walls": kept_copies,
                "excluded_walls": excluded_copies,
                "metadata": {
                    "extracted": True,
                    "original_wall_count": n,
                    "kept_wall_count": len(kept_copies),
                    "excluded_wall_count": len(excluded_copies),
                    "dominant_weight_fraction": float(weight_frac),
                    "dominant_median_wall_weight": float(median_kept_w),
                    "excluded_max_relative_weight": float(
                        max(ex["relative_weight_to_dominant_median"] for ex in excluded_copies)
                    ),
                    "kept_spacings_m": [float(s) for s in sub_spacings],
                    "spacing_rms_m": float(sub_rms),
                    "longest_contiguous_observed_span_m": float(long_span_m),
                    "dominant_common_extent_m": [float(c_lo), float(c_hi)],
                },
            }

    return best_choice


def build_manual_confirmation_requirements(
    *,
    geometry_model: dict[str, Any] | None = None,
    headland_m: float | None = None,
    headland_provenance: str = "configured",
    parameter_entries: dict[str, Any] | None = None,
    excluded_obstacle_structures: list[dict[str, Any]] | None = None,
) -> list[dict[str, Any]]:
    """List unobserved, uncorroborated, inferred, or obstacle items requiring operator confirmation."""
    gm = geometry_model if isinstance(geometry_model, dict) else {}
    entries = parameter_entries if isinstance(parameter_entries, dict) else {}
    items: list[dict[str, Any]] = []

    hl_entry = entries.get("headland_m") or {}
    hl_prov = str(hl_entry.get("final_provenance", headland_provenance))
    hl_val = hl_entry.get("final_value", headland_m)
    if hl_prov != "manual":
        items.append({
            "item": "headland_m",
            "status": hl_prov,
            "current_value": float(hl_val) if hl_val is not None else None,
            "units": "m",
            "reason": "Phase 2 RGB-D perception does not verify free turning headland depth beyond crop rows.",
            "action_required": "Verify physical headland turning clearance in the field or enter measured headland_m.",
        })

    fragmented = bool(gm.get("fragmented_longitudinal_coverage", False))
    all_obs = bool(gm.get("endpoints_all_observed", False)) and not fragmented
    if gm and not all_obs:
        items.append({
            "item": "row_endpoints",
            "status": "fragmented_clipped" if fragmented else "inferred",
            "current_value": gm.get("common_longitudinal_extent_m"),
            "units": "m",
            "reason": (
                "Shared wall observations were longitudinally fragmented; navigable extent was clipped to the longest contiguous observed interval."
                if fragmented
                else "One or more crop wall endpoints are segmentation/image boundaries rather than physically observed row terminals."
            ),
            "action_required": "Confirm row start/end positions on the map before field execution.",
        })

    sp_entry_prov = str((entries.get("row_spacing_m") or {}).get("final_provenance", ""))
    if (
        gm
        and gm.get("row_spacing_m") is not None
        and sp_entry_prov not in {"assumed", "missing"}
        and not bool(gm.get("spacing_corroborated_multi_gap", int(gm.get("wall_count", 0)) >= 3))
    ):
        items.append({
            "item": "row_spacing_m",
            "status": "single_gap_uncorroborated",
            "current_value": gm.get("row_spacing_m"),
            "units": "m",
            "reason": "Only 2 parallel walls (1 inter-row gap) were observed; regularity could not be corroborated across multiple corridors.",
            "action_required": "Verify physical inter-row spacing and confirm adjacent corridors.",
        })

    for name, entry in entries.items():
        if name == "headland_m" or not entry.get("mandatory"):
            continue
        prov = str(entry.get("final_provenance", ""))
        if prov in {"assumed", "missing"}:
            items.append({
                "item": str(name),
                "status": prov,
                "current_value": entry.get("final_value"),
                "units": entry.get("units"),
                "reason": (
                    (entry.get("assumption_record") or {}).get("why_not_estimated_automatically")
                    or f"Parameter {name} was {prov} and not automatically verified."
                ),
                "action_required": f"Confirm or override {name} manually in the Field Survey UI.",
            })

    obs_list = (
        excluded_obstacle_structures
        if excluded_obstacle_structures is not None
        else (gm.get("excluded_obstacle_structures") or [])
    )
    if obs_list:
        items.append({
            "item": "excluded_obstacle_structures",
            "status": "detected_outlier_kept_as_obstacle",
            "current_value": [
                {
                    "wall_index": o.get("wall_index"),
                    "offset_m": o.get("offset_m"),
                    "length_m": o.get("length_m"),
                    "exclusion_reason": o.get("exclusion_reason"),
                }
                for o in obs_list
            ],
            "units": "m",
            "reason": (
                f"{len(obs_list)} parallel cluster(s) fell outside the dominant regularly spaced row pattern "
                "and are retained as collision-clearance obstacles."
            ),
            "action_required": "Inspect flagged outlier structure(s) on map/top-down plot to confirm whether they are physical obstacles.",
        })

    return items


def estimate_field_geometry(
    frame_processing: dict[str, Any],
    *,
    config: dict[str, Any],
    observations_jsonl: Path | None = None,
    observations_points: dict[str, list[tuple[float, float, float]]] | None = None,
    odom_poses: list[dict[str, float]] | None = None,
) -> dict[str, Any]:
    """Reconstruct parallel crop walls and uncertainties in local metric odom coordinates."""
    recon_cfg = config.get("reconstruction", {})
    planner_cfg = config.get("planner", {})

    raw_records = frame_processing.get("observation_records", [])
    obs_points_map = (
        observations_points
        if observations_points is not None
        else _load_observations_points(observations_jsonl)
    )

    orientation_tol = float(recon_cfg.get("orientation_tolerance_deg", 5.0))
    offset_gap = float(recon_cfg.get("offset_cluster_gap_m", 0.30))
    min_obs_wall = int(recon_cfg.get("minimum_observations_per_wall", 10))
    min_wall_span_m = float(recon_cfg.get("minimum_wall_span_m", 0.8))
    min_common_span_m = float(recon_cfg.get("minimum_common_span_m", 0.8))
    min_contiguous_span_m = float(recon_cfg.get("minimum_contiguous_common_span_m", min_common_span_m))
    equal_spacing_tol_m = float(recon_cfg.get("equal_spacing_tolerance_m", 0.25))
    min_dominant_weight_fraction = float(recon_cfg.get("dominant_pattern_min_weight_fraction", 0.80))
    max_outlier_relative_weight = float(recon_cfg.get("dominant_pattern_max_outlier_relative_weight", 0.35))
    min_survey_travel_m = float(recon_cfg.get("minimum_survey_travel_m", 0.5))
    endpoint_cand_tol_m = float(recon_cfg.get("endpoint_candidate_tolerance_m", 0.15))
    endpoint_cons_tol_m = float(recon_cfg.get("endpoint_group_gap_m", 0.10))
    max_unobserved_gap_m = float(recon_cfg.get("max_unobserved_gap_m", 0.75))

    configured_params = _configured_planner_parameters(planner_cfg)
    base_params = lambda det=None, inf=None, cfg=None: {
        "detected": det or {},
        "inferred": inf or {},
        "configured": cfg if cfg is not None else dict(configured_params),
    }

    clearance_m = float(planner_cfg.get("clearance_m", 0.30))
    traj_summary = _extract_trajectory_summary(odom_poses)
    survey_travel_m = None
    if odom_poses and len(odom_poses) >= 2:
        survey_travel_m = traj_summary["travel_m"]

    base_diagnostics: dict[str, Any] = {
        "total_line_observations": len(raw_records),
        "survey_travel_m": survey_travel_m,
        "minimum_survey_travel_m": min_survey_travel_m,
    }

    if survey_travel_m is not None and survey_travel_m < min_survey_travel_m:
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": (
                f"Robot survey travel ({survey_travel_m:.4f} m) is below the minimum "
                f"{min_survey_travel_m:.2f} m required to observe field rows."
            ),
            "diagnostics": base_diagnostics,
            "parameters_by_status": base_params(),
            "partial_estimates": _partial_estimates_payload(
                traj_summary=traj_summary,
                clearance_m=clearance_m,
            ),
        }

    configured_axis = recon_cfg.get("row_direction_deg")
    axis_is_auto = configured_axis is None or str(configured_axis).strip().lower() == "auto"

    families = _discover_orientation_families(
        raw_records,
        orientation_tolerance_deg=orientation_tol,
        offset_cluster_gap_m=offset_gap,
        minimum_observations_per_wall=min_obs_wall,
        min_wall_span_m=min_wall_span_m,
        obs_points_map=obs_points_map,
        max_unobserved_gap_m=max_unobserved_gap_m,
    )
    base_diagnostics["orientation_families"] = families

    if axis_is_auto:
        if not families:
            return {
                "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
                "reason": "No parallel multi-wall orientation family met minimum observation and span thresholds.",
                "diagnostics": base_diagnostics,
                "parameters_by_status": base_params(),
                "partial_estimates": _partial_estimates_payload(
                    traj_summary=traj_summary,
                    orientation_families=families,
                    clearance_m=clearance_m,
                ),
            }
        if len(families) >= 2:
            top, second = families[0], families[1]
            if top["quality_score"] > 0.0 and second["quality_score"] >= 0.90 * top["quality_score"]:
                return {
                    "status": "ABSTAINED_ORIENTATION_AMBIGUOUS",
                    "reason": (
                        f"Competing orientation families at {top['angle_deg']:.1f} deg "
                        f"(quality={top['quality_score']:.1f}, {top['observation_count']} obs) and "
                        f"{second['angle_deg']:.1f} deg "
                        f"(quality={second['quality_score']:.1f}, {second['observation_count']} obs) "
                        f"are within ambiguity margin."
                    ),
                    "diagnostics": base_diagnostics,
                    "parameters_by_status": base_params(),
                    "partial_estimates": _partial_estimates_payload(
                        traj_summary=traj_summary,
                        orientation_families=families,
                        row_direction_deg=float(top["angle_deg"]),
                        direction_spread_deg=float(top["angular_spread_deg"]),
                        direction_status="inferred",
                        clearance_m=clearance_m,
                    ),
                }
        row_direction_deg = float(families[0]["angle_deg"])
        direction_spread_deg = float(families[0]["angular_spread_deg"])
        direction_status = "detected"
    else:
        row_direction_deg = float(configured_axis) % 180.0
        direction_spread_deg = None
        direction_status = "configured"
        configured_params["row_direction_deg"] = parameter_record(
            float(row_direction_deg),
            "configured",
            "configuration.reconstruction.row_direction_deg",
        )

    selected = [
        r for r in raw_records
        if _axial_difference_deg(float(r["direction_deg_local_odom"]), row_direction_deg) <= orientation_tol
    ]
    if len(selected) < min_obs_wall * 2:
        det_partial = {}
        if direction_status == "detected":
            det_partial["row_direction_deg"] = parameter_record(
                float(row_direction_deg),
                "detected",
                "data-driven parallel wall orientation consensus",
                method="angular consensus over RGB-D line segments",
                uncertainty=float(direction_spread_deg or 0.0),
            )
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": f"Only {len(selected)} observations match row direction {row_direction_deg:.2f} deg.",
            "diagnostics": base_diagnostics,
            "parameters_by_status": base_params(det=det_partial),
            "partial_estimates": _partial_estimates_payload(
                traj_summary=traj_summary,
                orientation_families=families,
                row_direction_deg=row_direction_deg,
                direction_spread_deg=direction_spread_deg,
                direction_status=direction_status,
                clearance_m=clearance_m,
            ),
        }

    along, normal = row_basis(row_direction_deg)

    enriched = []
    for r in selected:
        pts = _extract_observation_points(r, obs_points_map)
        if not pts:
            continue
        offsets = [_point_projection(p, normal) for p in pts]
        alongs = [_point_projection(p, along) for p in pts]
        enriched.append({
            "record": r,
            "points": pts,
            "offset_m": statistics.median(offsets),
            "s_min": min(alongs),
            "s_max": max(alongs),
        })

    associated_groups, assoc_diag = _associate_physical_walls(
        enriched,
        offset_gap=offset_gap,
        min_obs_wall=min_obs_wall,
    )

    walls: list[dict[str, Any]] = []
    for pk, grp, grp_weights in associated_groups:
        all_pts = [p for item in grp for p in item["points"]]
        all_s = [_point_projection(p, along) for p in all_pts]
        all_n = [_point_projection(p, normal) for p in all_pts]
        s_lo, s_hi = _percentile(all_s, 0.01), _percentile(all_s, 0.99)
        if s_hi - s_lo < min_wall_span_m:
            continue
        offset_med = statistics.median(all_n)
        offset_mad = statistics.median(abs(v - offset_med) for v in all_n)
        coverage = _merge_intervals(
            _point_coverage_intervals(all_pts, along, max_unobserved_gap_m),
            max_unobserved_gap_m,
        )
        evidence_items = [
            ev
            for item in grp
            for ev in _build_evidence_objects(item["record"])
        ]
        start_claim = _classified_endpoint_claim(
            evidence_items,
            along,
            normal,
            offset_med,
            min(all_s),
            -1.0,
            endpoint_cand_tol_m,
            endpoint_cons_tol_m,
        ) if evidence_items else None
        end_claim = _classified_endpoint_claim(
            evidence_items,
            along,
            normal,
            offset_med,
            max(all_s),
            1.0,
            endpoint_cand_tol_m,
            endpoint_cons_tol_m,
        ) if evidence_items else None

        start_s = float(start_claim["s_m"]) if start_claim else float(s_lo)
        end_s = float(end_claim["s_m"]) if end_claim else float(s_hi)
        start_status = "observed" if start_claim else "inferred"
        end_status = "observed" if end_claim else "inferred"
        start_sigma = float(start_claim["sigma_m"]) if start_claim else None
        end_sigma = float(end_claim["sigma_m"]) if end_claim else None
        length_m = max(0.0, end_s - start_s)
        covered_len_m = sum(max(0.0, float(hi - lo)) for lo, hi in coverage)
        covered_fraction = min(1.0, covered_len_m / length_m) if length_m > 1e-9 else 0.0
        terminal_counts = dict(
            Counter(
                str(c.get("endpoint_class", "unknown"))
                for item in grp
                for c in item["record"].get("endpoint_classifications", [])
            )
        )
        start_xy = list(point_from_row_coordinates(start_s, offset_med, row_direction_deg))
        end_xy = list(point_from_row_coordinates(end_s, offset_med, row_direction_deg))
        residuals = [abs(_point_projection(p, normal) - offset_med) for p in all_pts]
        rmse = math.sqrt(sum(v * v for v in residuals) / len(residuals))
        u_frames = len({
            int(item["record"]["frame_index"]) if "frame_index" in item["record"] else i
            for i, item in enumerate(grp)
        })
        walls.append({
            "wall_index": len(walls),
            "offset_m": float(offset_med),
            "offset_mad_m": float(offset_mad),
            "peak_offset_m": float(pk["n"]),
            "peak_relative_prominence": float(pk["rel_prom"]),
            "effective_frame_weight": float(sum(grp_weights)),
            "s_interval_m": [start_s, end_s],
            "robust_s_interval_m": [float(s_lo), float(s_hi)],
            "length_m": float(length_m),
            "endpoints_xy_odom_m": [start_xy, end_xy],
            "endpoint_status": [start_status, end_status],
            "endpoint_uncertainty_1sigma_m": [start_sigma, end_sigma],
            "observation_count": len(grp),
            "unique_frame_count": u_frames,
            "line_rmse_m": float(rmse),
            "observed_coverage_intervals_m": [[float(lo), float(hi)] for lo, hi in coverage],
            "observed_coverage_fraction": float(covered_fraction),
            "terminal_class_counts": terminal_counts,
        })

    base_diagnostics["wall_association"] = {
        **assoc_diag,
        "kept_wall_count": len(walls),
    }

    if len(walls) < 2:
        det_partial = {}
        if direction_status == "detected":
            det_partial["row_direction_deg"] = parameter_record(
                float(row_direction_deg),
                "detected",
                "data-driven parallel wall orientation consensus",
                method="angular consensus over RGB-D line segments",
                uncertainty=float(direction_spread_deg or 0.0),
            )
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": f"Found only {len(walls)} valid parallel wall(s); need at least 2 walls to form 1 navigation lane.",
            "diagnostics": {**base_diagnostics, "candidate_walls": walls},
            "parameters_by_status": base_params(det=det_partial),
            "partial_estimates": _partial_estimates_payload(
                traj_summary=traj_summary,
                orientation_families=families,
                row_direction_deg=row_direction_deg,
                direction_spread_deg=direction_spread_deg,
                direction_status=direction_status,
                walls=walls,
                clearance_m=clearance_m,
            ),
        }

    walls.sort(key=lambda w: w["offset_m"])
    for idx, w in enumerate(walls):
        w["wall_index"] = idx

    spacings = [float(b["offset_m"] - a["offset_m"]) for a, b in zip(walls, walls[1:])]
    min_navigable = 2.0 * float(clearance_m) + 0.10
    navigable_spacings = [s for s in spacings if s > min_navigable]
    spacing_mean_m = statistics.mean(spacings)
    spacing_median_m = statistics.median(spacings)
    spacing_rms = math.sqrt(sum((s - spacing_mean_m) ** 2 for s in spacings) / len(spacings))
    spacing_mad = (
        statistics.median(abs(s - spacing_median_m) for s in spacings)
        if len(spacings) >= 2
        else 0.0
    )
    irregular_spacing = (
        len(spacings) >= 2
        and max(abs(s - spacing_mean_m) for s in spacings) > equal_spacing_tol_m
    )
    excluded_obstacle_structures: list[dict[str, Any]] = []
    dominant_pattern_extraction: dict[str, Any] = {
        "extracted": False,
        "original_wall_count": len(walls),
        "kept_wall_count": len(walls),
        "excluded_wall_count": 0,
    }
    if irregular_spacing and len(walls) >= 4:
        dom = _extract_dominant_regular_wall_pattern(
            walls,
            equal_spacing_tol_m=equal_spacing_tol_m,
            min_navigable_spacing_m=min_navigable,
            min_common_span_m=min_contiguous_span_m,
            min_dominant_weight_fraction=min_dominant_weight_fraction,
            max_outlier_relative_weight=max_outlier_relative_weight,
        )
        if dom is not None:
            walls = dom["kept_walls"]
            excluded_obstacle_structures = dom["excluded_walls"]
            dominant_pattern_extraction = dom["metadata"]
            spacings = [float(b["offset_m"] - a["offset_m"]) for a, b in zip(walls, walls[1:])]
            navigable_spacings = [s for s in spacings if s > min_navigable]
            spacing_mean_m = statistics.mean(spacings)
            spacing_median_m = statistics.median(spacings)
            spacing_rms = math.sqrt(sum((s - spacing_mean_m) ** 2 for s in spacings) / len(spacings))
            spacing_mad = (
                statistics.median(abs(s - spacing_median_m) for s in spacings)
                if len(spacings) >= 2
                else 0.0
            )
            irregular_spacing = (
                len(spacings) >= 2
                and max(abs(s - spacing_mean_m) for s in spacings) > equal_spacing_tol_m
            )

    spacing_corroborated_multi_gap = len(spacings) >= 2
    if dominant_pattern_extraction.get("extracted"):
        spacing_regularity_status = "dominant_regular_with_outliers_excluded"
    elif spacing_corroborated_multi_gap and not irregular_spacing:
        spacing_regularity_status = "regular_corroborated"
    elif len(spacings) == 1:
        spacing_regularity_status = "single_gap_uncorroborated"
    else:
        spacing_regularity_status = "irregular_unreconciled"
    base_diagnostics["dominant_pattern_extraction"] = dominant_pattern_extraction

    if irregular_spacing:
        rep_spacings = navigable_spacings if navigable_spacings else spacings
        rep_median = statistics.median(rep_spacings)
        rep_mad = (
            statistics.median(abs(s - rep_median) for s in rep_spacings)
            if len(rep_spacings) >= 2
            else 0.0
        )
        row_spacing_m = float(rep_median)
        row_spacing_record = parameter_record(
            float(rep_median),
            "detected",
            "RGB-D wall cluster normal offsets in local odom",
            method="frame-deduplicated KDE wall association + robust median navigable spacing",
            uncertainty=float(rep_mad),
        )
    else:
        row_spacing_m = float(spacing_mean_m)
        row_spacing_record = parameter_record(
            float(row_spacing_m),
            "detected",
            "RGB-D wall cluster normal offsets in local odom",
            method="frame-deduplicated KDE wall association + adjacent differences",
            uncertainty=float(spacing_rms),
        )

    detected_base: dict[str, Any] = {
        "row_spacing_m": row_spacing_record,
        "spacings_m": parameter_record(
            spacings,
            "detected",
            "pairwise gaps between adjacent detected wall clusters",
        ),
        "wall_offsets_m": parameter_record(
            [float(w["offset_m"]) for w in walls],
            "detected",
            "RGB-D wall cluster medians in local odom",
            method="frame-deduplicated 1D KDE mode-seeking association",
            uncertainty=float(max(w["offset_mad_m"] for w in walls)),
        ),
        "wall_count": parameter_record(
            len(walls),
            "detected",
            "repeated parallel RGB-D wall clusters",
        ),
        "wall_lengths_m": parameter_record(
            [float(w["length_m"]) for w in walls],
            "detected",
            "wall spans along detected row direction",
        ),
    }
    if direction_status == "detected":
        detected_base["row_direction_deg"] = parameter_record(
            float(row_direction_deg),
            "detected",
            "data-driven parallel wall orientation consensus",
            method="angular consensus over RGB-D line segments",
            uncertainty=float(direction_spread_deg or 0.0),
        )

    if irregular_spacing:
        return {
            "status": "ABSTAINED_SPACING_INCONSISTENT",
            "reason": (
                f"Detected wall spacings {spacings} deviate beyond {equal_spacing_tol_m:.2f} m "
                "equal-spacing tolerance."
            ),
            "diagnostics": {**base_diagnostics, "walls": walls, "spacings_m": spacings},
            "parameters_by_status": base_params(det=detected_base),
            "partial_estimates": _partial_estimates_payload(
                traj_summary=traj_summary,
                orientation_families=families,
                row_direction_deg=row_direction_deg,
                direction_spread_deg=direction_spread_deg,
                direction_status=direction_status,
                walls=walls,
                spacings=spacings,
                common_lo=max(w["s_interval_m"][0] for w in walls),
                common_hi=min(w["s_interval_m"][1] for w in walls),
                clearance_m=clearance_m,
                irregular_spacing=True,
            ),
        }

    (
        inferred_common_lo,
        inferred_common_hi,
        inferred_common_span_m,
        common_intervals_clipped,
        common_observed_span_m,
        longest_contiguous_extent,
        longest_contiguous_observed_span_m,
        fragmented_longitudinal_coverage,
    ) = _clipped_common_intervals_and_longest(walls)
    common_intervals = tuple((float(iv[0]), float(iv[1])) for iv in common_intervals_clipped)

    if (
        inferred_common_span_m < min_common_span_m
        or longest_contiguous_observed_span_m < min_contiguous_span_m
    ):
        return {
            "status": "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT",
            "reason": (
                f"Common observed span across walls is {inferred_common_span_m:.3f} m "
                f"(longest contiguous observed support={longest_contiguous_observed_span_m:.3f} m; "
                f"thresholds span>={min_common_span_m:.2f} m, contiguous>={min_contiguous_span_m:.2f} m)."
            ),
            "diagnostics": {
                **base_diagnostics,
                "walls": walls,
                "common_span_m": inferred_common_span_m,
                "longest_contiguous_observed_span_m": longest_contiguous_observed_span_m,
                "min_contiguous_common_span_m": min_contiguous_span_m,
                "excluded_obstacle_structures": excluded_obstacle_structures,
                "common_observed_coverage_intervals_m": [[float(a), float(b)] for a, b in common_intervals],
            },
            "parameters_by_status": base_params(det=detected_base),
            "partial_estimates": _partial_estimates_payload(
                traj_summary=traj_summary,
                orientation_families=families,
                row_direction_deg=row_direction_deg,
                direction_spread_deg=direction_spread_deg,
                direction_status=direction_status,
                walls=walls,
                spacings=spacings,
                common_lo=inferred_common_lo,
                common_hi=inferred_common_hi,
                clearance_m=clearance_m,
            ),
        }

    common_lo = float(longest_contiguous_extent[0])
    common_hi = float(longest_contiguous_extent[1])
    common_span = float(longest_contiguous_observed_span_m)

    lane_offsets = [(a["offset_m"] + b["offset_m"]) / 2.0 for a, b in zip(walls, walls[1:])]
    lane_count = len(lane_offsets)
    anchor_s = (common_lo + common_hi) / 2.0
    row_anchor_xy = point_from_row_coordinates(anchor_s, lane_offsets[0], row_direction_deg)

    all_endpoints_observed = (
        all(w["endpoint_status"] == ["observed", "observed"] for w in walls)
        and not fragmented_longitudinal_coverage
    )
    observed_ends = [
        {
            "wall_index": w["wall_index"],
            "which": side,
            "s_m": w["s_interval_m"][pos],
            "sigma_m": w["endpoint_uncertainty_1sigma_m"][pos],
        }
        for w in walls
        for pos, side in ((0, "start"), (1, "end"))
        if w["endpoint_status"][pos] == "observed"
    ]
    if observed_ends:
        detected_base["observed_wall_endpoints"] = {
            "value": observed_ends,
            "status": "detected",
            "source": "repeated multi-view RGB-D terminal depth+mask evidence",
        }
    if all_endpoints_observed:
        detected_base["common_longitudinal_extent_m"] = parameter_record(
            [float(common_lo), float(common_hi)],
            "detected",
            "intersection of directly observed wall extents",
        )

    inferred_params: dict[str, Any] = {
        "lane_count": parameter_record(
            int(lane_count),
            "inferred",
            "derived as detected wall_count - 1",
        ),
        "lane_offsets_m": parameter_record(
            [float(v) for v in lane_offsets],
            "inferred",
            "midpoints between adjacent detected wall offsets",
        ),
        "row_anchor_xy_odom_m": parameter_record(
            [float(row_anchor_xy[0]), float(row_anchor_xy[1])],
            "inferred",
            "midpoint of first inferred navigation lane over common longitudinal extent",
        ),
    }
    if not all_endpoints_observed:
        inferred_params["common_longitudinal_extent_m"] = parameter_record(
            [float(common_lo), float(common_hi)],
            "inferred",
            "intersection of observed/inferred wall extents",
        )

    inferred_ends = [
        {
            "wall_index": w["wall_index"],
            "which": side,
            "s_m": w["s_interval_m"][pos],
            "sigma_m": w["endpoint_uncertainty_1sigma_m"][pos],
        }
        for w in walls
        for pos, side in ((0, "start"), (1, "end"))
        if w["endpoint_status"][pos] != "observed"
    ]
    if inferred_ends:
        inferred_params["inferred_wall_endpoints"] = {
            "value": inferred_ends,
            "status": "inferred",
            "source": "robust 1st-99th percentile of observed RGB-D point coverage along wall",
        }

    observed_sigmas = [
        float(u)
        for w in walls
        for st, u in zip(w["endpoint_status"], w["endpoint_uncertainty_1sigma_m"])
        if st == "observed" and u is not None
    ]
    endpoint_summary = {
        "total_endpoints": 2 * len(walls),
        "observed_endpoints": sum(
            1 for w in walls for st in w["endpoint_status"] if st == "observed"
        ),
        "inferred_endpoints": sum(
            1 for w in walls for st in w["endpoint_status"] if st != "observed"
        ),
        "all_observed": all_endpoints_observed,
        "observed_sigma_min_m": min(observed_sigmas) if observed_sigmas else None,
        "observed_sigma_max_m": max(observed_sigmas) if observed_sigmas else None,
    }

    parameters_by_status = base_params(det=detected_base, inf=inferred_params)
    coord_frame = str(frame_processing.get("odom_frame", "odom"))
    geometry_model = {
        "status": (
            "GEOMETRY_READY_ALL_ENDPOINTS_OBSERVED"
            if all_endpoints_observed
            else "PROVISIONAL_GEOMETRY_WITH_INFERRED_EXTENTS"
        ),
        "coordinate_frame": coord_frame,
        "units": "m",
        "row_direction_deg": float(row_direction_deg),
        "row_direction_uncertainty_deg": (
            float(direction_spread_deg) if direction_spread_deg is not None else None
        ),
        "row_direction_status": direction_status,
        "row_spacing_m": float(row_spacing_m),
        "spacing_median_m": float(spacing_median_m),
        "spacings_m": spacings,
        "spacing_residual_rms_m": float(spacing_rms),
        "spacing_mad_m": float(spacing_mad),
        "irregular_spacing_detected": False,
        "wall_count": len(walls),
        "lane_count": int(lane_count),
        "navigable_lane_count": len(navigable_spacings),
        "lane_offsets_m": [float(v) for v in lane_offsets],
        "common_longitudinal_extent_m": [float(common_lo), float(common_hi)],
        "common_observed_coverage_intervals_m": [[float(a), float(b)] for a, b in common_intervals],
        "common_observed_coverage_span_m": float(common_observed_span_m),
        "row_anchor_xy_odom_m": [float(row_anchor_xy[0]), float(row_anchor_xy[1])],
        "longest_contiguous_observed_span_m": float(longest_contiguous_observed_span_m),
        "inferred_common_longitudinal_extent_m": [float(inferred_common_lo), float(inferred_common_hi)],
        "inferred_common_span_m": float(inferred_common_span_m),
        "fragmented_longitudinal_coverage": bool(fragmented_longitudinal_coverage),
        "spacing_corroborated_multi_gap": bool(spacing_corroborated_multi_gap),
        "spacing_regularity_status": spacing_regularity_status,
        "excluded_obstacle_structures": excluded_obstacle_structures,
        "dominant_pattern_extraction": dominant_pattern_extraction,
        "walls": walls,
        "endpoints_all_observed": all_endpoints_observed,
        "endpoint_evidence_summary": endpoint_summary,
        "parameters_by_status": parameters_by_status,
        "diagnostics": base_diagnostics,
    }
    return {
        "status": "GEOMETRY_READY",
        "geometry_model": geometry_model,
        "diagnostics": base_diagnostics,
        "parameters_by_status": parameters_by_status,
    }


def plan_mission_from_geometry(
    geometry_model: dict[str, Any],
    *,
    config: dict[str, Any],
    overrides: dict[str, Any] | None = None,
    field_extent_reviewed: bool = False,
    field_boundary_xy: list[tuple[float, float]] | None = None,
) -> dict[str, Any]:
    """Generate a local-metric GeoZigZag mission candidate directly from reconstructed field geometry."""
    if not isinstance(geometry_model, dict) or (not field_extent_reviewed and not geometry_model.get("walls")):
        raise ValueError("A reconstructed geometry_model with at least two walls is required.")

    planner_cfg = config.get("planner", {})
    allowed_overrides = {
        "row_direction_deg",
        "row_spacing_m",
        "clearance_m",
        "headland_m",
        "point_spacing_m",
        "lateral_field_margin_m",
        "wheelbase_m",
        "max_steering_deg",
        "robot_kind",
        "start_corner",
    }
    if overrides is not None:
        if not isinstance(overrides, dict):
            raise ValueError("Planner overrides must be a JSON object.")
        unknown = set(overrides) - allowed_overrides
        if unknown:
            raise ValueError(f"Unsupported planner override key(s): {sorted(unknown)}")
    overrides = dict(overrides or {})

    clearance_m = float(overrides.get("clearance_m", planner_cfg.get("clearance_m", 0.30)))
    headland_m = float(overrides.get("headland_m", planner_cfg.get("headland_m", 0.50)))
    lateral_margin_m = float(
        overrides.get("lateral_field_margin_m", planner_cfg.get("lateral_field_margin_m", 0.75))
    )
    point_spacing_m = float(overrides.get("point_spacing_m", planner_cfg.get("point_spacing_m", 0.50)))
    wheelbase_m = float(overrides.get("wheelbase_m", planner_cfg.get("wheelbase_m", 1.0)))
    max_steering_deg = float(
        overrides.get("max_steering_deg", planner_cfg.get("max_steering_deg", 35.0))
    )
    robot_kind = str(overrides.get("robot_kind", planner_cfg.get("robot_kind", "differential")))
    start_corner = str(overrides.get("start_corner", planner_cfg.get("start_corner", "se")))
    turn_clearance_margin_m = float(planner_cfg.get("turn_clearance_margin_m", 0.1))

    params_by_status = deepcopy(
        geometry_model.get("parameters_by_status")
        or {"detected": {}, "inferred": {}, "configured": _configured_planner_parameters(planner_cfg)}
    )
    det_params = params_by_status.setdefault("detected", {})
    inf_params = params_by_status.setdefault("inferred", {})
    cfg_params = params_by_status.setdefault("configured", {})

    for key, val, typ in (
        ("clearance_m", clearance_m, float),
        ("headland_m", headland_m, float),
        ("point_spacing_m", point_spacing_m, float),
        ("lateral_field_margin_m", lateral_margin_m, float),
        ("wheelbase_m", wheelbase_m, float),
        ("max_steering_deg", max_steering_deg, float),
        ("robot_kind", robot_kind, str),
        ("start_corner", start_corner, str),
    ):
        if key in overrides and overrides[key] is not None:
            prev = cfg_params.get(key, {}).get("value")
            entry = parameter_record(val, "configured", "user_override")
            if prev is not None:
                entry["original_configured_value"] = prev
            cfg_params[key] = entry
        elif key not in cfg_params:
            cfg_params[key] = parameter_record(val, "configured", f"configuration.planner.{key}")

    walls = geometry_model["walls"]
    row_direction_deg = float(geometry_model["row_direction_deg"])
    direction_overridden = (
        "row_direction_deg" in overrides and overrides["row_direction_deg"] is not None
    )
    if direction_overridden:
        new_dir = float(overrides["row_direction_deg"]) % 180.0
        orig_status = geometry_model.get("row_direction_status", "detected")
        orig_val = float(geometry_model["row_direction_deg"])
        det_params.pop("row_direction_deg", None)
        entry = parameter_record(new_dir, "configured", "user_override")
        entry[f"original_{orig_status}_value"] = orig_val
        cfg_params["row_direction_deg"] = entry
        row_direction_deg = new_dir

    row_spacing_m = float(geometry_model["row_spacing_m"])
    spacing_overridden = "row_spacing_m" in overrides and overrides["row_spacing_m"] is not None
    if spacing_overridden:
        new_spacing = float(overrides["row_spacing_m"])
        if not math.isfinite(new_spacing) or new_spacing < 0.1:
            raise ValueError("Overridden row_spacing_m must be finite and at least 0.1 m.")
        det_params.pop("row_spacing_m", None)
        entry = parameter_record(new_spacing, "configured", "user_override")
        entry["original_detected_value"] = row_spacing_m
        cfg_params["row_spacing_m"] = entry
        row_spacing_m = new_spacing
        spacings_for_guard = [row_spacing_m]
    else:
        spacings_for_guard = list(geometry_model.get("spacings_m") or [row_spacing_m])

    min_half_lane = min(spacings_for_guard) / 2.0
    if min_half_lane <= clearance_m + 1e-6:
        return {
            "status": "ABSTAINED_CLEARANCE_UNSAFE",
            "reason": (
                f"Half row spacing ({min_half_lane:.3f} m) does not exceed "
                f"robot clearance ({clearance_m:.3f} m)."
            ),
            "geometry_model": geometry_model,
            "parameters_by_status": params_by_status,
            "diagnostics": geometry_model.get("diagnostics", {}),
        }

    along, normal = row_basis(row_direction_deg)
    lane_count = int(geometry_model["lane_count"])
    if field_extent_reviewed:
        common_lo, common_hi = geometry_model["common_longitudinal_extent_m"]
        row_anchor_xy = tuple(geometry_model["row_anchor_xy_odom_m"])
        first_lane_n = _point_projection(row_anchor_xy, normal)
        field_n_lo_base = first_lane_n - row_spacing_m / 2.0
        field_n_hi_base = first_lane_n + (lane_count - 0.5) * row_spacing_m
    elif direction_overridden:
        wall_proj_s = [
            _point_projection(pt, along)
            for w in walls
            for pt in w["endpoints_xy_odom_m"]
        ]
        wall_proj_n = [
            _point_projection(pt, normal)
            for w in walls
            for pt in w["endpoints_xy_odom_m"]
        ]
        furthest_wall_start = min(wall_proj_s)
        furthest_wall_end = max(wall_proj_s)
        common_lo, common_hi = furthest_wall_start, furthest_wall_end
        field_n_lo_base = min(wall_proj_n)
        field_n_hi_base = max(wall_proj_n)
        anchor_s = (common_lo + common_hi) / 2.0
        first_lane_n = field_n_lo_base + row_spacing_m / 2.0
        row_anchor_xy = point_from_row_coordinates(anchor_s, first_lane_n, row_direction_deg)
    else:
        common_lo, common_hi = geometry_model["common_longitudinal_extent_m"]
        furthest_wall_start = min(w["s_interval_m"][0] for w in walls)
        furthest_wall_end = max(w["s_interval_m"][1] for w in walls)
        field_n_lo_base = min(float(w["offset_m"]) for w in walls)
        field_n_hi_base = max(float(w["offset_m"]) for w in walls)
        row_anchor_xy = tuple(float(v) for v in geometry_model["row_anchor_xy_odom_m"])

    fragmented_coverage = bool(geometry_model.get("fragmented_longitudinal_coverage", False))
    base_end_margin = headland_m + 2.0 * clearance_m + turn_clearance_margin_m
    if field_extent_reviewed:
        start_margin = end_margin = clearance_m + headland_m
    elif fragmented_coverage and not direction_overridden:
        start_margin = base_end_margin
        end_margin = base_end_margin
    else:
        start_margin = base_end_margin + max(0.0, common_lo - furthest_wall_start)
        end_margin = base_end_margin + max(0.0, furthest_wall_end - common_hi)
    side_margin = max(lateral_margin_m, clearance_m + headland_m)
    field_s_lo = common_lo - start_margin
    field_s_hi = common_hi + end_margin
    field_n_lo = field_n_lo_base - side_margin
    field_n_hi = field_n_hi_base + side_margin

    frame_id = str(geometry_model.get("coordinate_frame", "odom"))
    if fragmented_coverage and not direction_overridden:
        crop_walls_xy = []
        for w in walls:
            if w.get("observed_segments_xy"):
                crop_walls_xy.extend(w["observed_segments_xy"])
                continue
            ws_lo = float(w["s_interval_m"][0])
            ws_hi = float(w["s_interval_m"][1])
            cov_ivs = w.get("observed_coverage_intervals_m") or []
            added_seg = False
            for iv in cov_ivs:
                if len(iv) >= 2:
                    sa = max(ws_lo, float(iv[0]))
                    sb = min(ws_hi, float(iv[1]))
                    if sb > sa + 1e-4:
                        crop_walls_xy.append([
                            list(point_from_row_coordinates(sa, float(w["offset_m"]), row_direction_deg)),
                            list(point_from_row_coordinates(sb, float(w["offset_m"]), row_direction_deg)),
                        ])
                        added_seg = True
            if not added_seg:
                crop_walls_xy.append([[float(p[0]), float(p[1])] for p in w["endpoints_xy_odom_m"]])
    else:
        crop_walls_xy = [
            [[float(p[0]), float(p[1])] for p in w["endpoints_xy_odom_m"]]
            for w in walls
        ]
    excluded_obstacles = list(geometry_model.get("excluded_obstacle_structures") or [])
    for obs in excluded_obstacles:
        obs_ends = obs.get("endpoints_xy_odom_m")
        if isinstance(obs_ends, (list, tuple)) and len(obs_ends) == 2:
            crop_walls_xy.append([[float(p[0]), float(p[1])] for p in obs_ends])
    vertices_xy = field_boundary_xy if field_boundary_xy is not None else [
        list(point_from_row_coordinates(field_s_lo, field_n_lo, row_direction_deg)),
        list(point_from_row_coordinates(field_s_hi, field_n_lo, row_direction_deg)),
        list(point_from_row_coordinates(field_s_hi, field_n_hi, row_direction_deg)),
        list(point_from_row_coordinates(field_s_lo, field_n_hi, row_direction_deg)),
    ]

    planner_request = {
        "vertices_xy": vertices_xy,
        "row_spacing_m": float(row_spacing_m),
        "point_spacing_m": point_spacing_m,
        "row_direction_deg": float(row_direction_deg),
        "start_corner": start_corner,
        "row_anchor_xy": [float(row_anchor_xy[0]), float(row_anchor_xy[1])],
        "lane_count": lane_count,
        "crop_walls_xy": crop_walls_xy,
        "frame_id": frame_id,
        "robot": {
            "kind": robot_kind,
            "clearance_m": clearance_m,
            "headland_m": headland_m,
            "wheelbase_m": wheelbase_m,
            "max_steering_deg": max_steering_deg,
        },
    }

    try:
        planner_response = local_coverage_request(planner_request)
    except ValueError as exc:
        infeasible_geom = dict(geometry_model)
        infeasible_geom["status"] = "PLANNER_INFEASIBLE"
        infeasible_geom["parameters_by_status"] = params_by_status
        return {
            "status": "ABSTAINED_PLANNER_INFEASIBLE",
            "reason": str(exc),
            "geometry_model": infeasible_geom,
            "planner_request": planner_request,
            "diagnostics": geometry_model.get("diagnostics", {}),
            "parameters_by_status": params_by_status,
        }

    waypoints_odom = list(planner_response["waypoints"])
    row_paths_odom = [list(path) for path in planner_response.get("row_paths_xy", [])]
    wall_clearances = list(planner_response.get("wall_clearances_m", []))
    min_clearance = planner_response.get("minimum_wall_clearance_m")
    route_length_m = float(planner_response["distance_m"])
    all_endpoints_observed = (
        bool(geometry_model.get("endpoints_all_observed", False))
        and not bool(geometry_model.get("fragmented_longitudinal_coverage", False))
    )
    hl_prov = str(cfg_params.get("headland_m", {}).get("source", "")).startswith("user_override") and "manual" or "configured"
    confirmation_items = build_manual_confirmation_requirements(
        geometry_model=geometry_model,
        headland_m=headland_m,
        headland_provenance=hl_prov,
        excluded_obstacle_structures=excluded_obstacles,
    )

    effective_geometry = dict(geometry_model)
    effective_geometry["parameters_by_status"] = params_by_status

    mission_candidate = {
        "status": "provisional_offline_mission_not_execution_authorized",
        "frame_id": frame_id,
        "units": {"position": "m", "yaw": "rad"},
        "physical_robot_accessed": False,
        "execution_authorized": False,
        "gnss_used": False,
        "endpoints_all_observed": all_endpoints_observed,
        "longest_contiguous_observed_span_m": float(
            geometry_model.get("longest_contiguous_observed_span_m", max(0.0, common_hi - common_lo))
        ),
        "fragmented_longitudinal_coverage": bool(fragmented_coverage),
        "spacing_corroborated_multi_gap": bool(
            geometry_model.get("spacing_corroborated_multi_gap", int(geometry_model.get("wall_count", len(walls))) >= 3)
        ),
        "excluded_obstacle_structures": excluded_obstacles,
        "requires_operator_confirmation": bool(confirmation_items),
        "manual_confirmation_required": confirmation_items,
        "row_count": len(row_paths_odom),
        "waypoint_count": len(waypoints_odom),
        "route_length_m": route_length_m,
        "minimum_wall_clearance_m": min_clearance,
        "wall_clearances_m": wall_clearances,
        "polygon_xy_odom_m": planner_response.get("polygon_xy", []),
        "working_polygon_xy_odom_m": planner_response.get("working_polygon_xy", []),
        "headland_paths_odom_m": planner_response.get("headland_paths_xy", []),
        "row_paths_odom_m": row_paths_odom,
        "waypoints": waypoints_odom,
        "parameters_by_status": params_by_status,
        "planner_provenance": {
            "planner": "geozigzag.robot_coverage.local_coverage_request",
            "frame_id": frame_id,
            "gnss_used": False,
            "overrides_applied": sorted(overrides.keys()),
        },
    }

    if field_boundary_xy is not None:
        mission_candidate["field_boundary_source"] = "operator"
    if field_extent_reviewed or field_boundary_xy is not None:
        mission_candidate["field_extent_source"] = "operator"
    if field_extent_reviewed:
        mission_candidate["field_dimensions_reviewed"] = {
            "row_length_m": common_hi - common_lo,
            "lane_count": lane_count,
            "row_spacing_m": row_spacing_m,
            "row_anchor_xy_odom_m": list(row_anchor_xy),
            "headland_m": headland_m,
        }

    return {
        "status": "PLANNED",
        "geometry_model": effective_geometry,
        "planner_request": planner_request,
        "planner_response": planner_response,
        "mission_candidate": mission_candidate,
        "parameters_by_status": params_by_status,
    }


def estimate_field_and_plan(
    frame_processing: dict[str, Any],
    *,
    config: dict[str, Any],
    observations_jsonl: Path | None = None,
    odom_poses: list[dict[str, float]] | None = None,
    overrides: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Reconstruct crop walls from RGB-D observations and call local-metric GeoZigZag planner.

    Distinguishes ``detected``, ``inferred``, and ``configured`` parameters and
    abstains cleanly when field evidence is insufficient, ambiguous, or unsafe.
    """
    geom_result = estimate_field_geometry(
        frame_processing,
        config=config,
        observations_jsonl=observations_jsonl,
        odom_poses=odom_poses,
    )
    if geom_result["status"] != "GEOMETRY_READY":
        return geom_result
    return plan_mission_from_geometry(
        geom_result["geometry_model"],
        config=config,
        overrides=overrides,
    )
