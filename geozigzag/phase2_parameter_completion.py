"""Autonomous parameter summary, completion, and unvalidated experimental mission planning.

Converts strict automatic geometry outputs (including partial/abstained runs) into a
standardized parameter table classifying every parameter by provenance:
  - detected: automatically measured with sufficient supporting evidence
  - inferred: approximate data-derived estimate or derived count with uncertainty
  - missing: insufficient evidence for a meaningful automatic estimate
  - assumed: provisional value chosen to allow offline experimental mission generation
  - manual: explicitly supplied or corrected by the operator
  - configured: static planner/robot default setting

Never presents assumed values as detected measurements, never uses GNSS or ground-truth
field dimensions, and keeps all geometric safety/clearance guards active.
"""
from __future__ import annotations

import math
import statistics
from copy import deepcopy
from pathlib import Path
from typing import Any

from .field_survey.geography import point_from_row_coordinates, row_basis
from .phase2_field_planner import (
    build_manual_confirmation_requirements,
    estimate_field_geometry,
    plan_mission_from_geometry,
)

MANDATORY_PARAM_ORDER: tuple[str, ...] = (
    "row_direction_deg",
    "row_spacing_m",
    "lane_count",
    "row_length_m",
    "row_anchor_xy_odom_m",
    "headland_m",
)

PROVENANCE_CLASSES: tuple[str, ...] = ("detected", "inferred", "missing", "assumed", "manual", "configured")


def _assumption(
    parameter: str,
    assumed_value: Any,
    units: str,
    reason_selected: str,
    why_not_estimated: str,
    expected_impact: str,
) -> dict[str, Any]:
    return {
        "parameter": parameter,
        "assumed_value": assumed_value,
        "units": units,
        "reason_selected": reason_selected,
        "why_not_estimated_automatically": why_not_estimated,
        "expected_mission_impact": expected_impact,
    }


def _probe_wall_candidates_for_direction(
    frame_processing: dict[str, Any],
    config: dict[str, Any],
    observations_jsonl: Path | None,
    odom_poses: list[dict[str, float]] | None,
    direction_deg: float,
) -> list[dict[str, Any]]:
    probe_cfg = deepcopy(config)
    probe_cfg.setdefault("reconstruction", {})["row_direction_deg"] = float(direction_deg)
    probe_res = estimate_field_geometry(
        frame_processing,
        config=probe_cfg,
        observations_jsonl=observations_jsonl,
        odom_poses=odom_poses,
    )
    if probe_res.get("geometry_model"):
        return list(probe_res["geometry_model"].get("walls", []))
    return list((probe_res.get("partial_estimates") or {}).get("wall_candidates", []))


def _group_macro_walls(
    wall_candidates: list[dict[str, Any]],
    min_navigable_spacing_m: float,
) -> tuple[list[dict[str, Any]], list[float]]:
    """Collapse sub-navigable wall clusters (e.g. front/back faces) into macro-wall groups."""
    if not wall_candidates:
        return [], []
    ordered = sorted(wall_candidates, key=lambda w: float(w["offset_m"]))
    groups: list[list[dict[str, Any]]] = []
    for cand in ordered:
        off = float(cand["offset_m"])
        if not groups or off - float(groups[-1][0]["offset_m"]) > min_navigable_spacing_m:
            groups.append([cand])
        else:
            groups[-1].append(cand)
    macro_walls = []
    for grp in groups:
        weights = [max(1, int(item.get("observation_count", 1))) for item in grp]
        w_sum = float(sum(weights))
        off_avg = sum(float(item["offset_m"]) * w for item, w in zip(grp, weights)) / w_sum
        s_lo = min(float(item["s_interval_m"][0]) for item in grp)
        s_hi = max(float(item["s_interval_m"][1]) for item in grp)
        macro_walls.append({
            "offset_m": float(off_avg),
            "s_interval_m": [s_lo, s_hi],
            "length_m": max(0.0, s_hi - s_lo),
            "observation_count": int(sum(weights)),
            "member_count": len(grp),
        })
    macro_walls.sort(key=lambda item: item["offset_m"])
    raw_gaps = [float(b["offset_m"] - a["offset_m"]) for a, b in zip(macro_walls, macro_walls[1:])]
    navigable_gaps = [g for g in raw_gaps if g >= min_navigable_spacing_m]
    return macro_walls, navigable_gaps


def _pose_projections(
    odom_poses: list[dict[str, float]] | None,
    direction_deg: float,
) -> tuple[list[float], list[float]]:
    if not odom_poses:
        return [], []
    along, normal = row_basis(direction_deg)
    s_vals = [float(p["x_m"]) * along[0] + float(p["y_m"]) * along[1] for p in odom_poses]
    n_vals = [float(p["x_m"]) * normal[0] + float(p["y_m"]) * normal[1] for p in odom_poses]
    return s_vals, n_vals


def _entry(
    *,
    name: str,
    mandatory: bool,
    units: str,
    coordinate_frame: str,
    auto_val: Any,
    auto_prov: str,
    auto_unc: float | None,
    auto_src: str,
    final_val: Any,
    final_prov: str,
    validation_status: str,
    assumption_record: dict[str, Any] | None = None,
    notes: str | None = None,
) -> dict[str, Any]:
    return {
        "name": name,
        "mandatory": mandatory,
        "units": units,
        "coordinate_frame": coordinate_frame,
        "automatic_estimate": auto_val,
        "automatic_provenance": auto_prov,
        "automatic_uncertainty": auto_unc,
        "automatic_source": auto_src,
        "final_value": final_val,
        "final_provenance": final_prov,
        "overridden_or_assumed": final_prov in {"assumed", "manual"},
        "validation_status": validation_status,
        "assumption_record": assumption_record,
        "notes": notes,
    }


def _build_parameter_summary_with_internal(
    geom_result: dict[str, Any],
    frame_processing: dict[str, Any],
    config: dict[str, Any],
    odom_poses: list[dict[str, float]] | None = None,
    *,
    observations_jsonl: Path | None = None,
    manual_overrides: dict[str, Any] | None = None,
    complete_missing: bool = False,
) -> dict[str, Any]:
    """Produce a standardized parameter table + provenance counts + assumption records."""
    recon_cfg = config.get("reconstruction", {})
    planner_cfg = config.get("planner", {})
    overrides = dict(manual_overrides or {})
    odom_frame = str(frame_processing.get("odom_frame", recon_cfg.get("coordinate_frame", "odom")))

    clearance_m = float(overrides.get("clearance_m", planner_cfg.get("clearance_m", 0.30)))
    equal_spacing_tol_m = float(recon_cfg.get("equal_spacing_tolerance_m", 0.35))
    min_common_span_m = float(recon_cfg.get("minimum_common_span_m", 0.8))
    min_navigable_spacing = 2.0 * clearance_m + 0.20

    geom_status = str(geom_result.get("status", "UNKNOWN"))
    geom = geom_result.get("geometry_model")
    partial = geom_result.get("partial_estimates") or {}
    traj = partial.get("trajectory_summary") or {}
    diag = geom_result.get("diagnostics") or {}

    wall_candidates = list(geom["walls"]) if geom else list(partial.get("wall_candidates") or [])
    det_params = (geom or geom_result).get("parameters_by_status", {}).get("detected", {})

    # 1. row_direction_deg
    auto_dir_val = None
    auto_dir_prov = "missing"
    auto_dir_unc = None
    auto_dir_src = "none"
    if geom and "row_direction_deg" in geom:
        auto_dir_val = float(geom["row_direction_deg"])
        auto_dir_prov = "configured" if geom.get("row_direction_status") == "configured" else "detected"
        auto_dir_unc = geom.get("row_direction_uncertainty_deg")
        auto_dir_src = "accepted parallel wall orientation consensus"
    elif "row_direction_deg" in det_params:
        auto_dir_val = float(det_params["row_direction_deg"]["value"])
        auto_dir_prov = "detected"
        auto_dir_unc = det_params["row_direction_deg"].get("uncertainty")
        auto_dir_src = str(det_params["row_direction_deg"].get("source", "RGB-D orientation consensus"))
    elif (partial.get("row_direction") or {}).get("value_deg") is not None:
        rd = partial["row_direction"]
        auto_dir_val = float(rd["value_deg"])
        auto_dir_prov = str(rd.get("status", "inferred"))
        if auto_dir_prov == "missing":
            auto_dir_prov = "inferred"
        auto_dir_unc = rd.get("uncertainty_deg")
        auto_dir_src = "top RGB-D orientation family (ambiguous/unvalidated)"
    elif traj.get("dominant_segment_bearing_deg") is not None:
        auto_dir_val = float(traj["dominant_segment_bearing_deg"])
        auto_dir_prov = "inferred"
        auto_dir_src = "dominant odometry segment bearing (>=1 m chords)"

    dir_assumption = None
    dir_note = None
    if traj.get("dominant_segment_bearing_deg") is not None and auto_dir_val is not None:
        diff = abs(((auto_dir_val - traj["dominant_segment_bearing_deg"] + 90.0) % 180.0) - 90.0)
        dir_note = f"trajectory dominant chord bearing={traj['dominant_segment_bearing_deg']:.1f} deg (delta={diff:.1f} deg)"

    if overrides.get("row_direction_deg") is not None:
        final_dir_val = float(overrides["row_direction_deg"]) % 180.0
        final_dir_prov = "manual"
        dir_valid = "manual_operator_override"
    elif auto_dir_val is not None:
        final_dir_val = float(auto_dir_val)
        final_dir_prov = auto_dir_prov
        dir_valid = "passed_automatic_acceptance" if geom is not None else "partial_estimate_below_automatic_gate"
    elif complete_missing:
        final_dir_val = 0.0
        final_dir_prov = "assumed"
        dir_valid = "assumed_for_experimental_planning"
        dir_assumption = _assumption(
            "row_direction_deg",
            final_dir_val,
            "deg",
            "Fallback local +Y axis (0.0 deg) because no RGB-D or trajectory pass orientation was available.",
            "Neither RGB-D line clustering nor odometry chord analysis yielded a reliable row bearing.",
            "All planned passes align with local odom +Y; requires operator bearing confirmation.",
        )
    else:
        final_dir_val = None
        final_dir_prov = "missing"
        dir_valid = "missing"

    # If orientation was ambiguous, obtain candidate wall clusters along the chosen direction for partial inspection.
    if not wall_candidates and final_dir_val is not None and geom_status == "ABSTAINED_ORIENTATION_AMBIGUOUS":
        wall_candidates = _probe_wall_candidates_for_direction(
            frame_processing, config, observations_jsonl, odom_poses, final_dir_val
        )

    macro_walls, navigable_gaps = _group_macro_walls(wall_candidates, min_navigable_spacing)
    navigable_corridor_gaps = [g for g in navigable_gaps if min_navigable_spacing <= g <= 4.0]

    # 2. row_spacing_m
    auto_sp_val = None
    auto_sp_prov = "missing"
    auto_sp_unc = None
    auto_sp_src = "none"
    sp_note = None
    inlier_majority = False
    if geom and "row_spacing_m" in geom and float(geom["row_spacing_m"]) / 2.0 > clearance_m:
        auto_sp_val = float(geom["row_spacing_m"])
        auto_sp_prov = "detected"
        auto_sp_unc = float(geom.get("spacing_residual_rms_m", 0.0))
        auto_sp_src = "accepted equal-spacing wall cluster offsets"
    elif navigable_corridor_gaps:
        s_med = float(statistics.median(navigable_corridor_gaps))
        s_mad = (
            float(statistics.median(abs(g - s_med) for g in navigable_corridor_gaps))
            if len(navigable_corridor_gaps) >= 2
            else None
        )
        s_spread = (
            float(math.sqrt(sum((g - s_med) ** 2 for g in navigable_corridor_gaps) / len(navigable_corridor_gaps)))
            if len(navigable_corridor_gaps) >= 2
            else None
        )
        inlier_gaps = [g for g in navigable_corridor_gaps if abs(g - s_med) <= equal_spacing_tol_m]
        has_outlier_gap = (
            len(navigable_corridor_gaps) >= 2
            and max(abs(g - s_med) for g in navigable_corridor_gaps) > 2.0 * equal_spacing_tol_m
        )
        inlier_majority = (
            len(inlier_gaps) >= 3
            and (len(inlier_gaps) / len(navigable_corridor_gaps)) >= 0.65
        )
        auto_sp_val = s_med
        auto_sp_prov = "inferred"
        auto_sp_unc = s_mad if (inlier_majority and has_outlier_gap and s_mad is not None) else s_spread
        auto_sp_src = "median navigable inter-macro-wall gap (clamped <= 4.0 m)"
        spread_note = (
            f"; mad={s_mad:.3f}m rms={s_spread:.3f}m"
            if (s_mad is not None and s_spread is not None)
            else ""
        )
        sp_note = (
            f"raw_gaps={[round(g, 3) for g in partial.get('spacings_m', [])]}; "
            f"macro_navigable={[round(g, 3) for g in navigable_gaps]}{spread_note}"
        )
    else:
        sp_note = f"raw_gaps={[round(g, 3) for g in partial.get('spacings_m', [])]}; macro_navigable={[round(g, 3) for g in navigable_gaps]}"

    sp_assumption = None
    consistent_inferred_spacing = (
        len(navigable_corridor_gaps) >= 2
        and auto_sp_unc is not None
        and (
            max(abs(g - auto_sp_val) for g in navigable_corridor_gaps) <= 2.0 * equal_spacing_tol_m
            or inlier_majority
        )
    )
    if overrides.get("row_spacing_m") is not None:
        final_sp_val = float(overrides["row_spacing_m"])
        final_sp_prov = "manual"
        sp_valid = "manual_operator_override"
    elif geom is not None and auto_sp_prov == "detected":
        final_sp_val = float(auto_sp_val)
        final_sp_prov = "detected"
        sp_valid = "passed_automatic_acceptance"
    elif consistent_inferred_spacing:
        final_sp_val = float(auto_sp_val)
        final_sp_prov = "inferred"
        sp_valid = "partial_estimate_below_automatic_gate"
    elif complete_missing:
        fallback_sp = round(max(1.50, 2.0 * clearance_m + 0.90), 3)
        if auto_sp_val is not None:
            final_sp_val = round(max(float(auto_sp_val), 2.0 * clearance_m + 0.60), 3)
            why_not = (
                f"Automatic spacing failed equal-spacing gate ({geom_status}); macro-group navigable gaps "
                f"{[round(g, 3) for g in navigable_corridor_gaps]} lack multi-lane validation."
            )
            reason_sel = (
                f"Median navigable macro-wall gap ({auto_sp_val:.3f} m) clamped above "
                f"2*clearance+0.60={2.0*clearance_m+0.60:.2f} m safety corridor."
            )
        else:
            final_sp_val = fallback_sp
            why_not = (
                f"No navigable macro-wall gap in [{min_navigable_spacing:.2f}, 4.00] m was detected "
                f"({geom_status}); observed raw cluster gaps were either sub-clearance (<={min_navigable_spacing:.2f} m) or >4.0 m."
            )
            reason_sel = (
                f"Conservative safe provisional spacing 2*clearance+0.90={fallback_sp:.2f} m (>=1.50 m) "
                "ensuring robot body clearance inside each lane."
            )
        final_sp_prov = "assumed"
        sp_valid = "assumed_for_experimental_planning"
        sp_assumption = _assumption(
            "row_spacing_m",
            final_sp_val,
            "m",
            reason_sel,
            why_not,
            "Sets lateral step between adjacent lanes and safety clearance to provisional walls; errors directly shift lane placement.",
        )
    else:
        final_sp_val = auto_sp_val
        final_sp_prov = auto_sp_prov
        sp_valid = "partial_estimate_below_automatic_gate" if auto_sp_val is not None else "missing"

    # Compute projections along chosen direction for lane count, row length, and anchor
    s_pose, n_pose = _pose_projections(odom_poses, final_dir_val if final_dir_val is not None else 0.0)

    # 3. lane_count
    auto_lanes_val = None
    auto_lanes_prov = "missing"
    auto_lanes_src = "none"
    if geom and "lane_count" in geom:
        auto_lanes_val = int(geom["lane_count"])
        auto_lanes_prov = "inferred"
        auto_lanes_src = "derived from accepted parallel wall_count - 1"
    elif len(macro_walls) >= 2 and consistent_inferred_spacing:
        auto_lanes_val = max(1, len(macro_walls) - 1)
        auto_lanes_prov = "inferred"
        auto_lanes_src = "derived from consistent macro-wall groups - 1"

    lanes_assumption = None
    if overrides.get("lane_count") is not None:
        final_lanes_val = int(overrides["lane_count"])
        final_lanes_prov = "manual"
        lanes_valid = "manual_operator_override"
    elif auto_lanes_val is not None and geom is not None:
        final_lanes_val = auto_lanes_val
        final_lanes_prov = "inferred"
        lanes_valid = "passed_automatic_acceptance"
    elif complete_missing:
        eff_sp = float(final_sp_val or 1.50)
        if len(macro_walls) >= 2 and consistent_inferred_spacing:
            final_lanes_val = max(1, min(6, len(macro_walls) - 1))
            reason_sel = f"Derived {final_lanes_val} lane(s) from {len(macro_walls)} consistent macro-wall groups."
        elif n_pose:
            lat_span = max(n_pose) - min(n_pose)
            final_lanes_val = max(1, min(6, int(round(lat_span / max(eff_sp, 0.5)))))
            reason_sel = (
                f"Estimated from trajectory lateral span orthogonal to {final_dir_val:.1f} deg "
                f"({lat_span:.2f} m / {eff_sp:.2f} m, clamped to [1, 6])."
            )
        else:
            wall_lat = (macro_walls[-1]["offset_m"] - macro_walls[0]["offset_m"]) if len(macro_walls) >= 2 else eff_sp
            final_lanes_val = max(1, min(6, int(round(wall_lat / max(eff_sp, 0.5)))))
            reason_sel = f"Fallback {final_lanes_val} lane(s) from macro-wall lateral span ({wall_lat:.2f} m)."
        final_lanes_prov = "assumed"
        lanes_valid = "assumed_for_experimental_planning"
        lanes_assumption = _assumption(
            "lane_count",
            final_lanes_val,
            "count",
            reason_sel,
            f"Automatic geometry abstained ({geom_status}), so adjacent crop wall pairs do not define verified corridors.",
            "Determines how many alternating parallel passes are planned across the field.",
        )
    else:
        final_lanes_val = auto_lanes_val
        final_lanes_prov = auto_lanes_prov
        lanes_valid = "partial_estimate_below_automatic_gate" if auto_lanes_val is not None else "missing"

    # 4. row_length_m and common_longitudinal_extent_m
    auto_ext_val = None
    auto_len_val = None
    auto_len_prov = "missing"
    auto_len_src = "none"
    ext_supported_by_walls = False
    if geom and geom.get("common_longitudinal_extent_m"):
        auto_ext_val = [float(v) for v in geom["common_longitudinal_extent_m"]]
        auto_len_val = max(0.0, auto_ext_val[1] - auto_ext_val[0])
        auto_len_prov = "detected" if geom.get("endpoints_all_observed") else "inferred"
        auto_len_src = "intersection of accepted wall longitudinal extents"
        ext_supported_by_walls = True
    elif len(macro_walls) >= 2:
        c_lo = max(w["s_interval_m"][0] for w in macro_walls)
        c_hi = min(w["s_interval_m"][1] for w in macro_walls)
        if c_hi - c_lo >= min_common_span_m:
            auto_ext_val = [float(c_lo), float(c_hi)]
            auto_len_val = float(c_hi - c_lo)
            auto_len_prov = "inferred"
            auto_len_src = "intersection of macro-wall longitudinal intervals"
            ext_supported_by_walls = True
    if auto_len_val is None and wall_candidates and s_pose:
        # Preserve median wall length clipped to surveyed trajectory span as partial inferred diagnostic
        u_lo = max(min(s_pose), min(float(w["s_interval_m"][0]) for w in wall_candidates))
        u_hi = min(max(s_pose), max(float(w["s_interval_m"][1]) for w in wall_candidates))
        if u_hi - u_lo >= min_common_span_m:
            med_w_len = float(statistics.median(float(w["length_m"]) for w in wall_candidates))
            s_mid = 0.5 * (u_lo + u_hi)
            half_l = min(0.5 * (u_hi - u_lo), max(0.5 * med_w_len, 1.0))
            auto_ext_val = [float(s_mid - half_l), float(s_mid + half_l)]
            auto_len_val = float(2.0 * half_l)
            auto_len_prov = "inferred"
            auto_len_src = "observed candidate wall span clipped to surveyed odometry s-bounds"

    len_assumption = None
    if overrides.get("common_longitudinal_extent_m") is not None:
        ov_ext = [float(v) for v in overrides["common_longitudinal_extent_m"]]
        final_ext_val = sorted(ov_ext)[:2]
        final_len_val = max(0.0, final_ext_val[1] - final_ext_val[0])
        final_len_prov = "manual"
        len_valid = "manual_operator_override"
    elif overrides.get("row_length_m") is not None:
        final_len_val = float(overrides["row_length_m"])
        center_s = 0.5 * (auto_ext_val[0] + auto_ext_val[1]) if auto_ext_val else (0.5 * (min(s_pose) + max(s_pose)) if s_pose else 0.0)
        final_ext_val = [center_s - 0.5 * final_len_val, center_s + 0.5 * final_len_val]
        final_len_prov = "manual"
        len_valid = "manual_operator_override"
    elif geom is not None and auto_len_val is not None:
        final_ext_val = auto_ext_val
        final_len_val = auto_len_val
        final_len_prov = auto_len_prov
        len_valid = "passed_automatic_acceptance"
    elif ext_supported_by_walls and auto_len_val is not None:
        final_ext_val = auto_ext_val
        final_len_val = auto_len_val
        final_len_prov = "inferred"
        len_valid = "partial_estimate_below_automatic_gate"
    elif complete_missing:
        if auto_ext_val is not None and auto_len_val is not None and auto_len_val >= 1.5:
            final_ext_val = list(auto_ext_val)
            final_len_val = float(auto_len_val)
            reason_sel = f"Used candidate wall longitudinal span clipped to surveyed odometry extent ({final_len_val:.2f} m)."
        elif s_pose and (max(s_pose) - min(s_pose)) >= 2.0:
            s_span = max(s_pose) - min(s_pose)
            margin_trim = min(0.5, 0.1 * s_span)
            final_ext_val = [float(min(s_pose) + margin_trim), float(max(s_pose) - margin_trim)]
            final_len_val = max(1.0, final_ext_val[1] - final_ext_val[0])
            reason_sel = f"Derived from surveyed odometry longitudinal extent trimmed by {margin_trim:.2f} m at each end ({final_len_val:.2f} m)."
        else:
            s_mid = 0.5 * (min(s_pose) + max(s_pose)) if s_pose else 2.0
            final_ext_val = [float(s_mid - 2.0), float(s_mid + 2.0)]
            final_len_val = 4.0
            reason_sel = "Conservative provisional 4.0 m pass length centered on surveyed pose midpoint."
        final_len_prov = "assumed"
        len_valid = "assumed_for_experimental_planning"
        len_assumption = _assumption(
            "row_length_m",
            round(final_len_val, 3),
            "m",
            reason_sel,
            f"Macro-walls did not share an observed overlap >= {min_common_span_m:.2f} m or geometry abstained ({geom_status}); physical endpoints were mostly segmentation/image boundaries.",
            "Controls along-row pass length and headland turn positions; may extend beyond or stop short of true crop row ends.",
        )
    else:
        final_ext_val = auto_ext_val
        final_len_val = auto_len_val
        final_len_prov = auto_len_prov
        len_valid = "partial_estimate_below_automatic_gate" if auto_len_val is not None else "missing"

    # 5. row_anchor_xy_odom_m
    auto_anchor_val = None
    auto_anchor_prov = "missing"
    auto_anchor_src = "none"
    if geom and geom.get("row_anchor_xy_odom_m"):
        auto_anchor_val = [float(v) for v in geom["row_anchor_xy_odom_m"]]
        auto_anchor_prov = "inferred"
        auto_anchor_src = "midpoint of first inferred navigation lane over common longitudinal extent"

    anchor_assumption = None
    final_n_lane0 = None
    if overrides.get("row_anchor_xy_odom_m") is not None:
        final_anchor_val = [float(v) for v in overrides["row_anchor_xy_odom_m"][:2]]
        final_anchor_prov = "manual"
        anchor_valid = "manual_operator_override"
        eff_dir = float(final_dir_val or 0.0)
        _, norm = row_basis(eff_dir)
        final_n_lane0 = final_anchor_val[0] * norm[0] + final_anchor_val[1] * norm[1]
    elif geom is not None and auto_anchor_val is not None:
        final_anchor_val = auto_anchor_val
        final_anchor_prov = "inferred"
        anchor_valid = "passed_automatic_acceptance"
        _, norm = row_basis(float(final_dir_val or 0.0))
        final_n_lane0 = final_anchor_val[0] * norm[0] + final_anchor_val[1] * norm[1]
    elif complete_missing:
        eff_dir = float(final_dir_val or 0.0)
        eff_sp = float(final_sp_val or 1.50)
        eff_lanes = int(final_lanes_val or 1)
        s_mid = 0.5 * (final_ext_val[0] + final_ext_val[1]) if final_ext_val else (0.5 * (min(s_pose) + max(s_pose)) if s_pose else 0.0)
        navigable_pair = next(
            ((a, b) for a, b in zip(macro_walls, macro_walls[1:]) if (b["offset_m"] - a["offset_m"]) >= min_navigable_spacing),
            None,
        )
        if consistent_inferred_spacing and navigable_pair is not None:
            w_a, w_b = navigable_pair
            final_n_lane0 = 0.5 * (w_a["offset_m"] + w_b["offset_m"])
            reason_sel = f"Centerline of first navigable macro-wall pair [{w_a['offset_m']:.2f}, {w_b['offset_m']:.2f}] m (gap {w_b['offset_m'] - w_a['offset_m']:.2f} m >= {min_navigable_spacing:.2f} m) at s={s_mid:.2f} m."
        elif n_pose:
            n_mid = 0.5 * (min(n_pose) + max(n_pose))
            final_n_lane0 = n_mid - 0.5 * (eff_lanes - 1) * eff_sp
            reason_sel = (
                f"Centered {eff_lanes} lane(s) (spacing {eff_sp:.2f} m) on the surveyed trajectory "
                f"normal midpoint n={n_mid:.2f} m (in odom frame along {eff_dir:.1f} deg)."
            )
        elif macro_walls:
            final_n_lane0 = macro_walls[0]["offset_m"] + 0.5 * eff_sp
            reason_sel = f"Offset +half spacing from lowest detected macro-wall at n={macro_walls[0]['offset_m']:.2f} m."
        else:
            final_n_lane0 = 0.0
            reason_sel = "Fallback anchor at local odom origin (0, 0)."
        ax_m, ay_m = point_from_row_coordinates(s_mid, final_n_lane0, eff_dir)
        final_anchor_val = [float(ax_m), float(ay_m)]
        final_anchor_prov = "assumed"
        anchor_valid = "assumed_for_experimental_planning"
        anchor_assumption = _assumption(
            "row_anchor_xy_odom_m",
            [round(v, 3) for v in final_anchor_val],
            "m (local odom [x, y])",
            reason_sel,
            f"Verified wall pair defining lane 0 centerline was unavailable because automatic clustering abstained ({geom_status}).",
            "Translates the entire lane grid laterally/longitudinally in local odom; must be verified before physical execution.",
        )
    else:
        final_anchor_val = None
        final_anchor_prov = "missing"
        anchor_valid = "missing"

    # 6. headland_m (automatic perception estimate is always missing: perception does not measure free headland space)
    cfg_headland = float(planner_cfg.get("headland_m", 0.50))
    headland_assumption = None
    if overrides.get("headland_m") is not None:
        final_hl_val = float(overrides["headland_m"])
        final_hl_prov = "manual"
        hl_valid = "manual_operator_override"
    elif complete_missing:
        final_hl_val = cfg_headland
        final_hl_prov = "assumed"
        hl_valid = "assumed_for_experimental_planning"
        headland_assumption = _assumption(
            "headland_m",
            final_hl_val,
            "m",
            f"Adopted configuration.planner.headland_m ({cfg_headland:.2f} m) for experimental turning corridor sizing.",
            "Phase 2 RGB-D perception only extracts wall rows and does not segment or verify obstacle-free headland depth beyond row ends.",
            "Sets end-of-row turning offset beyond crop walls; insufficient real headland clearance risks boundary collision.",
        )
    else:
        final_hl_val = cfg_headland
        final_hl_prov = "configured"
        hl_valid = "configured_default"

    entries: dict[str, dict[str, Any]] = {
        "row_direction_deg": _entry(
            name="row_direction_deg", mandatory=True, units="deg", coordinate_frame=odom_frame,
            auto_val=auto_dir_val, auto_prov=auto_dir_prov, auto_unc=auto_dir_unc, auto_src=auto_dir_src,
            final_val=final_dir_val, final_prov=final_dir_prov, validation_status=dir_valid,
            assumption_record=dir_assumption, notes=dir_note,
        ),
        "row_spacing_m": _entry(
            name="row_spacing_m", mandatory=True, units="m", coordinate_frame=odom_frame,
            auto_val=auto_sp_val, auto_prov=auto_sp_prov, auto_unc=auto_sp_unc, auto_src=auto_sp_src,
            final_val=final_sp_val, final_prov=final_sp_prov, validation_status=sp_valid,
            assumption_record=sp_assumption, notes=sp_note,
        ),
        "lane_count": _entry(
            name="lane_count", mandatory=True, units="count", coordinate_frame=odom_frame,
            auto_val=auto_lanes_val, auto_prov=auto_lanes_prov, auto_unc=None, auto_src=auto_lanes_src,
            final_val=final_lanes_val, final_prov=final_lanes_prov, validation_status=lanes_valid,
            assumption_record=lanes_assumption,
        ),
        "row_length_m": _entry(
            name="row_length_m", mandatory=True, units="m", coordinate_frame=odom_frame,
            auto_val=auto_len_val, auto_prov=auto_len_prov, auto_unc=None, auto_src=auto_len_src,
            final_val=final_len_val, final_prov=final_len_prov, validation_status=len_valid,
            assumption_record=len_assumption,
        ),
        "row_anchor_xy_odom_m": _entry(
            name="row_anchor_xy_odom_m", mandatory=True, units="m", coordinate_frame=odom_frame,
            auto_val=auto_anchor_val, auto_prov=auto_anchor_prov, auto_unc=None, auto_src=auto_anchor_src,
            final_val=final_anchor_val, final_prov=final_anchor_prov, validation_status=anchor_valid,
            assumption_record=anchor_assumption,
        ),
        "headland_m": _entry(
            name="headland_m", mandatory=True, units="m", coordinate_frame=odom_frame,
            auto_val=None, auto_prov="missing", auto_unc=None,
            auto_src="not estimated (perception does not segment free headland space)",
            final_val=final_hl_val, final_prov=final_hl_prov, validation_status=hl_valid,
            assumption_record=headland_assumption,
        ),
        "common_longitudinal_extent_m": _entry(
            name="common_longitudinal_extent_m", mandatory=False, units="m", coordinate_frame=odom_frame,
            auto_val=auto_ext_val, auto_prov=auto_len_prov, auto_unc=None, auto_src=auto_len_src,
            final_val=final_ext_val, final_prov=final_len_prov, validation_status=len_valid,
            assumption_record=None,
        ),
    }

    for key, units, cf in (
        ("clearance_m", "m", odom_frame),
        ("lateral_field_margin_m", "m", odom_frame),
        ("point_spacing_m", "m", odom_frame),
        ("wheelbase_m", "m", odom_frame),
        ("max_steering_deg", "deg", odom_frame),
        ("robot_kind", "enum", odom_frame),
        ("start_corner", "enum", odom_frame),
    ):
        cfg_val = planner_cfg.get(key)
        is_manual = key in overrides and overrides[key] is not None
        val = overrides[key] if is_manual else cfg_val
        entries[key] = _entry(
            name=key, mandatory=False, units=units, coordinate_frame=cf,
            auto_val=None, auto_prov="missing", auto_unc=None, auto_src=f"configuration.planner.{key}",
            final_val=val,
            final_prov="manual" if is_manual else "configured",
            validation_status="manual_operator_override" if is_manual else "configured_default",
        )

    mandatory_counts = {k: 0 for k in PROVENANCE_CLASSES}
    all_counts = {k: 0 for k in PROVENANCE_CLASSES}
    assumed_list: list[dict[str, Any]] = []
    for item in entries.values():
        all_counts[item["final_provenance"]] += 1
        if item["mandatory"]:
            mandatory_counts[item["final_provenance"]] += 1
        if item.get("assumption_record") is not None:
            assumed_list.append(item["assumption_record"])

    excluded_obstacles = deepcopy(
        (geom or {}).get("excluded_obstacle_structures")
        or (diag or {}).get("excluded_obstacle_structures")
        or []
    )
    geom_for_confirm = (
        geom
        if isinstance(geom, dict)
        else {
            "wall_count": len(macro_walls) if len(macro_walls) >= 2 else len(wall_candidates),
            "row_spacing_m": final_sp_val,
            "common_longitudinal_extent_m": final_ext_val,
            "endpoints_all_observed": False,
            "fragmented_longitudinal_coverage": False,
            "spacing_corroborated_multi_gap": bool(len(navigable_corridor_gaps) >= 2 and consistent_inferred_spacing),
            "excluded_obstacle_structures": excluded_obstacles,
        }
    )
    confirmation_items = build_manual_confirmation_requirements(
        geometry_model=geom_for_confirm,
        headland_m=final_hl_val,
        headland_provenance=final_hl_prov,
        parameter_entries=entries,
        excluded_obstacle_structures=excluded_obstacles,
    )

    return {
        "automatic_geometry_status": geom_status,
        "complete_missing_applied": bool(complete_missing),
        "coordinate_frame": odom_frame,
        "units": {"distance": "m", "angle": "deg"},
        "parameters": entries,
        "assumed_parameters": assumed_list,
        "provenance_counts": all_counts,
        "mandatory_parameter_counts": mandatory_counts,
        "macro_walls": macro_walls,
        "raw_candidate_wall_count": len(wall_candidates),
        "raw_candidate_spacings_m": list(partial.get("spacings_m") or diag.get("spacings_m") or []),
        "navigable_macro_spacings_m": navigable_gaps,
        "excluded_obstacle_structures": excluded_obstacles,
        "requires_operator_confirmation": bool(confirmation_items),
        "manual_confirmation_required": confirmation_items,
        "trajectory_summary": traj,
        "_internal": {
            "row_direction_deg": final_dir_val,
            "row_spacing_m": final_sp_val,
            "lane_count": final_lanes_val,
            "common_extent_m": final_ext_val,
            "row_anchor_xy_odom_m": final_anchor_val,
            "lane0_normal_offset_m": final_n_lane0,
            "headland_m": final_hl_val,
            "wall_candidates": wall_candidates,
        },
    }


def build_parameter_summary(
    geom_result: dict[str, Any],
    frame_processing: dict[str, Any],
    config: dict[str, Any],
    odom_poses: list[dict[str, float]] | None = None,
    *,
    observations_jsonl: Path | None = None,
    manual_overrides: dict[str, Any] | None = None,
    complete_missing: bool = False,
) -> dict[str, Any]:
    """Produce a clean JSON-ready parameter summary with explicit provenance and assumptions."""
    summary = _build_parameter_summary_with_internal(
        geom_result,
        frame_processing,
        config,
        odom_poses=odom_poses,
        observations_jsonl=observations_jsonl,
        manual_overrides=manual_overrides,
        complete_missing=complete_missing,
    )
    summary.pop("_internal", None)
    return summary


def complete_parameters_and_plan_experimental_mission(
    geom_result: dict[str, Any],
    frame_processing: dict[str, Any],
    config: dict[str, Any],
    odom_poses: list[dict[str, float]] | None = None,
    *,
    observations_jsonl: Path | None = None,
    manual_overrides: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Complete unavailable geometry parameters provisionally and generate an offline mission proposal."""
    summary = _build_parameter_summary_with_internal(
        geom_result,
        frame_processing,
        config,
        odom_poses=odom_poses,
        observations_jsonl=observations_jsonl,
        manual_overrides=manual_overrides,
        complete_missing=True,
    )
    internal = summary.pop("_internal")
    raw_geom = geom_result.get("geometry_model")
    assumed_params = summary["assumed_parameters"]
    odom_frame = summary["coordinate_frame"]

    # When automatic geometry already passed AND has no manual direction/spacing/lane overrides requiring rebuild
    use_accepted_geom = (
        geom_result.get("status") == "GEOMETRY_READY"
        and raw_geom is not None
        and not any(k in (manual_overrides or {}) for k in ("lane_count", "row_length_m", "common_longitudinal_extent_m", "row_anchor_xy_odom_m"))
    )

    if use_accepted_geom:
        planning_geom = deepcopy(raw_geom)
        planning_geom["wall_provenance"] = "accepted_automatic_reconstruction"
    else:
        direction_deg = float(internal["row_direction_deg"])
        spacing_m = float(internal["row_spacing_m"])
        lane_count = int(internal["lane_count"])
        s_lo, s_hi = [float(v) for v in internal["common_extent_m"]]
        n_lane0 = float(internal["lane0_normal_offset_m"])

        wall_offsets = [n_lane0 - 0.5 * spacing_m + k * spacing_m for k in range(lane_count + 1)]
        lane_offsets = [n_lane0 + k * spacing_m for k in range(lane_count)]
        provisional_walls = []
        for idx, w_off in enumerate(wall_offsets):
            xy0 = list(point_from_row_coordinates(s_lo, w_off, direction_deg))
            xy1 = list(point_from_row_coordinates(s_hi, w_off, direction_deg))
            provisional_walls.append({
                "wall_index": idx,
                "offset_m": float(w_off),
                "offset_mad_m": 0.0,
                "s_interval_m": [s_lo, s_hi],
                "robust_s_interval_m": [s_lo, s_hi],
                "length_m": max(0.0, s_hi - s_lo),
                "endpoints_xy_odom_m": [xy0, xy1],
                "endpoint_status": ["inferred", "inferred"],
                "endpoint_uncertainty_1sigma_m": [None, None],
                "observation_count": 0,
                "unique_frame_count": 0,
                "line_rmse_m": None,
                "observed_coverage_intervals_m": [],
                "observed_coverage_fraction": 0.0,
                "terminal_class_counts": {},
                "provenance": "provisional_from_completed_parameters",
            })
        excluded_obs = deepcopy(
            (raw_geom or {}).get("excluded_obstacle_structures")
            or (geom_result.get("diagnostics") or {}).get("excluded_obstacle_structures")
            or []
        )
        planning_geom = {
            "status": "PROVISIONAL_COMPLETED_GEOMETRY_UNVALIDATED",
            "wall_provenance": "provisional_from_completed_parameters",
            "coordinate_frame": odom_frame,
            "units": "m",
            "row_direction_deg": direction_deg,
            "row_direction_uncertainty_deg": summary["parameters"]["row_direction_deg"]["automatic_uncertainty"],
            "row_direction_status": summary["parameters"]["row_direction_deg"]["final_provenance"],
            "row_spacing_m": spacing_m,
            "spacings_m": [spacing_m] * lane_count,
            "spacing_residual_rms_m": 0.0,
            "wall_count": len(provisional_walls),
            "lane_count": lane_count,
            "lane_offsets_m": lane_offsets,
            "common_longitudinal_extent_m": [s_lo, s_hi],
            "common_observed_coverage_intervals_m": [],
            "common_observed_coverage_span_m": 0.0,
            "fragmented_longitudinal_coverage": False,
            "spacing_corroborated_multi_gap": bool(lane_count >= 2),
            "excluded_obstacle_structures": excluded_obs,
            "row_anchor_xy_odom_m": list(internal["row_anchor_xy_odom_m"]),
            "walls": provisional_walls,
            "endpoints_all_observed": False,
            "endpoint_evidence_summary": {"total_endpoints": 2 * len(provisional_walls), "observed_endpoints": 0, "inferred_endpoints": 2 * len(provisional_walls), "all_observed": False},
            "parameters_by_status": deepcopy((geom_result.get("parameters_by_status")) or {"detected": {}, "inferred": {}, "configured": {}}),
            "diagnostics": {
                **(geom_result.get("diagnostics") or {}),
                "detected_candidate_walls": internal["wall_candidates"],
                "automatic_geometry_status": summary["automatic_geometry_status"],
            },
        }

    # Preserve manual overrides allowed by plan_mission_from_geometry
    planner_overrides = {
        k: manual_overrides[k]
        for k in (manual_overrides or {})
        if k in {
            "row_direction_deg", "row_spacing_m", "clearance_m", "headland_m",
            "point_spacing_m", "lateral_field_margin_m", "wheelbase_m",
            "max_steering_deg", "robot_kind", "start_corner",
        }
    } or None

    plan_res = plan_mission_from_geometry(planning_geom, config=config, overrides=planner_overrides)

    if plan_res["status"] != "PLANNED":
        return {
            "status": plan_res["status"],
            "reason": plan_res.get("reason"),
            "automatic_geometry_status": summary["automatic_geometry_status"],
            "validation_status": "abstained_by_planner_safety_or_feasibility_guard",
            "execution_authorized": False,
            "physical_robot_accessed": False,
            "gnss_used": False,
            "parameter_completion": summary,
            "geometry_model": planning_geom,
            "diagnostics": planning_geom.get("diagnostics", {}),
        }

    is_validated = (
        summary["automatic_geometry_status"] == "GEOMETRY_READY"
        and len(assumed_params) == 0
        and summary["mandatory_parameter_counts"]["manual"] == 0
    )
    validation_status = "validated_offline_proposal" if is_validated else "unvalidated_experimental_proposal"
    mission_cand = dict(plan_res["mission_candidate"])
    combined_confirmation = summary.get("manual_confirmation_required") or mission_cand.get("manual_confirmation_required") or []
    requires_confirm = bool((not is_validated) or summary.get("requires_operator_confirmation") or combined_confirmation)
    mission_cand.update({
        "status": (
            "provisional_offline_mission_not_execution_authorized"
            if is_validated
            else "unvalidated_experimental_proposal_not_execution_authorized"
        ),
        "validation_status": validation_status,
        "requires_operator_confirmation": requires_confirm,
        "manual_confirmation_required": combined_confirmation,
        "excluded_obstacle_structures": summary.get("excluded_obstacle_structures", []),
        "automatic_geometry_status": summary["automatic_geometry_status"],
        "execution_authorized": False,
        "physical_robot_accessed": False,
        "gnss_used": False,
        "parameter_summary": summary,
        "assumed_parameters": assumed_params,
        "mandatory_parameter_counts": summary["mandatory_parameter_counts"],
    })

    return {
        "status": "PLANNED" if is_validated else "EXPERIMENTAL_PLANNED",
        "validation_status": validation_status,
        "automatic_geometry_status": summary["automatic_geometry_status"],
        "execution_authorized": False,
        "physical_robot_accessed": False,
        "gnss_used": False,
        "parameter_completion": summary,
        "geometry_model": plan_res["geometry_model"],
        "planner_request": plan_res["planner_request"],
        "planner_response": plan_res["planner_response"],
        "mission_candidate": mission_cand,
        "diagnostics": planning_geom.get("diagnostics", {}),
    }
