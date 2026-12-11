"""Evidence-based automatic localization source arbitration for GeoZigZag Phase 2."""

from __future__ import annotations

import math
from typing import Any

from .phase2_field_planner import _intersect_interval_sets

DEFAULT_SOURCE_SELECTION_CONFIG: dict[str, Any] = {
    "policy": "evidence_based",  # evidence_based | primary_preferred | best_gnss_rmse
    "min_odom_availability_fraction": 0.75,
    "min_gnss_epoch_coverage_fraction": 0.70,
    "max_attitude_failure_fraction": 0.20,
    "max_credible_alignment_rmse_rtk_m": 0.50,
    "max_credible_alignment_rmse_standard_m": 2.50,
    "max_credible_yaw_uncertainty_rtk_deg": 3.0,
    "max_credible_yaw_uncertainty_standard_deg": 6.0,
    "max_credible_unbridged_outage_coast_m": 1.50,
    "primary_tie_break_margin": 0.05,
}

_SOURCE_ORDER: tuple[str, ...] = ("primary_odom", "zed_odom", "wheel_odom")


def _longest_contiguous_common_span_m(gm: dict[str, Any]) -> float:
    if gm.get("longest_contiguous_observed_span_m") is not None:
        return max(0.0, float(gm["longest_contiguous_observed_span_m"]))
    common_ivs = gm.get("common_observed_coverage_intervals_m")
    if isinstance(common_ivs, list) and common_ivs:
        return max((max(0.0, float(iv[1]) - float(iv[0])) for iv in common_ivs if len(iv) >= 2), default=0.0)
    walls = gm.get("walls") or []
    if len(walls) >= 2 and all(w.get("observed_coverage_intervals_m") for w in walls):
        common = tuple((float(a), float(b)) for a, b in walls[0]["observed_coverage_intervals_m"])
        for wall in walls[1:]:
            common = _intersect_interval_sets(
                common,
                [(float(a), float(b)) for a, b in wall["observed_coverage_intervals_m"]],
            )
        if common:
            return max((max(0.0, float(b) - float(a)) for a, b in common), default=0.0)
    ext = gm.get("common_longitudinal_extent_m")
    if isinstance(ext, (list, tuple)) and len(ext) >= 2:
        return max(0.0, float(ext[1]) - float(ext[0]))
    return 0.0


def _score_candidate(
    src_key: str,
    align: dict[str, Any],
    *,
    accepted_gnss_epochs: int,
    stream_summary: dict[str, Any] | None,
    enu_frame_data: dict[str, Any] | None,
    enu_geom_result: dict[str, Any] | None,
    transform_stats: dict[str, Any] | None,
    has_perception_stage: bool,
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Compute credibility gate + multi-factor normalized sub-scores for one localization source."""
    rejection_reasons: list[str] = []

    stream_available = bool(stream_summary.get("available", align.get("valid", False))) if stream_summary else bool(align.get("valid", False))
    base_conv_valid = bool(stream_summary.get("base_conversion_valid", stream_available)) if stream_summary else bool(align.get("valid", False))
    if stream_summary and stream_summary.get("available") and not base_conv_valid:
        reason = stream_summary.get("base_conversion_reason") or "base_conversion_failed"
        rejection_reasons.append(f"invalid_base_frame_conversion:{reason}")

    align_valid = bool(align.get("valid"))
    if not align_valid:
        rejection_reasons.append(f"gnss_alignment_invalid:{align.get('reason', 'unavailable')}")
        return {
            "source_key": src_key,
            "credible": False,
            "rejection_reasons": rejection_reasons,
            "alignment_valid": False,
            "base_conversion_valid": base_conv_valid,
            "geometry_ready": False,
            "spacing_corroborated_multi_gap": False,
            "total_score": 0.0,
            "score_breakdown": {},
            "metrics": {"alignment_reason": align.get("reason")},
        }

    segs = align.get("segments") or []
    valid_segs = [s for s in segs if s.get("valid")]
    resets = int(align.get("localization_reset_segments_detected", len(segs) or 1))
    unaligned_segs = max(0, resets - int(align.get("aligned_segments", len(valid_segs))))

    dominant_tier = "standard_gnss"
    if any(s.get("dominant_tier") == "rtk_fixed" for s in valid_segs):
        dominant_tier = "rtk_fixed"
    elif any(s.get("dominant_tier") == "rtk_float" for s in valid_segs):
        dominant_tier = "rtk_float"
    is_rtk = dominant_tier in ("rtk_fixed", "rtk_float")

    final_rmse = float(align["final_rmse_m"])
    rigid_rmse = float(align.get("rigid_rmse_m", final_rmse))
    yaw_unc_deg = float(align["yaw_uncertainty_deg"])
    peak_outage_unc = float(align.get("peak_outage_position_uncertainty_m", final_rmse))
    unbridged_coast = float(align.get("unbridged_outage_coast_m", 0.0))

    matched_epochs = int(align.get("matched_gnss_epoch_count") or sum(int(s.get("pair_count", 0)) for s in valid_segs))
    inlier_epochs = int(align.get("inlier_gnss_epoch_count") or sum(int(s.get("inlier_count", 0)) for s in valid_segs))
    gnss_cov = (
        float(align["gnss_epoch_coverage_fraction"])
        if "gnss_epoch_coverage_fraction" in align
        else (float(matched_epochs / max(1, accepted_gnss_epochs)) if accepted_gnss_epochs > 0 else 1.0)
    )
    gnss_inlier_cov = float(inlier_epochs / max(1, accepted_gnss_epochs)) if accepted_gnss_epochs > 0 else 1.0

    # Frame/attitude/ENU retention metrics from perception reconstruction
    counts = (enu_frame_data or {}).get("counts") or {}
    paired_in_window = max(0, int(counts.get("paired_frames", 0)) - int(counts.get("excluded_outside_time_window", 0)))
    cam_info_drops = int(counts.get("dropped_no_exact_camera_info", 0)) + int(counts.get("dropped_camera_info_rgb_depth_transition", 0))
    eligible_pairs = max(0, paired_in_window - cam_info_drops)
    tilt_drops = int(counts.get("dropped_extreme_attitude_tilt", 0))
    tf_resolved = int(counts.get("tf_resolved_frames", 0))
    if eligible_pairs > 0:
        odom_avail = min(1.0, (tf_resolved + tilt_drops) / float(eligible_pairs))
        attitude_fail_frac = min(1.0, tilt_drops / float(eligible_pairs))
    else:
        odom_avail = 1.0 if enu_frame_data is not None or not has_perception_stage else 0.0
        attitude_fail_frac = 0.0

    stats_d = transform_stats or {}
    kept_obs = int(stats_d.get("kept_observations", counts.get("observations", 0)))
    dropped_obs = int(
        stats_d.get(
            "dropped_unaligned_segment_observations",
            int(counts.get("dropped_unaligned_segment_observations", 0))
            + int(counts.get("dropped_unsupported_gnss_outage_observations", 0))
            + int(counts.get("dropped_high_localization_uncertainty_observations", 0))
            + int(counts.get("dropped_unanchored_drift_odom_gap_observations", 0)),
        )
    )
    obs_denom = kept_obs + dropped_obs
    enu_obs_retention = (kept_obs / float(obs_denom)) if obs_denom > 0 else (1.0 if enu_frame_data is not None else 0.0)

    # Hard credibility checks
    if has_perception_stage and enu_frame_data is None:
        rejection_reasons.append("enu_reconstruction_unavailable")
    if eligible_pairs > 0 and odom_avail < float(cfg["min_odom_availability_fraction"]):
        rejection_reasons.append(
            f"low_odom_frame_availability:{odom_avail:.3f}<{float(cfg['min_odom_availability_fraction']):.2f}"
        )
    if eligible_pairs > 0 and attitude_fail_frac > float(cfg["max_attitude_failure_fraction"]):
        rejection_reasons.append(
            f"high_attitude_tilt_failure_fraction:{attitude_fail_frac:.3f}>{float(cfg['max_attitude_failure_fraction']):.2f}"
        )
    if accepted_gnss_epochs > 0 and gnss_cov < float(cfg["min_gnss_epoch_coverage_fraction"]):
        rejection_reasons.append(
            f"low_gnss_epoch_coverage:{gnss_cov:.3f}<{float(cfg['min_gnss_epoch_coverage_fraction']):.2f}"
        )
    max_rmse = float(cfg["max_credible_alignment_rmse_rtk_m"] if is_rtk else cfg["max_credible_alignment_rmse_standard_m"])
    if not math.isfinite(final_rmse) or final_rmse > max_rmse:
        rejection_reasons.append(f"high_gnss_alignment_rmse:{final_rmse:.4f}m>{max_rmse:.2f}m")
    max_yaw_unc = float(cfg["max_credible_yaw_uncertainty_rtk_deg"] if is_rtk else cfg["max_credible_yaw_uncertainty_standard_deg"])
    if not math.isfinite(yaw_unc_deg) or yaw_unc_deg > max_yaw_unc:
        rejection_reasons.append(f"high_yaw_uncertainty:{yaw_unc_deg:.3f}deg>{max_yaw_unc:.2f}deg")
    if unbridged_coast > float(cfg["max_credible_unbridged_outage_coast_m"]):
        rejection_reasons.append(
            f"excessive_unbridged_outage_coast:{unbridged_coast:.3f}m>{float(cfg['max_credible_unbridged_outage_coast_m']):.2f}m"
        )

    # Multi-factor weighted sub-scores in [0, 1]
    rmse_scale = 0.12 if is_rtk else 0.60
    yaw_scale = 0.50 if is_rtk else 2.00
    is_drift = str(align.get("mode", "")).startswith("gnss_drift_corrected")
    gnss_align_score = (
        0.45 * (1.0 / (1.0 + final_rmse / rmse_scale))
        + 0.35 * (1.0 / (1.0 + yaw_unc_deg / yaw_scale))
        + 0.20 * (0.85 if is_drift else 1.0)
    )

    continuity_factor = 1.0 / (1.0 + 0.35 * max(0, resets - 1) + 0.75 * unaligned_segs)
    continuity_cov_score = 0.45 * continuity_factor + 0.55 * (0.5 * odom_avail + 0.5 * min(1.0, gnss_inlier_cov))

    outage_rel_score = (
        0.45 * (1.0 / (1.0 + unbridged_coast / 0.50))
        + 0.30 * (1.0 / (1.0 + peak_outage_unc / 0.35))
        + 0.25 * enu_obs_retention
    )

    geom_ready = False
    multi_gap = False
    wall_count = 0
    contig_span = 0.0
    spacing_rms = None
    mean_line_rmse = None
    excluded_obstacles_count = 0
    dom_weight_frac = 1.0

    geom_status = (enu_geom_result or {}).get("status")
    gm = (enu_geom_result or {}).get("geometry_model")
    if geom_status == "GEOMETRY_READY" and isinstance(gm, dict):
        geom_ready = True
        walls = gm.get("walls") or []
        wall_count = int(gm.get("wall_count", len(walls)))
        spacings = gm.get("spacings_m") or []
        multi_gap = bool(gm.get("spacing_corroborated_multi_gap", wall_count >= 3 and len(spacings) >= 2))
        contig_span = _longest_contiguous_common_span_m(gm)
        spacing_rms = float(gm.get("spacing_residual_rms_m", 0.0))
        rmses = [float(w["line_rmse_m"]) for w in walls if w.get("line_rmse_m") is not None]
        mean_line_rmse = (sum(rmses) / len(rmses)) if rmses else 0.10
        excluded_obstacles_count = len(gm.get("excluded_obstacle_structures") or [])
        dom_meta = gm.get("dominant_pattern_extraction") or {}
        dom_weight_frac = float(dom_meta.get("dominant_weight_fraction", 1.0))

        geom_score = (
            0.30 * (1.0 if multi_gap else 0.55)
            + 0.30 * min(1.0, contig_span / 5.0)
            + 0.15 * (1.0 / (1.0 + spacing_rms / 0.05))
            + 0.15 * (1.0 / (1.0 + mean_line_rmse / 0.10))
            + 0.10 * (dom_weight_frac / (1.0 + 0.15 * excluded_obstacles_count))
        )
    else:
        partial = (enu_geom_result or {}).get("partial_estimates") or {}
        cand_walls = partial.get("wall_candidates") or []
        wall_count = len(cand_walls)
        has_dir = (partial.get("row_direction") or {}).get("value_deg") is not None
        geom_score = min(0.25, 0.08 * (1 if has_dir else 0) + 0.05 * min(3, wall_count))

    if has_perception_stage:
        total_score = (
            0.25 * gnss_align_score
            + 0.25 * continuity_cov_score
            + 0.15 * outage_rel_score
            + 0.35 * geom_score
        )
        breakdown = {
            "gnss_alignment": round(gnss_align_score, 4),
            "continuity_and_coverage": round(continuity_cov_score, 4),
            "outage_reliability": round(outage_rel_score, 4),
            "geometric_coherence": round(geom_score, 4),
        }
    else:
        total_score = (
            (0.25 / 0.65) * gnss_align_score
            + (0.25 / 0.65) * continuity_cov_score
            + (0.15 / 0.65) * outage_rel_score
        )
        breakdown = {
            "gnss_alignment": round(gnss_align_score, 4),
            "continuity_and_coverage": round(continuity_cov_score, 4),
            "outage_reliability": round(outage_rel_score, 4),
        }

    return {
        "source_key": src_key,
        "credible": len(rejection_reasons) == 0,
        "rejection_reasons": rejection_reasons,
        "alignment_valid": True,
        "base_conversion_valid": base_conv_valid,
        "geometry_status": geom_status,
        "geometry_ready": geom_ready,
        "spacing_corroborated_multi_gap": multi_gap,
        "total_score": float(total_score),
        "score_breakdown": breakdown,
        "metrics": {
            "alignment_mode": align.get("mode"),
            "dominant_gnss_tier": dominant_tier,
            "final_rmse_m": final_rmse,
            "rigid_rmse_m": rigid_rmse,
            "yaw_uncertainty_deg": yaw_unc_deg,
            "reset_segments_detected": resets,
            "aligned_segments": len(valid_segs),
            "unaligned_segments": unaligned_segs,
            "gnss_epoch_coverage_fraction": float(gnss_cov),
            "gnss_inlier_coverage_fraction": float(gnss_inlier_cov),
            "odom_availability_fraction": float(odom_avail),
            "attitude_failure_fraction": float(attitude_fail_frac),
            "enu_obs_retention_fraction": float(enu_obs_retention),
            "unbridged_outage_coast_m": float(unbridged_coast),
            "peak_outage_position_uncertainty_m": float(peak_outage_unc),
            "wall_count": wall_count,
            "longest_contiguous_observed_span_m": float(contig_span),
            "spacing_residual_rms_m": spacing_rms,
            "mean_line_rmse_m": mean_line_rmse,
            "excluded_obstacle_structures": excluded_obstacles_count,
            "dominant_weight_fraction": float(dom_weight_frac),
        },
    }


def select_localization_source_by_evidence(
    *,
    gnss_localization: dict[str, Any],
    gnss_quality_report: dict[str, Any] | None = None,
    odom_report: dict[str, Any] | None = None,
    enu_frame_data_by_source: dict[str, dict[str, Any]] | None = None,
    enu_geom_by_source: dict[str, dict[str, Any]] | None = None,
    transform_stats_by_source: dict[str, dict[str, Any]] | None = None,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Arbitrate among aligned ENU odometry candidates without blindly preferring EKF or lowest RMSE."""
    gnss_cfg = dict((config or {}).get("gnss") or {})
    cfg = {
        **DEFAULT_SOURCE_SELECTION_CONFIG,
        **gnss_cfg.get("source_selection_params", {}),
    }
    policy = str(gnss_cfg.get("source_selection", cfg["policy"])).strip().lower()
    if policy not in ("evidence_based", "primary_preferred", "best_gnss_rmse"):
        raise ValueError(f"Unsupported gnss.source_selection policy: {policy!r}.")

    per_src_align = gnss_localization.get("per_source_alignments") or {}
    accepted_epochs = int((gnss_quality_report or {}).get("counts", {}).get("accepted_epochs", 0))
    odom_streams = (odom_report or {}).get("streams") or {}
    has_perception = enu_geom_by_source is not None

    candidates: dict[str, dict[str, Any]] = {}
    for src_key in _SOURCE_ORDER:
        align = per_src_align.get(src_key) or {"source_key": src_key, "valid": False, "reason": "stream_unavailable"}
        cand = _score_candidate(
            src_key,
            align,
            accepted_gnss_epochs=accepted_epochs,
            stream_summary=odom_streams.get(src_key),
            enu_frame_data=(enu_frame_data_by_source or {}).get(src_key),
            enu_geom_result=(enu_geom_by_source or {}).get(src_key),
            transform_stats=(transform_stats_by_source or {}).get(src_key),
            has_perception_stage=has_perception,
            cfg=cfg,
        )
        candidates[src_key] = cand

    valid_aligned = [k for k in _SOURCE_ORDER if candidates[k]["alignment_valid"] and candidates[k]["base_conversion_valid"]]
    credible_sources = [k for k in _SOURCE_ORDER if candidates[k]["credible"]]
    rejected_sources = {k: candidates[k]["rejection_reasons"] for k in _SOURCE_ORDER if not candidates[k]["credible"]}

    selected: str | None = None
    tie_breaker_applied = False
    reason: str
    status: str

    if policy == "primary_preferred":
        if "primary_odom" in valid_aligned:
            selected = "primary_odom"
            reason = "Selected primary_odom via explicit primary_preferred policy."
        elif valid_aligned:
            selected = min(valid_aligned, key=lambda k: candidates[k]["metrics"]["final_rmse_m"])
            reason = f"Selected {selected} (lowest GNSS RMSE fallback under primary_preferred)."
        else:
            reason = "No odometry source passed GNSS alignment."
        status = "SELECTED" if selected else "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE"

    elif policy == "best_gnss_rmse":
        if valid_aligned:
            selected = min(
                valid_aligned,
                key=lambda k: (candidates[k]["metrics"]["final_rmse_m"], 0 if k == "primary_odom" else 1),
            )
            reason = f"Selected {selected} via explicit best_gnss_rmse policy."
        else:
            reason = "No odometry source passed GNSS alignment."
        status = "SELECTED" if selected else "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE"

    else:  # evidence_based
        if not credible_sources:
            status = "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE"
            reason = "All localization sources failed multi-factor credibility checks: " + "; ".join(
                f"{k}={reasons}" for k, reasons in rejected_sources.items() if reasons
            )
        else:
            ranked = sorted(
                credible_sources,
                key=lambda k: (
                    candidates[k]["total_score"],
                    1 if k == "primary_odom" else 0,
                ),
                reverse=True,
            )
            best_key = ranked[0]
            best = candidates[best_key]
            margin = float(cfg["primary_tie_break_margin"])
            prim = candidates.get("primary_odom")
            if (
                best_key != "primary_odom"
                and prim is not None
                and prim["credible"]
                and prim["geometry_ready"] == best["geometry_ready"]
                and prim["spacing_corroborated_multi_gap"] == best["spacing_corroborated_multi_gap"]
                and prim["total_score"] >= best["total_score"] - margin
            ):
                selected = "primary_odom"
                tie_breaker_applied = True
                reason = (
                    f"Selected primary_odom via tie-breaker within {margin:.2f} of top candidate "
                    f"{best_key} ({prim['total_score']:.3f} vs {best['total_score']:.3f})."
                )
            else:
                selected = best_key
                reason = (
                    f"Selected {selected} (score={best['total_score']:.3f}, "
                    f"rmse={best['metrics']['final_rmse_m']:.4f}m, "
                    f"odom_avail={best['metrics']['odom_availability_fraction']:.3f}, "
                    f"geom={best['geometry_status']})."
                )
            status = "SELECTED"

    for k, cand in candidates.items():
        cand["selected"] = k == selected

    return {
        "policy": policy,
        "status": status,
        "selected_odom_source": selected,
        "selection_reason": reason,
        "primary_tie_breaker_applied": tie_breaker_applied,
        "credible_sources": credible_sources,
        "rejected_sources": rejected_sources,
        "ranking": sorted(
            _SOURCE_ORDER,
            key=lambda k: (1 if candidates[k]["credible"] else 0, candidates[k]["total_score"]),
            reverse=True,
        ),
        "candidates": candidates,
        "thresholds": {
            k: cfg[k]
            for k in (
                "min_odom_availability_fraction",
                "min_gnss_epoch_coverage_fraction",
                "max_attitude_failure_fraction",
                "max_credible_alignment_rmse_rtk_m",
                "max_credible_alignment_rmse_standard_m",
                "max_credible_yaw_uncertainty_rtk_deg",
                "max_credible_yaw_uncertainty_standard_deg",
                "max_credible_unbridged_outage_coast_m",
                "primary_tie_break_margin",
            )
        },
    }
