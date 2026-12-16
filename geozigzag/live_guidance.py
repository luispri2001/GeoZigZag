"""Live shadow acquisition guidance adapter reusing Phase 2.9 and farmer-friendly translations.

Reuses experiments.phase29.guidance.guidance verbatim without duplicating its
decision rules or threshold calculations. Never authorizes missions, stops
recording, or commands robot motion.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import importlib
import math
import threading
from typing import Any


def _load_phase29_guidance() -> Any | None:
    try:
        mod = importlib.import_module("experiments.phase29.guidance")
        return getattr(mod, "guidance", None)
    except Exception:
        return None


def _load_adaptive_poc_eligible() -> Any | None:
    try:
        mod = importlib.import_module("experiments.adaptive_acquisition_poc.evaluate")
        return getattr(mod, "eligible", None)
    except Exception:
        return None


def wrap_angle_rad(angle: float) -> float:
    return math.remainder(float(angle), math.tau)


@dataclass
class OrientationGuidanceState:
    """Tracks viewpoint turns relative to when longitudinal insufficiency appeared."""

    deficit_started: bool = False
    deficit_anchor_yaw_rad: float | None = None
    viewpoint_change_detected: bool = False
    recheck_after_orientation_change: bool = False
    last_orientation_change_deg: float = 0.0
    recheck_count: int = 0
    fresh_frames_since_turn: int = 0
    _lock: threading.RLock = field(default_factory=threading.RLock, init=False, repr=False, compare=False)

    def reset_for_deficit(self, current_yaw_rad: float | None) -> None:
        with self._lock:
            if not self.deficit_started:
                self.deficit_started = True
                self.deficit_anchor_yaw_rad = current_yaw_rad
                self.viewpoint_change_detected = False
                self.recheck_after_orientation_change = False
                self.last_orientation_change_deg = 0.0
                self.fresh_frames_since_turn = 0

    def clear_deficit(self) -> None:
        with self._lock:
            self.deficit_started = False
            self.deficit_anchor_yaw_rad = None
            self.viewpoint_change_detected = False
            self.recheck_after_orientation_change = False
            self.last_orientation_change_deg = 0.0
            self.fresh_frames_since_turn = 0

    def observe_yaw(
        self,
        current_yaw_rad: float | None,
        *,
        threshold_deg: float = 10.0,
        frame_processed: bool = False,
    ) -> bool:
        """Return True when a viewpoint rotation >= threshold_deg triggers re-evaluation."""
        with self._lock:
            if not self.deficit_started or current_yaw_rad is None:
                return False
            if self.deficit_anchor_yaw_rad is None:
                self.deficit_anchor_yaw_rad = float(current_yaw_rad)
                return False
            delta_deg = abs(math.degrees(wrap_angle_rad(float(current_yaw_rad) - self.deficit_anchor_yaw_rad)))
            self.last_orientation_change_deg = max(self.last_orientation_change_deg, delta_deg)
            if not self.viewpoint_change_detected and delta_deg >= threshold_deg:
                self.viewpoint_change_detected = True
                self.fresh_frames_since_turn = 1 if frame_processed else 0
                return True
            if self.viewpoint_change_detected and frame_processed:
                self.fresh_frames_since_turn += 1
            return False

    def mark_rechecked(self) -> None:
        with self._lock:
            if self.viewpoint_change_detected:
                self.recheck_after_orientation_change = True
                self.recheck_count += 1

    def as_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "deficit_started": self.deficit_started,
                "deficit_anchor_yaw_deg": round(math.degrees(self.deficit_anchor_yaw_rad), 2)
                if self.deficit_anchor_yaw_rad is not None
                else None,
                "viewpoint_change_detected": self.viewpoint_change_detected,
                "recheck_after_orientation_change": self.recheck_after_orientation_change,
                "orientation_change_deg": round(self.last_orientation_change_deg, 2),
                "recheck_count": self.recheck_count,
                "fresh_frames_since_turn": self.fresh_frames_since_turn,
            }


def _missing_info_checklist(
    *,
    geometry_result: dict[str, Any],
    phase29: dict[str, Any],
    sparse_diagnostic: dict[str, Any] | None,
) -> list[dict[str, Any]]:
    status = str(geometry_result.get("status") or "")
    params = geometry_result.get("parameters_by_status") or {}
    det = params.get("detected") or {}
    inf = params.get("inferred") or {}
    model = geometry_result.get("geometry_model") or {}
    partial = geometry_result.get("partial_estimates") or {}

    has_orientation = bool(
        "row_direction_deg" in det
        or "row_direction_deg" in inf
        or partial.get("row_direction_deg") is not None
        or (sparse_diagnostic and sparse_diagnostic.get("direction_deg") is not None)
    )
    has_spacing = bool(
        "row_spacing_m" in det
        or model.get("row_spacing_m") is not None
        or (sparse_diagnostic and sparse_diagnostic.get("spacing_m") is not None)
    )
    wall_count = int(model.get("wall_count") or partial.get("wall_count") or (sparse_diagnostic or {}).get("wall_count") or 0)
    multi_row = wall_count >= 3
    longitudinal_ok = status == "GEOMETRY_READY"
    ends_ok = bool(model.get("endpoints_all_observed")) if model else False

    return [
        {"item": "orientation", "label": "Row direction", "satisfied": has_orientation, "provenance": "detected" if "row_direction_deg" in det else ("inferred" if has_orientation else "missing")},
        {"item": "multi_row_support", "label": "3+ crop rows observed", "satisfied": multi_row, "provenance": "detected" if multi_row else "missing"},
        {"item": "row_spacing", "label": "Consistent row spacing", "satisfied": has_spacing and status != "ABSTAINED_SPACING_INCONSISTENT", "provenance": "detected" if "row_spacing_m" in det else ("inferred" if has_spacing else "missing")},
        {"item": "longitudinal_overlap", "label": "Along-row overlap gate", "satisfied": longitudinal_ok, "provenance": "detected" if longitudinal_ok else "missing"},
        {"item": "field_boundary", "label": "Field boundary & headlands", "satisfied": False, "provenance": "operator_review_required"},
        {"item": "row_ends", "label": "Physical row ends", "satisfied": ends_ok, "provenance": "observed" if ends_ok else "operator_review_required"},
    ]


def evaluate_live_guidance(
    *,
    geometry_result: dict[str, Any],
    valid_pairs: int,
    total_pairs: int,
    last_exposure_ns: int | None,
    config: dict[str, Any],
    diagnostics: dict[str, Any],
    orientation_state: OrientationGuidanceState,
    sparse_diagnostic: dict[str, Any] | None = None,
    recheck_triggered: bool = False,
) -> dict[str, Any]:
    """Produce Phase 2.9 contract output + farmer-readable live guidance envelope."""
    phase29_fn = _load_phase29_guidance()
    fit_payload = {
        "valid_pairs": int(valid_pairs),
        "n_images": int(total_pairs),
        "frames_last_ns": last_exposure_ns,
        "geometry": geometry_result,
    }
    if phase29_fn is None:
        raise RuntimeError("Phase 2.9 guidance adapter (experiments.phase29.guidance) is unavailable.")

    phase29 = phase29_fn(fit_payload, config)
    if recheck_triggered:
        orientation_state.mark_rechecked()

    p29_status = str(phase29.get("status"))
    geom_status = str(geometry_result.get("status") or "")
    evidence = phase29.get("evidence") or {}
    model = geometry_result.get("geometry_model") or {}

    alerts = diagnostics.get("alerts") or []
    critical_alert = next((a for a in alerts if a.get("severity") == "error"), None)
    stale_alert = next((a for a in alerts if a.get("code") == "STALE_DATA"), None)

    corroborated_poc = None
    eligible_fn = _load_adaptive_poc_eligible()
    if eligible_fn is not None and geom_status == "GEOMETRY_READY":
        ok_poc, poc_reasons = eligible_fn({"geometry": geometry_result})
        corroborated_poc = {"eligible": bool(ok_poc), "reasons": list(poc_reasons)}

    checklist = _missing_info_checklist(
        geometry_result=geometry_result,
        phase29=phase29,
        sparse_diagnostic=sparse_diagnostic,
    )
    missing_items = [item["label"] for item in checklist if not item["satisfied"]]

    if p29_status == "MORE_LONGITUDINAL_EVIDENCE":
        common_m = evidence.get("common_span_m")
        min_common_m = evidence.get("minimum_common_span_m")
        deficit_m = evidence.get("common_span_deficit_m")
        limiting = evidence.get("limiting_walls") or {}
        if critical_alert:
            headline = critical_alert["message"]
            action_hint = "Restore camera and position signals before continuing."
            priority_step = "CHECK_SENSORS"
            severity = "error"
        elif not orientation_state.recheck_after_orientation_change:
            headline = "Turn camera to face along the crop rows"
            action_hint = (
                "Rotate gently in place toward the row direction before driving farther. "
                "Keep the outer crop rows in view so the camera overlaps them."
            )
            priority_step = "CHANGE_VIEWPOINT_FIRST"
            severity = "warn"
        else:
            headline = "Move slowly along the crop rows"
            action_hint = (
                f"Viewpoint turned ({orientation_state.last_orientation_change_deg:.0f} deg) and geometry re-checked. "
                "Keep the limiting rows in view and advance slowly along the rows to add overlap."
            )
            priority_step = "EXTEND_ALONG_ROW"
            severity = "warn"
        detail = (
            f"Shared overlap is {common_m:.2f} m / {min_common_m:.2f} m needed (short by {deficit_m:.2f} m)."
            if common_m is not None and min_common_m is not None and deficit_m is not None
            else (phase29.get("reason") or "Shared along-row overlap is still below threshold.")
        )
        limiting_rows = sorted(
            {
                *(limiting.get("latest_start") or []),
                *(limiting.get("earliest_end") or []),
            }
        )
        if limiting_rows:
            labels = ", ".join(f"Row {int(idx) + 1}" for idx in limiting_rows)
            detail += f" Shortest overlap on {labels}."
    elif p29_status == "REVIEW_MISSION_CONSTRAINTS":
        orientation_state.clear_deficit()
        rows_detected = int(model.get("wall_count") or evidence.get("rows") or 0)
        spacing_m = model.get("row_spacing_m")
        dir_deg = model.get("row_direction_deg")
        if critical_alert:
            headline = critical_alert["message"]
            action_hint = "Sensor connection was interrupted. Review collected data or reconnect sensors."
            priority_step = "CHECK_SENSORS"
            severity = "error"
        else:
            headline = f"Row pattern detected ({rows_detected} rows)"
            parts = []
            if spacing_m is not None:
                parts.append(f"{float(spacing_m):.2f} m spacing")
            if dir_deg is not None:
                parts.append(f"{float(dir_deg):.1f} deg orientation")
            summary_txt = ", ".join(parts)
            action_hint = (
                f"Detected {summary_txt}. ".strip()
                + " Stop whenever ready, then confirm the field boundary, physical row ends, and headland clearance in Coverage review."
            )
            priority_step = "REVIEW_MISSION_CONSTRAINTS"
            severity = "ok"
        common_m = evidence.get("common_span_m")
        detail = (
            f"Observed shared row length: {float(common_m):.2f} m. Boundary, crop ends, and headlands still need operator confirmation."
            if common_m is not None
            else "Boundary, crop ends, and headlands require independent operator confirmation."
        )
    elif p29_status == "CHECK_SENSOR_INPUTS":
        if critical_alert:
            headline = critical_alert["message"]
            action_hint = "Verify camera, depth, and localization topics are active."
            severity = "error"
        elif stale_alert:
            headline = stale_alert["message"]
            action_hint = "Sensors are slow or paused; wait for synchronized frames."
            severity = "warn"
        else:
            headline = "Waiting for usable camera and position data"
            action_hint = "Point the camera obliquely across several crop rows at a gentle pace."
            severity = "neutral"
        priority_step = "CHECK_SENSORS"
        detail = phase29.get("reason") or "Zero paired RGB-D frames with causal pose yet."
    else:
        # REVIEW_GEOMETRIC_EVIDENCE: break down why full geometry hasn't converged yet
        if critical_alert:
            headline = critical_alert["message"]
            action_hint = "Check sensor connections before moving."
            severity = "error"
            priority_step = "CHECK_SENSORS"
        elif geom_status == "ABSTAINED_ORIENTATION_AMBIGUOUS":
            headline = "Row direction unclear — sweep smoothly across the rows"
            action_hint = "Avoid viewing corners only; face the camera at ~25–45 deg across 3+ parallel rows."
            severity = "warn"
            priority_step = "CHANGE_VIEWPOINT_ANGLE"
        elif geom_status == "ABSTAINED_SPACING_INCONSISTENT":
            headline = "Row spacing uneven — bring 3 adjacent rows cleanly into view"
            action_hint = "Move past gaps or clutter and keep three neighbouring rows clearly visible."
            severity = "warn"
            priority_step = "GATHER_ADJACENT_ROWS"
        else:
            travel = float(diagnostics.get("localization", {}).get("travel_m") or 0.0)
            if travel < 0.5:
                headline = "View rows and start a slow pass"
                action_hint = "Start at an angle showing multiple rows, then drive slowly forward across the row ends."
            else:
                headline = "Collecting initial row structure"
                action_hint = "Continue slowly across the row ends until three parallel rows appear."
            severity = "neutral"
            priority_step = "GATHER_INITIAL_PASS"
        detail = str(geometry_result.get("reason") or "Estimating field row pattern.")

    return {
        "phase29": phase29,
        "operator_recommendation": {
            "experimental": True,
            "shadow": True,
            "mission_approved": False,
            "auto_stop": False,
            "commands_robot": False,
            "status": p29_status,
            "priority_step": priority_step,
            "severity": severity,
            "headline": headline,
            "detail": detail,
            "action_hint": action_hint,
            "viewpoint_first_active": p29_status == "MORE_LONGITUDINAL_EVIDENCE" and not orientation_state.recheck_after_orientation_change,
            "recheck_after_orientation_change": orientation_state.recheck_after_orientation_change,
            "orientation_state": orientation_state.as_dict(),
            "deficits": {
                "common_span_m": evidence.get("common_span_m"),
                "minimum_common_span_m": evidence.get("minimum_common_span_m"),
                "common_span_deficit_m": evidence.get("common_span_deficit_m"),
                "contiguous_span_m": evidence.get("contiguous_span_m"),
                "minimum_contiguous_span_m": evidence.get("minimum_contiguous_span_m"),
                "contiguous_span_deficit_m": evidence.get("contiguous_span_deficit_m"),
                "limiting_walls": evidence.get("limiting_walls"),
            },
            "missing_items": missing_items,
            "checklist": checklist,
            "adaptive_stability": corroborated_poc,
        },
    }
