"""Geographic bridge between Phase 3B active reconnaissance and GeoZigZag's GPS pipeline.

All functions in this module are strictly sensor-only and geographic (WGS84 / ENU):
- Never imports, reads, or infers Gazebo ground truth.
- Reuses ``geozigzag.geometry`` for WGS84 <-> ENU conversions.
- Reuses ``geozigzag.robot_coverage.generate_robot_coverage`` for mission planning.
- Reuses ``geozigzag.export.export_route_bundle`` for standard GPS mission export
  (CSV, ROS YAML compatible with Wildboar ``logged_waypoint_follower.py``, GeoJSON,
  and ArduPilot QGC WPL 110).
"""

from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Any

import numpy as np

from .export import export_route_bundle
from .geometry import ll_to_xy, normalize_angle, xy_to_ll
from .robot import RobotProfile
from .robot_coverage import generate_robot_coverage


DEFAULT_ROBOT_RADIUS_M = 0.30
DEFAULT_MIN_CLEARANCE_M = 0.06
DEFAULT_HEADLAND_M = 1.15
DEFAULT_ROW_EXIT_MARGIN_M = 0.85
DEFAULT_POINT_SPACING_M = 0.50


def survey_xy_to_enu(x_s: float, y_s: float, origin_yaw_enu_rad: float) -> tuple[float, float]:
    """Rotate a survey-frame point (x_s, y_s) into local ENU (east_m, north_m)."""
    c0 = math.cos(origin_yaw_enu_rad)
    s0 = math.sin(origin_yaw_enu_rad)
    east_m = c0 * float(x_s) - s0 * float(y_s)
    north_m = s0 * float(x_s) + c0 * float(y_s)
    return east_m, north_m


def enu_xy_to_survey(east_m: float, north_m: float, origin_yaw_enu_rad: float) -> tuple[float, float]:
    """Rotate a local ENU point (east_m, north_m) into survey frame (x_s, y_s)."""
    c0 = math.cos(origin_yaw_enu_rad)
    s0 = math.sin(origin_yaw_enu_rad)
    x_s = c0 * float(east_m) + s0 * float(north_m)
    y_s = -s0 * float(east_m) + c0 * float(north_m)
    return x_s, y_s


def survey_xy_to_wgs84(x_s: float, y_s: float, anchor: dict[str, Any]) -> list[float]:
    """Convert survey-frame (x_s, y_s) to WGS84 [latitude, longitude]."""
    origin = anchor["origin_wgs84"]
    oyaw = float(anchor["origin_yaw_enu_rad"])
    east_m, north_m = survey_xy_to_enu(x_s, y_s, oyaw)
    lat, lon = xy_to_ll(east_m, north_m, float(origin[0]), float(origin[1]))
    return [float(lat), float(lon)]


def survey_angle_to_enu_rad(angle_rad: float, origin_yaw_enu_rad: float) -> float:
    """Convert survey-frame row direction angle_rad (CCW from +x_s) to ENU yaw (CCW from East)."""
    return float(normalize_angle(float(origin_yaw_enu_rad) + float(angle_rad)))


def enu_yaw_to_bearing_deg(psi_enu_rad: float) -> float:
    """Convert ENU yaw (CCW from East) to GeoZigZag row_direction_deg (CW from North, [0, 180))."""
    return float((90.0 - math.degrees(float(psi_enu_rad))) % 180.0)


def bearing_deg_to_enu_rad(
    bearing_deg: float, reference_psi_rad: float | None = None
) -> float:
    """Convert GeoZigZag compass bearing CW from North to ENU yaw CCW from East.

    When ``reference_psi_rad`` is supplied, selects whichever of the two antiparallel
    directions (``psi`` or ``psi + pi``) stays aligned with the reference so small
    operator bearing edits do not invert row start/end order.
    """
    psi = normalize_angle(math.radians(90.0 - float(bearing_deg)))
    if reference_psi_rad is not None:
        alt = normalize_angle(psi + math.pi)
        if abs(normalize_angle(alt - reference_psi_rad)) < abs(
            normalize_angle(psi - reference_psi_rad)
        ):
            return float(alt)
    return float(psi)


def row_sq_to_enu(s_m: float, q_m: float, psi_enu_rad: float) -> tuple[float, float]:
    """Convert row coordinates (along s_m, lateral q_m) to local ENU (east_m, north_m)."""
    return survey_xy_to_enu(s_m, q_m, psi_enu_rad)


def row_sq_to_wgs84(
    s_m: float, q_m: float, origin_wgs84: tuple[float, float] | list[float], psi_enu_rad: float
) -> list[float]:
    """Convert row coordinates (s_m, q_m) directly to WGS84 [latitude, longitude]."""
    east_m, north_m = row_sq_to_enu(s_m, q_m, psi_enu_rad)
    lat, lon = xy_to_ll(east_m, north_m, float(origin_wgs84[0]), float(origin_wgs84[1]))
    return [float(lat), float(lon)]


def _validate_anchor(anchor: dict[str, Any] | None) -> dict[str, Any]:
    if not isinstance(anchor, dict):
        raise ValueError(
            "Reconnaissance lacks a geographic_anchor (GNSS+IMU fix required for WGS84 georeferencing)."
        )
    for key, expected in (("datum", "WGS84"), ("frame", "ENU"), ("pose_source", "gnss_imu")):
        if anchor.get(key, expected) != expected:
            raise ValueError(f"Unsupported geographic_anchor.{key}, expected {expected}")
    origin = anchor.get("origin_wgs84")
    if (
        not isinstance(origin, (list, tuple))
        or len(origin) != 2
        or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in origin)
        or not (-85.0 <= float(origin[0]) <= 85.0 and -180.0 <= float(origin[1]) <= 180.0)
    ):
        raise ValueError("geographic_anchor.origin_wgs84 must be a valid [latitude, longitude] pair.")
    oyaw = anchor.get("origin_yaw_enu_rad")
    if isinstance(oyaw, bool) or not isinstance(oyaw, (int, float)) or not math.isfinite(oyaw):
        raise ValueError("geographic_anchor.origin_yaw_enu_rad must be finite.")
    return {
        "datum": str(anchor.get("datum") or "WGS84"),
        "frame": str(anchor.get("frame") or "ENU"),
        "origin_wgs84": [float(origin[0]), float(origin[1])],
        "origin_yaw_enu_rad": float(oyaw),
        "pose_source": str(anchor.get("pose_source") or "gnss_imu"),
    }


def _compute_field_polygon_wgs84(
    origin_wgs84: list[float],
    psi_enu_rad: float,
    s_start_m: float,
    s_end_m: float,
    row_offsets_m: list[float],
    *,
    headland_m: float,
    clearance_m: float,
    row_exit_margin_m: float,
) -> list[list[float]]:
    """Build a rectangular WGS84 field polygon whose inset working area matches the crop corridor.

    ``geozigzag.robot_coverage`` computes:
    - ``allowed = field.buffer(-clearance_m)``
    - ``work = field.buffer(-(clearance_m + headland_m))``

    By padding the working span ``[s_start - row_exit_margin_m, s_end + row_exit_margin_m]``
    and lateral bounds ``[min(q) - lateral_pad, max(q) + lateral_pad]`` by
    ``headland_m + clearance_m``, the original coverage planner naturally places
    aisle entrances/exits ``row_exit_margin_m`` clear of the crop ends and verifies
    headland turns inside the ``headland_m`` apron.
    """
    pad = float(headland_m) + float(clearance_m)
    s_min = float(s_start_m) - float(row_exit_margin_m) - pad
    s_max = float(s_end_m) + float(row_exit_margin_m) + pad
    q_min = min(row_offsets_m) - 0.50 - pad
    q_max = max(row_offsets_m) + 0.50 + pad
    corners_sq = [
        (s_min, q_min),
        (s_max, q_min),
        (s_max, q_max),
        (s_min, q_max),
    ]
    return [row_sq_to_wgs84(s, q, origin_wgs84, psi_enu_rad) for s, q in corners_sq]


def _rebuild_derived_geometry(
    origin_wgs84: list[float],
    psi_enu_rad: float,
    s_start_m: float,
    s_end_m: float,
    row_offsets_m: list[float],
    *,
    row_support: list[int] | None = None,
    row_bilateral: list[bool] | None = None,
    row_uncertainty_m: list[float] | None = None,
    disabled_aisles: set[int] | None = None,
    robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    headland_m: float = DEFAULT_HEADLAND_M,
    row_exit_margin_m: float = DEFAULT_ROW_EXIT_MARGIN_M,
) -> dict[str, Any]:
    if len(row_offsets_m) < 2:
        raise ValueError("At least two crop rows are required to define an agricultural aisle.")
    if float(s_end_m) - float(s_start_m) < 0.5:
        raise ValueError("Row length (s_end_m - s_start_m) must be at least 0.5 m.")

    # Keep rows sorted by lateral offset q while preserving per-row diagnostics when lengths match.
    order = sorted(range(len(row_offsets_m)), key=lambda idx: float(row_offsets_m[idx]))
    sorted_offsets = [float(row_offsets_m[i]) for i in order]
    for a, b in zip(sorted_offsets, sorted_offsets[1:]):
        if b - a < 0.25:
            raise ValueError("Adjacent crop rows must be separated by at least 0.25 m.")

    rows_out: list[dict[str, Any]] = []
    for out_idx, orig_idx in enumerate(order):
        q_m = sorted_offsets[out_idx]
        p0 = row_sq_to_wgs84(s_start_m, q_m, origin_wgs84, psi_enu_rad)
        p1 = row_sq_to_wgs84(s_end_m, q_m, origin_wgs84, psi_enu_rad)
        row_entry: dict[str, Any] = {
            "row_index": out_idx,
            "offset_m": round(q_m, 4),
            "s_start_m": round(float(s_start_m), 4),
            "s_end_m": round(float(s_end_m), 4),
            "endpoints_wgs84": [p0, p1],
        }
        if row_support is not None and orig_idx < len(row_support):
            row_entry["support"] = int(row_support[orig_idx])
        if row_bilateral is not None and orig_idx < len(row_bilateral):
            row_entry["bilateral"] = bool(row_bilateral[orig_idx])
        if row_uncertainty_m is not None and orig_idx < len(row_uncertainty_m):
            row_entry["uncertainty_m"] = round(float(row_uncertainty_m[orig_idx]), 4)
        rows_out.append(row_entry)

    disabled = disabled_aisles or set()
    aisles_out: list[dict[str, Any]] = []
    s_mid = 0.5 * (float(s_start_m) + float(s_end_m))
    for aisle_idx, (q_left, q_right) in enumerate(zip(sorted_offsets, sorted_offsets[1:])):
        width_m = q_right - q_left
        center_q_m = 0.5 * (q_left + q_right)
        wall_clearance_m = 0.5 * width_m - float(robot_radius_m)
        navigable = bool(width_m > 0.0 and wall_clearance_m >= float(min_clearance_m))
        enabled = navigable and (aisle_idx not in disabled)
        aisles_out.append(
            {
                "aisle_index": aisle_idx,
                "left_row_index": aisle_idx,
                "right_row_index": aisle_idx + 1,
                "left_row_offset_m": round(q_left, 4),
                "right_row_offset_m": round(q_right, 4),
                "width_m": round(width_m, 4),
                "center_q_m": round(center_q_m, 4),
                "wall_clearance_m": round(wall_clearance_m, 4),
                "navigable": navigable,
                "enabled": enabled,
                "center_wgs84": row_sq_to_wgs84(s_mid, center_q_m, origin_wgs84, psi_enu_rad),
                "centerline_wgs84": [
                    row_sq_to_wgs84(s_start_m, center_q_m, origin_wgs84, psi_enu_rad),
                    row_sq_to_wgs84(s_end_m, center_q_m, origin_wgs84, psi_enu_rad),
                ],
            }
        )

    polygon_wgs84 = _compute_field_polygon_wgs84(
        origin_wgs84,
        psi_enu_rad,
        s_start_m,
        s_end_m,
        sorted_offsets,
        headland_m=headland_m,
        clearance_m=robot_radius_m,
        row_exit_margin_m=row_exit_margin_m,
    )
    pitches_m = [round(b - a, 4) for a, b in zip(sorted_offsets, sorted_offsets[1:])]
    return {
        "row_direction_deg": round(enu_yaw_to_bearing_deg(psi_enu_rad), 4),
        "row_psi_enu_rad": float(psi_enu_rad),
        "s_start_m": round(float(s_start_m), 4),
        "s_end_m": round(float(s_end_m), 4),
        "row_length_m": round(float(s_end_m) - float(s_start_m), 4),
        "row_offsets_m": [round(v, 4) for v in sorted_offsets],
        "pitches_m": pitches_m,
        "median_pitch_m": round(float(np.median(pitches_m)), 4),
        "rows": rows_out,
        "aisles": aisles_out,
        "polygon_wgs84": polygon_wgs84,
    }


def build_geographic_reconstruction(
    decision: dict[str, Any],
    *,
    robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    headland_m: float = DEFAULT_HEADLAND_M,
    row_exit_margin_m: float = DEFAULT_ROW_EXIT_MARGIN_M,
) -> dict[str, Any]:
    """Transform a Phase 3B reconnaissance ``decision.json`` into WGS84 field geometry.

    Preserves the immutable automatic detection under ``detected`` alongside the
    current active geometry so operators can inspect, edit, or reset any parameter.
    """
    anchor = _validate_anchor(decision.get("geographic_anchor"))
    final_fit = decision.get("final_fit") or {}
    offsets = final_fit.get("offsets_m") or []
    spans = final_fit.get("spans_m") or []
    if len(offsets) < 2 or len(spans) != len(offsets):
        raise ValueError("Reconnaissance final_fit does not contain at least 2 valid crop rows.")

    angle_rad = float(final_fit["angle_rad"])
    psi_enu_rad = survey_angle_to_enu_rad(angle_rad, anchor["origin_yaw_enu_rad"])
    starts = [float(sp[0]) for sp in spans]
    ends = [float(sp[1]) for sp in spans]
    s_start_m = float(np.median(starts))
    s_end_m = float(np.percentile(ends, 75))

    derived = _rebuild_derived_geometry(
        anchor["origin_wgs84"],
        psi_enu_rad,
        s_start_m,
        s_end_m,
        [float(q) for q in offsets],
        row_support=final_fit.get("support"),
        row_bilateral=final_fit.get("bilateral"),
        row_uncertainty_m=final_fit.get("uncertainty_m"),
        robot_radius_m=robot_radius_m,
        min_clearance_m=min_clearance_m,
        headland_m=headland_m,
        row_exit_margin_m=row_exit_margin_m,
    )

    history = decision.get("history") or []
    views_wgs84: list[list[float]] = []
    robot_last_wgs84: list[float] | None = None
    robot_last_yaw_enu: float | None = None
    for item in history:
        pt = item.get("pose_wgs84")
        if pt is None and isinstance(item.get("pose"), (list, tuple)) and len(item["pose"]) >= 2:
            pt = survey_xy_to_wgs84(float(item["pose"][0]), float(item["pose"][1]), anchor)
        if pt is not None:
            views_wgs84.append([float(pt[0]), float(pt[1])])
            robot_last_wgs84 = [float(pt[0]), float(pt[1])]
        if item.get("yaw_enu_rad") is not None:
            robot_last_yaw_enu = float(item["yaw_enu_rad"])
        elif isinstance(item.get("pose"), (list, tuple)) and len(item["pose"]) >= 3:
            robot_last_yaw_enu = float(
                normalize_angle(anchor["origin_yaw_enu_rad"] + float(item["pose"][2]))
            )

    bilateral_flags = [bool(flag) for flag in (final_fit.get("bilateral") or [])]
    return {
        "schema": "geozigzag-auto-recon-geo-v1",
        "longitudinal": {**(decision.get("longitudinal") or {
            "status":"indeterminate","reason":"Missing endpoint evidence. Extend reconnaissance or explicitly confirm length."
        }), "observed_length_m":s_end_m-s_start_m},
        "ground_truth_used": False,
        "status": str(decision.get("status") or "unknown"),
        "reason": str(decision.get("reason") or ""),
        "reliable": bool(final_fit.get("reliable", False)),
        "geographic_anchor": anchor,
        "observations": int(decision.get("observations") or len(history)),
        "travel_m": float(decision.get("travel_m") or 0.0),
        "elapsed_wall_s": float(decision.get("elapsed_wall_s") or 0.0),
        "bilateral_rows": sum(1 for flag in bilateral_flags if flag),
        "total_rows": len(offsets),
        "views_wgs84": views_wgs84,
        "robot_pose_wgs84": robot_last_wgs84 or anchor["origin_wgs84"],
        "robot_yaw_enu_rad": (
            robot_last_yaw_enu if robot_last_yaw_enu is not None else anchor["origin_yaw_enu_rad"]
        ),
        "edited": False,
        "detected": copy.deepcopy(derived),
        **derived,
    }


def apply_geometry_edits(
    recon_geo: dict[str, Any],
    edits: dict[str, Any] | None,
    *,
    robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    headland_m: float = DEFAULT_HEADLAND_M,
    row_exit_margin_m: float = DEFAULT_ROW_EXIT_MARGIN_M,
) -> dict[str, Any]:
    """Apply operator review edits (bearing, row length/span, row offsets/pitches, aisle toggles)."""
    updated = copy.deepcopy(recon_geo)
    if not edits:
        return updated

    origin_wgs84 = updated["geographic_anchor"]["origin_wgs84"]
    base_psi = float(updated["detected"]["row_psi_enu_rad"])

    psi_enu_rad = float(updated["row_psi_enu_rad"])
    if edits.get("row_direction_deg") is not None:
        bearing = float(edits["row_direction_deg"])
        if not math.isfinite(bearing):
            raise ValueError("row_direction_deg must be finite.")
        psi_enu_rad = bearing_deg_to_enu_rad(bearing, reference_psi_rad=base_psi)

    s_start_m = float(edits["s_start_m"]) if edits.get("s_start_m") is not None else float(updated["s_start_m"])
    if edits.get("s_end_m") is not None:
        s_end_m = float(edits["s_end_m"])
    elif edits.get("row_length_m") is not None:
        s_end_m = s_start_m + float(edits["row_length_m"])
    else:
        s_end_m = float(updated["s_end_m"])

    if edits.get("row_offsets_m") is not None:
        offsets = [float(v) for v in edits["row_offsets_m"]]
    elif edits.get("pitches_m") is not None:
        pitches = [float(v) for v in edits["pitches_m"]]
        if not pitches or any(not math.isfinite(p) or p < 0.25 for p in pitches):
            raise ValueError("Each edited pitch must be finite and at least 0.25 m.")
        q0 = float(updated["row_offsets_m"][0])
        offsets = [q0]
        for pitch in pitches:
            offsets.append(offsets[-1] + pitch)
    else:
        offsets = [float(v) for v in updated["row_offsets_m"]]

    disabled_aisles = set(int(i) for i in (edits.get("disabled_aisles") or []))
    if edits.get("enabled_aisles") is not None:
        enabled_set = set(int(i) for i in edits["enabled_aisles"])
        disabled_aisles = {i for i in range(len(offsets) - 1) if i not in enabled_set}

    det_rows = updated["detected"].get("rows") or []
    derived = _rebuild_derived_geometry(
        origin_wgs84,
        psi_enu_rad,
        s_start_m,
        s_end_m,
        offsets,
        row_support=[r["support"] for r in det_rows if "support" in r] if len(det_rows) == len(offsets) else None,
        row_bilateral=[r["bilateral"] for r in det_rows if "bilateral" in r] if len(det_rows) == len(offsets) else None,
        row_uncertainty_m=[r["uncertainty_m"] for r in det_rows if "uncertainty_m" in r] if len(det_rows) == len(offsets) else None,
        disabled_aisles=disabled_aisles,
        robot_radius_m=robot_radius_m,
        min_clearance_m=min_clearance_m,
        headland_m=headland_m,
        row_exit_margin_m=row_exit_margin_m,
    )
    updated.update(derived)
    updated["edited"] = True
    return updated


def _select_best_start_corner(
    *,
    polygon_wgs84: list[list[float]],
    row_spacing_m: float,
    point_spacing_m: float,
    row_direction_deg: float,
    robot: RobotProfile,
    lane_anchors: list[list[float]],
    crop_walls: list[list[list[float]]],
    robot_pose_wgs84: list[float],
) -> tuple[str, dict[str, Any]]:
    """Choose the GeoZigZag start_corner whose first waypoint is nearest the robot's GPS pose."""
    best_corner: str | None = None
    best_plan: dict[str, Any] | None = None
    best_dist = float("inf")
    last_error: Exception | None = None
    for corner in ("sw", "nw", "se", "ne"):
        try:
            plan = generate_robot_coverage(
                vertices=polygon_wgs84,
                row_spacing_m=row_spacing_m,
                point_spacing_m=point_spacing_m,
                row_direction_deg=row_direction_deg,
                start_corner=corner,
                robot=robot,
                crop_walls=crop_walls,
                lane_anchors=lane_anchors,
            )
        except Exception as exc:
            last_error = exc
            continue
        wp0 = plan["waypoints"][0]
        dx, dy = ll_to_xy(
            wp0["latitude"], wp0["longitude"], robot_pose_wgs84[0], robot_pose_wgs84[1]
        )
        dist = math.hypot(dx, dy)
        if dist < best_dist:
            best_dist = dist
            best_corner = corner
            best_plan = plan
    if best_plan is None or best_corner is None:
        raise ValueError(f"Could not generate coverage plan from any corner: {last_error}")
    return best_corner, best_plan


def plan_gps_mission_from_recon(
    recon_geo: dict[str, Any],
    edits: dict[str, Any] | None = None,
    *,
    point_spacing_m: float = DEFAULT_POINT_SPACING_M,
    headland_m: float = DEFAULT_HEADLAND_M,
    clearance_m: float = DEFAULT_ROBOT_RADIUS_M,
    row_exit_margin_m: float = DEFAULT_ROW_EXIT_MARGIN_M,
    min_aisle_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    robot_kind: str = "skid_steer",
    wheelbase_m: float = 0.65,
    max_steering_deg: float = 30.0,
    start_corner: str | None = "auto",
    export_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Generate and optionally export a standard GeoZigZag WGS84 GPS mission from recon geometry.

    Calls the original ``geozigzag.robot_coverage.generate_robot_coverage`` with
    variable per-aisle ``lane_anchors`` and physical ``crop_walls``, and exports
    through ``geozigzag.export.export_route_bundle``.
    """
    effective = apply_geometry_edits(
        recon_geo,
        edits,
        robot_radius_m=clearance_m,
        min_clearance_m=min_aisle_clearance_m,
        headland_m=headland_m,
        row_exit_margin_m=row_exit_margin_m,
    )
    evidence=effective.get("longitudinal") or {}
    review=edits or {}
    length=effective["row_length_m"]
    if review.get("confirm_length") is True:
        if (type(review.get("row_length_m")) not in (int,float) or not math.isfinite(length)
                or "s_end_m" in review or "s_start_m" in review or length < evidence["observed_length_m"]-.005):
            raise ValueError("Confirm an explicit finite length covering observed crop support.")
        evidence.update(status="operator_confirmed",confirmed_length_m=length,
                        observation_reason=evidence.get("reason"),reason="Explicit operator length confirmation")
    elif (evidence.get("status")!="confirmed_observed"
          or abs(length-evidence["observed_length_m"])>.005
          or "s_start_m" in review or "s_end_m" in review):
        raise ValueError("Indeterminate row length. Extend reconnaissance or explicitly confirm length before planning.")
    active_aisles = [a for a in effective["aisles"] if a["enabled"]]
    if not active_aisles:
        raise ValueError("No enabled navigable aisles remain for mission generation.")

    # Ensure polygon bounds match the requested headland_m, clearance_m, row_exit_margin_m.
    polygon_wgs84 = _compute_field_polygon_wgs84(
        effective["geographic_anchor"]["origin_wgs84"],
        float(effective["row_psi_enu_rad"]),
        float(effective["s_start_m"]),
        float(effective["s_end_m"]),
        [float(q) for q in effective["row_offsets_m"]],
        headland_m=headland_m,
        clearance_m=clearance_m,
        row_exit_margin_m=row_exit_margin_m,
    )
    effective["polygon_wgs84"] = polygon_wgs84

    crop_walls = [row["endpoints_wgs84"] for row in effective["rows"]]
    lane_anchors = [aisle["center_wgs84"] for aisle in active_aisles]
    robot = RobotProfile(
        kind=robot_kind,
        clearance_m=clearance_m,
        headland_m=headland_m,
        wheelbase_m=wheelbase_m,
        max_steering_deg=max_steering_deg,
    )
    row_spacing_ref = max(0.1, float(effective["median_pitch_m"]))
    row_direction_deg = float(effective["row_direction_deg"])

    if start_corner in (None, "", "auto"):
        chosen_corner, plan = _select_best_start_corner(
            polygon_wgs84=polygon_wgs84,
            row_spacing_m=row_spacing_ref,
            point_spacing_m=point_spacing_m,
            row_direction_deg=row_direction_deg,
            robot=robot,
            lane_anchors=lane_anchors,
            crop_walls=crop_walls,
            robot_pose_wgs84=effective["robot_pose_wgs84"],
        )
    else:
        chosen_corner = str(start_corner)
        plan = generate_robot_coverage(
            vertices=polygon_wgs84,
            row_spacing_m=row_spacing_ref,
            point_spacing_m=point_spacing_m,
            row_direction_deg=row_direction_deg,
            start_corner=chosen_corner,
            robot=robot,
            crop_walls=crop_walls,
            lane_anchors=lane_anchors,
        )

    exported_files: dict[str, str] = {}
    if export_dir is not None:
        out_dir = Path(export_dir)
        paths = export_route_bundle(plan["waypoints"], out_dir)
        exported_files = {p.name: str(p.resolve()) for p in paths}

    return {
        "schema": "geozigzag-auto-recon-mission-v1",
        "ground_truth_used": False,
        "coordinate_system": "WGS84",
        "planner": "geozigzag.robot_coverage.generate_robot_coverage",
        "start_corner": chosen_corner,
        "geometry": effective,
        "coverage": plan,
        "exported_files": exported_files,
        "planning_options": {
            "point_spacing_m": float(point_spacing_m),
            "headland_m": float(headland_m),
            "clearance_m": float(clearance_m),
            "row_exit_margin_m": float(row_exit_margin_m),
            "robot_kind": robot_kind,
            "start_corner": chosen_corner,
        },
    }
