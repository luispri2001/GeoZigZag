"""Sensor-only geometric certification for an elevated headland rotation drift bound.

Uses ONLY blind reconstructed crop wall geometry, the reconstructed working crop
polygon, and the measured four-corner GNSS boundary polygon. Never reads Gazebo
ground truth, plant placements, or evaluation sidecars.
"""

from __future__ import annotations

import math
from typing import Any

from shapely.geometry import LineString, Point, Polygon

MAX_CERTIFIED_HEADLAND_ROTATION_BOUND_M = 0.060


def _as_polygon(vertices: list[list[float]] | list[tuple[float, float]]) -> Polygon | None:
    if not isinstance(vertices, list) or len(vertices) < 3:
        return None
    pts = [(float(p[0]), float(p[1])) for p in vertices]
    if not all(math.isfinite(x) and math.isfinite(y) for x, y in pts):
        return None
    poly = Polygon(pts)
    if not poly.is_valid or poly.area <= 1e-3:
        return None
    return poly


def _reconstructed_wall_geometries(
    geometry_model: dict[str, Any],
    working_poly: Polygon,
    transform_xy,
) -> tuple[list[LineString], list[Any]]:
    """Build observed wall segments and walls extended across the working crop polygon."""
    raw_walls = geometry_model.get("walls")
    if not isinstance(raw_walls, list) or not raw_walls:
        return [], []
    obs_lines: list[LineString] = []
    ext_lines: list[Any] = []
    bounds = working_poly.bounds
    diag = max(20.0, 2.0 * math.hypot(bounds[2] - bounds[0], bounds[3] - bounds[1]))
    for wall in raw_walls:
        eps = wall.get("endpoints_xy_odom_m")
        if not isinstance(eps, list) or len(eps) != 2:
            return [], []
        p0 = transform_xy(float(eps[0][0]), float(eps[0][1]))
        p1 = transform_xy(float(eps[1][0]), float(eps[1][1]))
        if not all(math.isfinite(v) for v in (*p0, *p1)):
            return [], []
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        norm = math.hypot(dx, dy)
        if norm <= 1e-6:
            return [], []
        obs_lines.append(LineString([p0, p1]))
        ux, uy = dx / norm, dy / norm
        extended = LineString([
            (p0[0] - diag * ux, p0[1] - diag * uy),
            (p0[0] + diag * ux, p0[1] + diag * uy),
        ]).intersection(working_poly)
        if not extended.is_empty:
            ext_lines.append(extended)
    return obs_lines, ext_lines


def certify_headland_rotation_bound(
    waypoints: list[dict[str, Any]],
    *,
    geometry_model: dict[str, Any],
    working_polygon_xy: list[list[float]],
    measured_boundary_xy: list[list[float]],
    transform_xy=None,
    robot_radius_m: float = 0.30,
    hard_cross_track_bound_m: float = 0.030,
    candidate_bound_m: float = MAX_CERTIFIED_HEADLAND_ROTATION_BOUND_M,
    safety_margin_m: float = 0.033,
    wall_half_width_m: float = 0.050,
    approach_perimeter_tol_m: float = 0.050,
) -> dict[str, Any]:
    """Certify a bounded rotation drift limit on open-headland/approach rotate waypoints.

    Every ``drive`` waypoint remains unconditionally bound by ``hard_cross_track_bound_m``
    (30 mm). Each ``rotate`` waypoint is certified for ``candidate_bound_m`` only if
    its inflated footprint clears ALL reconstructed walls (both observed segments and
    conservative lines extended across the full working crop polygon) and satisfies
    the measured GNSS perimeter clearance check. Fails closed on any missing or
    insufficient clearance.
    """
    if transform_xy is None:
        transform_xy = lambda x, y: (float(x), float(y))

    def _reject(reason: str, details: dict[str, Any] | None = None) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "certified": False,
            "bound_m": float(hard_cross_track_bound_m),
            "candidate_bound_m": float(candidate_bound_m),
            "hard_cross_track_bound_m": float(hard_cross_track_bound_m),
            "source": "reconstructed_walls_and_measured_boundary",
            "ground_truth_used": False,
            "certified_rotate_sequences": [],
            "reasons": [reason],
        }
        if details:
            payload.update(details)
        return payload

    if not (hard_cross_track_bound_m <= candidate_bound_m <= MAX_CERTIFIED_HEADLAND_ROTATION_BOUND_M + 1e-9):
        return _reject("candidate rotation drift bound is outside [hard_cross_track_bound_m, 0.060]")

    work_poly = _as_polygon([list(transform_xy(float(p[0]), float(p[1]))) for p in working_polygon_xy])
    bnd_poly = _as_polygon([list(transform_xy(float(p[0]), float(p[1]))) for p in measured_boundary_xy])
    if work_poly is None or bnd_poly is None:
        return _reject("invalid reconstructed working polygon or measured GNSS boundary")

    obs_walls, ext_walls = _reconstructed_wall_geometries(geometry_model, work_poly, transform_xy)
    if not obs_walls or not ext_walls:
        return _reject("reconstructed crop walls are missing or degenerate")

    rot_waypoints = [w for w in waypoints if w.get("action") == "rotate"]
    if not rot_waypoints:
        return _reject("mission contains no rotate waypoints")

    req_wall_clr = float(robot_radius_m + candidate_bound_m + safety_margin_m + wall_half_width_m)
    req_bnd_clr = float(robot_radius_m + candidate_bound_m + safety_margin_m)

    certified_seqs: list[int] = []
    reasons: list[str] = []
    min_obs_clr = math.inf
    min_ext_clr = math.inf
    min_bnd_clr = math.inf
    per_waypoint: list[dict[str, Any]] = []

    for wp in rot_waypoints:
        seq = int(wp["sequence"])
        phase = str(wp.get("phase", ""))
        pt = Point(float(wp["x_m"]), float(wp["y_m"]))
        d_obs = min(pt.distance(w) for w in obs_walls)
        d_ext = min(pt.distance(w) for w in ext_walls)
        d_work = pt.distance(work_poly)
        inside_bnd = bnd_poly.contains(pt) or bnd_poly.touches(pt)
        signed_bnd = pt.distance(bnd_poly.exterior) * (1.0 if inside_bnd else -1.0)

        min_obs_clr = min(min_obs_clr, d_obs)
        min_ext_clr = min(min_ext_clr, d_ext)

        wp_ok = True
        wp_reasons: list[str] = []
        if d_obs < req_wall_clr:
            wp_ok = False
            wp_reasons.append(f"WP{seq} observed wall distance {d_obs:.3f} m < {req_wall_clr:.3f} m")
        if d_ext < req_wall_clr:
            wp_ok = False
            wp_reasons.append(f"WP{seq} extended wall distance {d_ext:.3f} m < {req_wall_clr:.3f} m")

        if phase == "approach":
            # Approach turns execute on the already-driven GNSS perimeter track strictly
            # outside the working crop polygon.
            if signed_bnd < -approach_perimeter_tol_m:
                wp_ok = False
                wp_reasons.append(
                    f"WP{seq} approach rotate lies {-signed_bnd:.3f} m outside measured perimeter"
                )
            if d_work < req_bnd_clr:
                wp_ok = False
                wp_reasons.append(
                    f"WP{seq} approach distance to working crop polygon {d_work:.3f} m < {req_bnd_clr:.3f} m"
                )
            min_bnd_clr = min(min_bnd_clr, d_work)
        else:
            if signed_bnd < req_bnd_clr:
                wp_ok = False
                wp_reasons.append(
                    f"WP{seq} inward measured boundary clearance {signed_bnd:.3f} m < {req_bnd_clr:.3f} m"
                )
            min_bnd_clr = min(min_bnd_clr, signed_bnd)

        per_waypoint.append({
            "sequence": seq,
            "phase": phase,
            "certified": wp_ok,
            "d_observed_wall_m": round(d_obs, 4),
            "d_extended_wall_m": round(d_ext, 4),
            "d_working_polygon_m": round(d_work, 4),
            "signed_measured_boundary_m": round(signed_bnd, 4),
        })
        if wp_ok:
            certified_seqs.append(seq)
        else:
            reasons.extend(wp_reasons)

    return {
        "certified": bool(certified_seqs),
        "all_rotates_certified": len(certified_seqs) == len(rot_waypoints),
        "bound_m": float(candidate_bound_m) if certified_seqs else float(hard_cross_track_bound_m),
        "candidate_bound_m": float(candidate_bound_m),
        "hard_cross_track_bound_m": float(hard_cross_track_bound_m),
        "required_wall_distance_m": round(req_wall_clr, 4),
        "required_boundary_clearance_m": round(req_bnd_clr, 4),
        "source": "reconstructed_walls_and_measured_boundary",
        "ground_truth_used": False,
        "certified_rotate_sequences": certified_seqs,
        "min_observed_wall_distance_m": round(min_obs_clr, 4) if math.isfinite(min_obs_clr) else None,
        "min_extended_wall_distance_m": round(min_ext_clr, 4) if math.isfinite(min_ext_clr) else None,
        "min_boundary_clearance_m": round(min_bnd_clr, 4) if math.isfinite(min_bnd_clr) else None,
        "per_waypoint": per_waypoint,
        "reasons": reasons,
    }
