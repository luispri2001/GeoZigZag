"""Variable-pitch per-aisle agricultural mission planner from sensor-only row fits.

Strictly consumes ONLY the sensor-derived geometry returned by ``active_fit.fit()``
(row angle, adjacent row offsets, observed longitudinal spans) and the robot's own
live sensor pose. Never imports, reads, or infers Gazebo ground truth.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from experiments.phase3a.headland_guard import certify_headland_rotation_bound


ROBOT_RADIUS_M = 0.30
DEFAULT_MIN_CLEARANCE_M = 0.06
DEFAULT_HEADLAND_TURN_M = 1.15
DEFAULT_STEP_M = 0.50


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_aisles(
    fit_result: dict[str, Any],
    *,
    robot_radius_m: float = ROBOT_RADIUS_M,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
) -> list[dict[str, Any]]:
    """Compute per-aisle centerline, width, and clearance from adjacent reconstructed rows.

    Never assumes a constant global row pitch: every aisle uses strictly the pair
    ``(offsets[i], offsets[i + 1])`` of its bounding rows.
    """
    offsets = sorted(float(v) for v in fit_result.get("offsets_m", []))
    if len(offsets) < 2:
        return []
    aisles: list[dict[str, Any]] = []
    for idx, (left_row, right_row) in enumerate(zip(offsets, offsets[1:])):
        width_m = right_row - left_row
        center_q_m = 0.5 * (left_row + right_row)
        clearance_m = 0.5 * width_m - robot_radius_m
        aisles.append({
            "aisle_index": idx,
            "left_row_offset_m": left_row,
            "right_row_offset_m": right_row,
            "width_m": width_m,
            "center_q_m": center_q_m,
            "wall_clearance_m": clearance_m,
            "navigable": bool(width_m > 0.0 and clearance_m >= min_clearance_m),
        })
    return aisles


def _reconstructed_span(fit_result: dict[str, Any], min_row_length_m: float = 2.0) -> tuple[float, float]:
    spans = fit_result.get("spans_m", [])
    if not spans:
        raise ValueError("fit_result contains no observed row spans")
    starts = [float(s[0]) for s in spans]
    ends = [float(s[1]) for s in spans]
    s_start = float(np.median(starts))
    s_end = float(np.percentile(ends, 75))
    if s_end - s_start < min_row_length_m:
        raise ValueError(
            f"observed row span [{s_start:.2f}, {s_end:.2f}] m is shorter than {min_row_length_m:.2f} m"
        )
    return s_start, s_end


def plan_variable_pitch_mission(
    fit_result: dict[str, Any],
    *,
    live_pose_in_survey: tuple[float, float, float] = (0.0, 0.0, 0.0),
    headland_m: float = DEFAULT_HEADLAND_TURN_M,
    step_m: float = DEFAULT_STEP_M,
    robot_radius_m: float = ROBOT_RADIUS_M,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    s_bounds_override: tuple[float, float] | None = None,
    candidate_headland_rot_bound_m: float = 0.060,
    min_drive_leg_m: float = 0.04,
) -> dict[str, Any]:
    """Generate a continuous variable-pitch zigzag mission in the live robot frame.

    The live robot sits at ``(0, 0, 0)`` in the returned ``waypoints_live`` list.
    Approach legs stay strictly inside the near headland ``s <= s_start - headland_m``
    and avoid >120 deg in-place reversals by splitting into two orthogonal headland legs
    when needed.
    """
    if not fit_result.get("reliable"):
        return {
            "status": "ABSTAINED",
            "reason": f"unreliable geometry: {fit_result.get('reason', 'unknown')}",
            "ground_truth_used": False,
            "aisles": [],
            "waypoints_live": [],
        }

    aisles = build_aisles(
        fit_result, robot_radius_m=robot_radius_m, min_clearance_m=min_clearance_m,
    )
    navigable = [a for a in aisles if a["navigable"]]
    if not navigable:
        return {
            "status": "ABSTAINED",
            "reason": "no navigable aisles satisfy minimum wall clearance",
            "ground_truth_used": False,
            "aisles": aisles,
            "waypoints_live": [],
        }

    theta = float(fit_result["angle_rad"])
    d = np.array([math.cos(theta), math.sin(theta)], dtype=float)
    n = np.array([-d[1], d[0]], dtype=float)

    if s_bounds_override is not None:
        s_start, s_end = float(s_bounds_override[0]), float(s_bounds_override[1])
    else:
        s_start, s_end = _reconstructed_span(fit_result)

    s_near = s_start - headland_m
    s_far = s_end + headland_m

    # Choose aisle sweep order starting from whichever outer navigable aisle is nearest to robot.
    live_xy = np.array([float(live_pose_in_survey[0]), float(live_pose_in_survey[1])], dtype=float)
    live_yaw = float(live_pose_in_survey[2])
    live_s = float(live_xy @ d)
    live_q = float(live_xy @ n)
    if abs(live_q - navigable[0]["center_q_m"]) <= abs(live_q - navigable[-1]["center_q_m"]):
        ordered = list(navigable)
    else:
        ordered = list(reversed(navigable))

    def sq_to_survey(s_val: float, q_val: float) -> tuple[float, float]:
        pt = s_val * d + q_val * n
        return float(pt[0]), float(pt[1])

    cl, sl = math.cos(live_yaw), math.sin(live_yaw)

    def survey_to_live_xy(xs: float, ys: float) -> tuple[float, float]:
        dx, dy = xs - live_xy[0], ys - live_xy[1]
        return float(cl * dx + sl * dy), float(-sl * dx + cl * dy)

    def survey_to_live_yaw(psi: float) -> float:
        return float(wrap_angle(psi - live_yaw))

    # Build survey-frame polyline waypoints starting from live pose on near headland.
    waypoints_survey: list[dict[str, Any]] = []

    def _push_survey(xs: float, ys: float, yaw_s: float, action: str, phase: str, aisle_idx: int | None = None) -> None:
        xl, yl = survey_to_live_xy(xs, ys)
        waypoints_survey.append({
            "sequence": len(waypoints_survey),
            "x_m": xl,
            "y_m": yl,
            "yaw_rad": survey_to_live_yaw(yaw_s),
            "x_survey_m": float(xs),
            "y_survey_m": float(ys),
            "yaw_survey_rad": float(wrap_angle(yaw_s)),
            "action": action,
            "phase": phase,
            "aisle_index": aisle_idx,
        })

    def _drive_segment(
        p0: tuple[float, float],
        p1: tuple[float, float],
        phase: str,
        aisle_idx: int | None = None,
        skip_initial_rotate: bool = False,
    ) -> tuple[float, float]:
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if dist <= min_drive_leg_m:
            return p0
        hdg = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        if not skip_initial_rotate:
            _push_survey(p0[0], p0[1], hdg, "rotate", phase, aisle_idx)
        n_steps = max(1, math.ceil(dist / step_m))
        for k in range(1, n_steps + 1):
            frac = k / n_steps
            _push_survey(
                p0[0] + (p1[0] - p0[0]) * frac,
                p0[1] + (p1[1] - p0[1]) * frac,
                hdg,
                "drive",
                phase,
                aisle_idx,
            )
        return p1

    # Step 1: Safe open-headland approach from live robot pose -> first aisle near headland entry.
    first_q = ordered[0]["center_q_m"]
    # Keep approach corridor strictly behind crop tips while avoiding unnecessary 180 deg
    # reversals when the robot already sits comfortably in the near headland (s <= s_start - 0.85).
    safe_entry_s = min(live_s, s_start - 0.85) if live_s <= s_start - 0.85 else s_near
    approach_s = min(s_near, live_s) if live_s <= s_near else safe_entry_s
    cur = (float(live_xy[0]), float(live_xy[1]))
    target_entry = sq_to_survey(approach_s, first_q)

    # First move laterally in headland to first_q (~90 deg turn), then straight down the aisle
    # (~90 deg turn) so no approach waypoint ever commands a ~180 deg in-place reversal.
    if math.hypot(target_entry[0] - cur[0], target_entry[1] - cur[1]) > min_drive_leg_m:
        if live_s > s_start - 0.85:
            # Robot is closer than 0.85 m to crop tips: move laterally first if needed, else back to s_near.
            corner_lat = sq_to_survey(live_s, first_q)
            if abs(first_q - live_q) > min_drive_leg_m:
                cur = _drive_segment(cur, corner_lat, "approach")
            cur = _drive_segment(cur, sq_to_survey(s_near, first_q), "approach")
        else:
            corner_lat = sq_to_survey(live_s, first_q)
            if abs(first_q - live_q) > min_drive_leg_m:
                cur = _drive_segment(cur, corner_lat, "approach")
            if abs(approach_s - live_s) > min_drive_leg_m:
                cur = _drive_segment(cur, target_entry, "approach")

    # Step 2: Serpentine traversal across all navigable aisles with exact variable-pitch headlands.
    going_forward = True
    for k, aisle in enumerate(ordered):
        q_a = aisle["center_q_m"]
        a_idx = aisle["aisle_index"]
        if going_forward:
            p_start = sq_to_survey(approach_s if k == 0 else s_near, q_a)
            p_end = sq_to_survey(s_far, q_a)
        else:
            p_start = sq_to_survey(s_far, q_a)
            p_end = sq_to_survey(s_near, q_a)
        if math.hypot(p_start[0] - cur[0], p_start[1] - cur[1]) > min_drive_leg_m:
            cur = _drive_segment(cur, p_start, "headland")
        cur = _drive_segment(cur, p_end, "row", aisle_idx=a_idx)

        if k + 1 < len(ordered):
            next_q = ordered[k + 1]["center_q_m"]
            turn_s = s_far if going_forward else s_near
            p_next = sq_to_survey(turn_s, next_q)
            cur = _drive_segment(cur, p_next, "headland")
            going_forward = not going_forward

    # Build sensor-only reconstructed walls & working polygon for headland rotation certification.
    offsets_all = sorted(float(v) for v in fit_result["offsets_m"])
    walls_model = {
        "walls": [
            {
                "row_index": i,
                "endpoints_xy_odom_m": [
                    list(sq_to_survey(s_start, off)),
                    list(sq_to_survey(s_end, off)),
                ],
            }
            for i, off in enumerate(offsets_all)
        ]
    }
    q_lo = offsets_all[0] - 0.15
    q_hi = offsets_all[-1] + 0.15
    working_poly_survey = [
        list(sq_to_survey(s_start, q_lo)),
        list(sq_to_survey(s_end, q_lo)),
        list(sq_to_survey(s_end, q_hi)),
        list(sq_to_survey(s_start, q_hi)),
    ]
    # Sensor-derived safe parcel envelope covering observed headland + navigable aisles + margin.
    all_s = [s_near, s_far, live_s]
    all_q = [offsets_all[0], offsets_all[-1], live_q]
    s_bnd_lo = min(all_s) - 1.20
    s_bnd_hi = max(all_s) + 1.20
    q_bnd_lo = min(all_q) - 1.20
    q_bnd_hi = max(all_q) + 1.20
    envelope_poly_survey = [
        list(sq_to_survey(s_bnd_lo, q_bnd_lo)),
        list(sq_to_survey(s_bnd_hi, q_bnd_lo)),
        list(sq_to_survey(s_bnd_hi, q_bnd_hi)),
        list(sq_to_survey(s_bnd_lo, q_bnd_hi)),
    ]

    waypoints_live = [
        {
            "sequence": w["sequence"],
            "x_m": w["x_m"],
            "y_m": w["y_m"],
            "yaw_rad": w["yaw_rad"],
            "action": w["action"],
            "phase": w["phase"],
        }
        for w in waypoints_survey
    ]

    rot_cert = certify_headland_rotation_bound(
        waypoints_live,
        geometry_model=walls_model,
        working_polygon_xy=working_poly_survey,
        measured_boundary_xy=envelope_poly_survey,
        transform_xy=survey_to_live_xy,
        robot_radius_m=robot_radius_m,
        candidate_bound_m=candidate_headland_rot_bound_m,
    )

    total_length_m = sum(
        math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
        for a, b in zip(waypoints_live, waypoints_live[1:])
    )
    return {
        "status": "PLANNED",
        "reason": "variable-pitch per-aisle mission planned from sensor-only geometry",
        "ground_truth_used": False,
        "angle_rad": theta,
        "row_count": len(offsets_all),
        "offsets_m": offsets_all,
        "s_span_m": [s_start, s_end],
        "s_headlands_m": [s_near, s_far],
        "headland_m": float(headland_m),
        "aisles": aisles,
        "ordered_aisle_indices": [a["aisle_index"] for a in ordered],
        "navigable_aisle_count": len(navigable),
        "minimum_wall_clearance_m": float(min(a["wall_clearance_m"] for a in navigable)),
        "route_length_m": float(total_length_m),
        "waypoint_count": len(waypoints_live),
        "waypoints_live": waypoints_live,
        "waypoints_survey": waypoints_survey,
        "headland_rotation_certification": rot_cert,
        "working_polygon_survey_m": working_poly_survey,
    }
