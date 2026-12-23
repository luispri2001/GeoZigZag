"""Conservative sensor-only free-space check for a short straight move.

Input points are depth-camera returns transformed to the robot base frame in
metres: +x forward, +y left, +z above the local ground plane. This module does
not consume a map, plant truth, or any simulator ground-truth state.
"""
from __future__ import annotations

import math

import numpy as np

ROBOT_FOOTPRINT_RADIUS_M = 0.30
SAFETY_MARGIN_M = 0.063
SWEPT_RADIUS_M = ROBOT_FOOTPRINT_RADIUS_M + SAFETY_MARGIN_M
GROUND_Z_MIN_M = -0.025
GROUND_Z_MAX_M = 0.025
GROUND_SUPPORT_TOLERANCE_M = 0.09
SUPPORT_SAMPLE_STEP_M = 0.08
MAX_DISTANCE_M = 1.0


def _result(safe: bool, reason: str, **diagnostics) -> dict:
    return {
        "safe": safe,
        "reason": reason,
        "diagnostics": diagnostics,
        "scope": "sensor-observed free-space only; conditional on the supplied cloud and assumed safe initial footprint",
        "limitations": [
            "No guarantee is made for occluded, out-of-range, or non-returning surfaces.",
            "The current 0.30 m radius footprint is assumed safe; a 0.063 m margin is checked around newly occupied space.",
            "This check does not command a robot or replace collision, localization, or stop-distance safeguards.",
        ],
    }


def check(
    local,
    distance_m: float,
    *,
    min_observable_x_m: float | None = None,
    fov_half_tan: float | None = None,
    camera_x_m: float = 0.18,
    ground_z_tol_m: float = GROUND_Z_MAX_M,
) -> dict:
    """Check observed support and obstacles for a straight forward movement.

    ``local`` is an Nx3 array of valid depth returns in the robot-base frame.
    Existing occupancy inside the assumed safe initial 0.30 m footprint is
    exempted. The newly swept footprint is sampled every 0.08 m and requires
    a nearby observed ground return at every observable sample location.
    """
    try:
        distance = float(distance_m)
    except (TypeError, ValueError, OverflowError):
        return _result(False, "invalid_distance", distance_m=None)
    if not math.isfinite(distance) or distance <= 0 or distance > MAX_DISTANCE_M:
        return _result(False, "invalid_distance", distance_m=distance if math.isfinite(distance) else None,
                       supported_range_m=[0.0, MAX_DISTANCE_M])
    try:
        points = np.asarray(local, dtype=np.float64)
    except (TypeError, ValueError, OverflowError):
        return _result(False, "invalid_point_cloud", input_shape=None)
    if points.ndim != 2 or points.shape[1] != 3:
        return _result(False, "invalid_point_cloud", input_shape=list(points.shape))
    finite = np.isfinite(points).all(axis=1)
    points = points[finite]
    if len(points) == 0:
        return _result(False, "no_valid_returns", input_points=int(finite.size), valid_points=0)

    x, y, z = points.T
    # Capsule around the commanded centerline. The z test treats every return
    # above the local ground band as a potential crop/obstacle collision.
    along = np.clip(x, 0.0, distance)
    center_distance = np.hypot(x - along, y)
    initial_radius = np.hypot(x, y)
    obstacle_mask = (
        (center_distance <= SWEPT_RADIUS_M)
        & (initial_radius > ROBOT_FOOTPRINT_RADIUS_M)
        & (z > ground_z_tol_m)
    )
    obstacle_count = int(np.count_nonzero(obstacle_mask))
    if obstacle_count:
        nearest = float(np.min(center_distance[obstacle_mask]))
        return _result(False, "obstacle_in_swept_volume", distance_m=distance,
                       swept_radius_m=SWEPT_RADIUS_M, obstacle_returns=obstacle_count,
                       nearest_obstacle_centerline_distance_m=round(nearest, 4),
                       valid_points=int(len(points)))

    ground_mask = (z >= -ground_z_tol_m) & (z <= ground_z_tol_m)
    ground = points[ground_mask, :2]
    # Sample the swept cross-section; only cells outside the already-safe
    # current footprint (and inside the physical camera frustum when bounded)
    # need new ground evidence.
    samples = []
    xs = np.arange(-SWEPT_RADIUS_M, distance + SWEPT_RADIUS_M + SUPPORT_SAMPLE_STEP_M / 2,
                   SUPPORT_SAMPLE_STEP_M)
    ys = np.arange(-SWEPT_RADIUS_M, SWEPT_RADIUS_M + SUPPORT_SAMPLE_STEP_M / 2,
                   SUPPORT_SAMPLE_STEP_M)
    for sx in xs:
        if min_observable_x_m is not None and sx < min_observable_x_m:
            continue
        for sy in ys:
            if math.hypot(sx, sy) <= ROBOT_FOOTPRINT_RADIUS_M:
                continue
            if fov_half_tan is not None and abs(sy) > max(0.0, sx - camera_x_m) * fov_half_tan:
                continue
            if math.hypot(sx - min(distance, max(0.0, sx)), sy) <= SWEPT_RADIUS_M:
                samples.append((sx, sy))
    if not samples:
        return _result(False, "no_new_footprint_to_validate", distance_m=distance)
    sample_xy = np.asarray(samples, dtype=np.float64)
    if len(ground):
        # Chunk the nearest-return check to bound temporary memory.
        supported = np.zeros(len(sample_xy), dtype=bool)
        for start in range(0, len(sample_xy), 512):
            delta = sample_xy[start:start + 512, None, :] - ground[None, :, :]
            nearest_sq = np.min(np.einsum("ijk,ijk->ij", delta, delta), axis=1)
            supported[start:start + 512] = nearest_sq <= GROUND_SUPPORT_TOLERANCE_M ** 2
    else:
        supported = np.zeros(len(sample_xy), dtype=bool)
    unsupported = int(len(supported) - np.count_nonzero(supported))
    if unsupported:
        return _result(False, "insufficient_ground_support", distance_m=distance,
                       swept_radius_m=SWEPT_RADIUS_M, ground_returns=int(len(ground)),
                       support_samples=int(len(samples)), supported_samples=int(len(samples) - unsupported),
                       unsupported_samples=unsupported,
                       support_fraction=round(float(np.mean(supported)), 4),
                       support_tolerance_m=GROUND_SUPPORT_TOLERANCE_M,
                       valid_points=int(len(points)))
    return _result(True, "observed_swept_volume_clear", distance_m=distance,
                   swept_radius_m=SWEPT_RADIUS_M, ground_returns=int(len(ground)),
                   support_samples=int(len(samples)), supported_samples=int(len(samples)),
                   support_fraction=1.0, obstacle_returns=0, valid_points=int(len(points)))
