"""Sensor-only evidence for a shared crop end. No world or field metadata."""

import numpy as np


def assess(fit, views, depth_limit_m=15.0):
    """Assess survey-frame points, already transformed from local FLU by Sensor.

    Pose and points share the survey origin. active_fit instead takes local
    clouds and applies that same pose internally. Only relative distances
    along the fitted direction may constrain longitudinal observability.
    """
    if not np.isfinite(depth_limit_m) or depth_limit_m <= 0:
        raise ValueError("Invalid sensor range")
    if not fit.get("spans_m") or not fit.get("offsets_m"):
        return dict(status="indeterminate", endpoint_state="unknown",
                    reason="Missing row support", observed_length_m=None)
    angle = fit["angle_rad"]
    c, s = np.cos(angle), np.sin(angle)
    spans = np.asarray(fit["spans_m"])
    end = float(np.percentile(spans[:, 1], 75))
    offsets = np.asarray(fit["offsets_m"])
    terminal = np.zeros(len(offsets), int)
    beyond = 0
    views_beyond = 0
    continuation = 0
    in_range = 0
    for view in views:
        x, y, z = np.asarray(view["points"]).T
        u, v = x * c + y * s, y * c - x * s
        # A clipped depth pixel or a missing return is never evidence of clear ground.
        px, py, yaw = view["pose"]
        if not np.all(np.isfinite([px, py, yaw])):
            continue
        forward = px * c + py * s
        ahead = (x - px) * np.cos(yaw) + (y - py) * np.sin(yaw)
        visible = np.isfinite(x + y + z) & (ahead > 0) & (ahead < depth_limit_m)
        # Contradictory returns remain relevant even in a clipped view.
        for q in offsets:
            continuation += int((visible & (abs(v - q) < 0.25)
                                 & (u > end + 0.75) & (z > 0.12)).sum())
        if not 0 < end + 0.85 - forward < depth_limit_m - 1e-9:
            continue
        if np.cos(yaw - angle) <= 0:
            continue
        in_range += 1
        ground = (
            visible & (u > end + 0.30)
            & (u < end + 2.35)
            & (abs(z) < 0.055)
            & (v > offsets.min() - 0.5)
            & (v < offsets.max() + 0.5)
        )
        beyond += int(ground.sum())
        views_beyond += int(ground.any())
        for i, q in enumerate(offsets):
            band = visible & (abs(v - q) < 0.25)
            terminal[i] += int((band & (abs(u - end) < 0.77) & (z > 0.08)).sum())

    state = "observed"
    if (
        not fit.get("reliable")
        or not np.isfinite(end)
        or not np.all(np.isfinite(spans))
    ):
        state = "unknown"
        reason = "Insufficient reliable row support"
    elif not in_range:
        state = "out_of_range"
        reason = "Depth range insufficient to verify the far headland"
    elif continuation >= 2:
        state = "estimated"
        reason = "Possible crop continuation beyond fitted end"
    elif np.any(terminal < 2) or beyond < 4 or not views_beyond:
        state = "estimated"
        reason = "Occluded or insufficient evidence beyond the last visible crop"
    else:
        reason = None
    return dict(
        status="indeterminate" if reason else "confirmed_observed",
        endpoint_state=state,
        in_range_views=in_range,
        partial_rows=np.flatnonzero(terminal < 2).tolist(),
        reason=reason or "Terminal crop and ground beyond observed",
        observed_length_m=end - float(np.median(spans[:, 0])),
        end_spread_m=float(np.ptp(spans[:, 1])),
        terminal_points=terminal.tolist(),
        ground_points=beyond,
        ground_views=views_beyond,
        continuation_points=continuation,
        depth_limit_m=depth_limit_m,
    )
