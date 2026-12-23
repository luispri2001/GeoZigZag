"""Sensor-only evidence for a shared crop end. No world or field metadata."""

import numpy as np


def assess(fit, views, depth_limit_m=15.0):
    """Test support around the existing fitted endpoint without refitting rows."""
    angle = fit["angle_rad"]
    c, s = np.cos(angle), np.sin(angle)
    spans = np.asarray(fit["spans_m"])
    end = float(np.percentile(spans[:, 1], 75))
    offsets = np.asarray(fit["offsets_m"])
    terminal = np.zeros(len(offsets), int)
    beyond = 0
    views_beyond = 0
    continuation = 0
    for view in views:
        x, y, z = np.asarray(view["points"]).T
        u, v = x * c + y * s, y * c - x * s
        # A clipped depth pixel or a missing return is never evidence of clear ground.
        forward = view["pose"][0] * c + view["pose"][1] * s
        if end + 0.85 - forward >= depth_limit_m:
            continue
        ground = (
            (u > end + 0.30)
            & (u < end + 2.35)
            & (abs(z) < 0.055)
            & (v > offsets.min() - 0.5)
            & (v < offsets.max() + 0.5)
        )
        beyond += int(ground.sum())
        views_beyond += int(ground.any())
        for i, q in enumerate(offsets):
            band = abs(v - q) < 0.25
            terminal[i] += int((band & (abs(u - end) < 0.77) & (z > 0.08)).sum())
            continuation += int((band & (u > end + 0.75) & (z > 0.12)).sum())
    status = "confirmed_observed"
    if (
        not fit.get("reliable")
        or not np.isfinite(end)
        or not np.all(np.isfinite(spans))
    ):
        reason = "Insufficient reliable row support"
    elif end + 0.85 >= depth_limit_m:
        reason = "Depth range insufficient to verify the far headland"
    elif continuation >= 2:
        reason = "Possible crop continuation beyond fitted end"
    elif np.any(terminal < 2) or beyond < 4 or not views_beyond:
        reason = "Occluded or insufficient evidence beyond the last visible crop"
    else:
        reason = None
    return dict(
        status="indeterminate" if reason else status,
        reason=reason or "Terminal crop and ground beyond observed",
        observed_length_m=end - float(np.median(spans[:, 0])),
        end_spread_m=float(np.ptp(spans[:, 1])),
        terminal_points=terminal.tolist(),
        ground_points=beyond,
        ground_views=views_beyond,
        continuation_points=continuation,
        depth_limit_m=depth_limit_m,
    )
