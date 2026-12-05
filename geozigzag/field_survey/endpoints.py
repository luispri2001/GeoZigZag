"""Physical wall endpoint classification from RGB-D terminal observations.

A segmented wall patch always stops somewhere. That stopping point is only a
*physical* wall endpoint when the sensor can show that the wall surface really
ends there: the target-coloured surface stops, the adjacent pixel is no longer
target colour, and the surface behind that adjacent pixel is farther away than
the wall (so the wall is not merely occluded by something nearer).

This module keeps the distinction explicit. It never promotes a segment
termination to a physical endpoint because the segment happens to end inside
the image or because the colour mask changed. Callers receive a class, a
status, an uncertainty and the raw boundary evidence, and the estimator decides
separately whether repeated views agree.

The module is pure standard library so the field-survey package stays free of
numeric dependencies.
"""

from __future__ import annotations

import math

from .models import EndpointEvidence, MIN_ENDPOINT_DEPTH_BOUNDARY_M

ENDPOINT_CLASS_IMAGE_BOUNDARY = "image_boundary"
ENDPOINT_CLASS_OCCLUSION_BOUNDARY = "occlusion_boundary"
ENDPOINT_CLASS_SEGMENTATION_BOUNDARY = "segmentation_boundary"
ENDPOINT_CLASS_PHYSICAL_ENDPOINT = "physical_endpoint"
ENDPOINT_CLASS_UNKNOWN = "unknown"

ENDPOINT_CLASSES = (
    ENDPOINT_CLASS_IMAGE_BOUNDARY,
    ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
    ENDPOINT_CLASS_SEGMENTATION_BOUNDARY,
    ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
    ENDPOINT_CLASS_UNKNOWN,
)

# A terminal pixel closer than this to the image border cannot be distinguished
# from a wall that simply left the field of view.
MIN_PIXEL_CLEARANCE_PX = 2
# Minimum signed depth step between the wall surface and the surface behind it.
MIN_DEPTH_BOUNDARY_M = MIN_ENDPOINT_DEPTH_BOUNDARY_M
# Depth samples closer than this are treated as the same surface.
DEPTH_AMBIGUITY_M = 0.15
# Floor for the reported endpoint uncertainty; depth quantisation and the line
# fit residual both contribute.
MIN_ENDPOINT_UNCERTAINTY_M = 0.02
MAX_ENDPOINT_UNCERTAINTY_M = 0.15

DEFAULT_HSV = {"h_low": 5, "h_high": 35, "s_low": 80, "v_low": 40}


def requests_color_mask(rgb, hsv=None):
    """Return True when an RGB triple falls inside the orange target mask."""
    if rgb is None:
        return None
    hsv = hsv or DEFAULT_HSV
    red, green, blue = (float(value) for value in rgb)
    maximum = max(red, green, blue)
    minimum = min(red, green, blue)
    delta = maximum - minimum
    if maximum <= 0.0:
        return False
    saturation = 255.0 * delta / maximum
    value = maximum
    if delta <= 0.0:
        hue = 0.0
    elif maximum == red:
        hue = 60.0 * (((green - blue) / delta) % 6.0)
    elif maximum == green:
        hue = 60.0 * ((blue - red) / delta + 2.0)
    else:
        hue = 60.0 * ((red - green) / delta + 4.0)
    # OpenCV stores hue in 0..179 for 8-bit images.
    hue = hue / 2.0
    return (
        hsv["h_low"] <= hue <= hsv["h_high"]
        and saturation >= hsv["s_low"]
        and value >= hsv["v_low"]
    )


def image_border_clearance(u, v, width, height):
    """Distance in pixels from a pixel to the nearest image border."""
    return int(min(u, v, width - 1 - u, height - 1 - v))


def adjacent_outside_pixel(inside_uv, reference_uv, width, height):
    """Pick the 4-connected neighbour that continues away from the segment.

    ``reference_uv`` is a pixel further inside the segment, so the direction
    from it to ``inside_uv`` points outwards along the wall. The returned pixel
    is the first sample beyond the terminal and is always 4-adjacent to
    ``inside_uv``, which is what the reconstruction validator requires.
    """
    u, v = int(inside_uv[0]), int(inside_uv[1])
    ru, rv = int(reference_uv[0]), int(reference_uv[1])
    du, dv = u - ru, v - rv
    neighbours = ((u + 1, v), (u - 1, v), (u, v + 1), (u, v - 1))
    best = None
    for candidate in neighbours:
        cu, cv = candidate
        if not (0 <= cu < width and 0 <= cv < height):
            continue
        score = (cu - u) * du + (cv - v) * dv
        # A perpendicular neighbour lies beside the wall, not beyond its end,
        # so it cannot serve as the outside sample.
        if score <= 0:
            continue
        if best is None or score > best[0]:
            best = (score, candidate)
    if best is None:
        return None
    return best[1]


def classify_terminal(
    inside_uv,
    reference_uv,
    inside_rgb,
    inside_depth_m,
    outside_rgb,
    outside_depth_m,
    width,
    height,
    hsv=None,
):
    """Classify why a segmented wall patch stopped at ``inside_uv``.

    Returns a mapping with the endpoint class, the derived visibility, the
    boundary pair actually sampled, the border clearance and the reasons that
    drove the decision. The caller is responsible for attaching the odometry
    point and the timestamp provenance.
    """
    hsv = hsv or DEFAULT_HSV
    u, v = int(inside_uv[0]), int(inside_uv[1])
    clearance = image_border_clearance(u, v, width, height)
    outside_uv = adjacent_outside_pixel(inside_uv, reference_uv, width, height)
    outside_clearance = (
        image_border_clearance(*outside_uv, width, height)
        if outside_uv is not None
        else -1
    )
    reasons = []

    boundary_pair = {
        "inside_pixel_uv": [u, v],
        "outside_pixel_uv": list(outside_uv) if outside_uv else None,
        "inside_depth_m": float(inside_depth_m) if inside_depth_m is not None else None,
        "outside_depth_m": float(outside_depth_m) if outside_depth_m is not None else None,
        "inside_rgb": [int(value) for value in inside_rgb] if inside_rgb is not None else None,
        "outside_rgb": [int(value) for value in outside_rgb] if outside_rgb is not None else None,
        "outside_image_border_clearance_px": outside_clearance,
        "image_width_px": int(width),
        "image_height_px": int(height),
    }

    if outside_uv is None:
        if clearance < MIN_PIXEL_CLEARANCE_PX:
            reasons.append("terminal_pixel_clipped_by_image_border")
            return {
                "endpoint_class": ENDPOINT_CLASS_IMAGE_BOUNDARY,
                "status": "clipped",
                "visibility": "clipped",
                "boundary_pair": boundary_pair,
                "image_border_clearance_px": clearance,
                "reasons": reasons,
            }
        reasons.append("no_adjacent_pixel_beyond_terminal")
        return {
            "endpoint_class": ENDPOINT_CLASS_UNKNOWN,
            "status": "ambiguous",
            "visibility": "unknown",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }

    if (
        clearance < MIN_PIXEL_CLEARANCE_PX
        or outside_clearance < MIN_PIXEL_CLEARANCE_PX
    ):
        reasons.append("terminal_pixel_clipped_by_image_border")
        return {
            "endpoint_class": ENDPOINT_CLASS_IMAGE_BOUNDARY,
            "status": "clipped",
            "visibility": "clipped",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }

    inside_is_target = requests_color_mask(inside_rgb, hsv)
    outside_is_target = requests_color_mask(outside_rgb, hsv)
    if inside_is_target is None or outside_is_target is None:
        reasons.append("boundary_pair_rgb_invalid")
        return {
            "endpoint_class": ENDPOINT_CLASS_UNKNOWN,
            "status": "ambiguous",
            "visibility": "unknown",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }
    if inside_is_target is not True:
        reasons.append("terminal_pixel_not_target_colour")
    if outside_is_target is not False:
        reasons.append("adjacent_pixel_still_target_colour")

    if inside_is_target is not True or outside_is_target is not False:
        # The mask did not actually transition at this pixel, so the segment
        # boundary is a segmentation artefact rather than a surface end.
        return {
            "endpoint_class": ENDPOINT_CLASS_SEGMENTATION_BOUNDARY,
            "status": "ambiguous",
            "visibility": "ambiguous",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }

    if (
        inside_depth_m is None
        or outside_depth_m is None
        or not math.isfinite(float(inside_depth_m))
        or not math.isfinite(float(outside_depth_m))
        or float(inside_depth_m) <= 0.0
        or float(outside_depth_m) <= 0.0
    ):
        reasons.append("boundary_pair_depth_invalid")
        return {
            "endpoint_class": ENDPOINT_CLASS_UNKNOWN,
            "status": "ambiguous",
            "visibility": "unknown",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }

    depth_delta = float(outside_depth_m) - float(inside_depth_m)
    if depth_delta >= MIN_DEPTH_BOUNDARY_M:
        reasons.append("surface_behind_terminal_is_farther")
        return {
            "endpoint_class": ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
            "status": "observed",
            "visibility": "visible",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }
    if depth_delta <= -MIN_DEPTH_BOUNDARY_M:
        reasons.append("surface_behind_terminal_is_nearer_occluder")
        return {
            "endpoint_class": ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
            "status": "occluded",
            "visibility": "occluded",
            "boundary_pair": boundary_pair,
            "image_border_clearance_px": clearance,
            "reasons": reasons,
        }
    reasons.append("depth_step_below_boundary_threshold")
    return {
        "endpoint_class": ENDPOINT_CLASS_UNKNOWN,
        "status": "ambiguous",
        "visibility": "ambiguous",
        "boundary_pair": boundary_pair,
        "image_border_clearance_px": clearance,
        "reasons": reasons,
    }


def endpoint_uncertainty(line_rmse_m, depth_m):
    """Combine the line-fit residual and depth quantisation into one sigma."""
    rmse = float(line_rmse_m) if math.isfinite(float(line_rmse_m)) else 0.0
    # Depth noise grows with range; 1 % of range is a conservative floor.
    depth_term = 0.01 * float(depth_m)
    sigma = math.hypot(max(rmse, 0.0), depth_term)
    return min(max(sigma, MIN_ENDPOINT_UNCERTAINTY_M), MAX_ENDPOINT_UNCERTAINTY_M)


def build_endpoint_evidence(
    classification,
    *,
    observation_id,
    timestamp_ns,
    which,
    pixel_uv,
    depth_m,
    odom_xyz_m,
    tf_lookup_stamp_ns,
    camera_info_stamp_ns,
    line_rmse_m,
    camera_odom_xyz_m=None,
    outside_odom_xyz_m=None,
):
    """Turn a classification result into a validated ``EndpointEvidence``."""
    return EndpointEvidence(
        endpoint_class=classification["endpoint_class"],
        status=classification["status"],
        uncertainty_1sigma_m=endpoint_uncertainty(line_rmse_m, depth_m),
        source_observation_id=observation_id,
        timestamp_ns=int(timestamp_ns),
        pixel_uv=tuple(int(value) for value in pixel_uv),
        depth_m=float(depth_m),
        odom_xyz_m=tuple(float(value) for value in odom_xyz_m),
        tf_lookup_stamp_ns=int(tf_lookup_stamp_ns),
        camera_info_stamp_ns=int(camera_info_stamp_ns),
        visibility=classification["visibility"],
        boundary_pair=dict(classification["boundary_pair"]),
        image_border_clearance_px=int(classification["image_border_clearance_px"]),
        which=which,
        notes=";".join(classification.get("reasons", ())),
        camera_odom_xyz_m=(
            tuple(float(value) for value in camera_odom_xyz_m)
            if camera_odom_xyz_m is not None
            else None
        ),
        outside_odom_xyz_m=(
            tuple(float(value) for value in outside_odom_xyz_m)
            if outside_odom_xyz_m is not None
            else None
        ),
    )


def physical_endpoint_candidates(evidence):
    """Return only the XY points that are genuine physical endpoint claims."""
    return tuple(
        (item.odom_xyz_m[0], item.odom_xyz_m[1])
        for item in evidence
        if item.endpoint_class == ENDPOINT_CLASS_PHYSICAL_ENDPOINT
        and item.status == "observed"
    )
