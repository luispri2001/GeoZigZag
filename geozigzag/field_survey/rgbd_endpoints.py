"""Sample and classify RGB-D wall terminals into endpoint evidence.

The classifier in :mod:`geozigzag.field_survey.endpoints` decides *why* a
segmented wall patch stopped. This module supplies the raw samples that
decision needs: the terminal pixel, the first pixel beyond it, the colour and
depth at both, and the odometry projection of each.

It stays pure standard library. A caller that owns the decoded frame (for
example the offline rosbag adapter, which already has OpenCV and NumPy) passes
a :class:`FrameSampler` and a projection callable. That keeps the authoritative
colour-mask decision with the caller instead of relying on the pure-Python
approximation, which can disagree with OpenCV exactly on a hue threshold.
"""

from __future__ import annotations

import math

from .endpoints import (
    ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
    adjacent_outside_pixel,
    build_endpoint_evidence,
    classify_terminal,
    has_physical_mask_transition,
    normalize_mask_decision,
    physical_endpoint_candidates,
)

# How many pixels to step back along the segment when choosing the reference
# pixel that defines the outward direction. One step is too noisy because the
# terminal pixel itself may sit on a mask edge.
DEFAULT_REFERENCE_STEPS = 3


class FrameSampler:
    """Read-only accessor for one rectified RGB-D frame.

    Subclasses provide the three lookups. ``is_target`` must return the
    authoritative colour-mask decision for the pixel, or ``None`` when the
    pixel lies outside the image.
    """

    def rgb(self, u, v):
        raise NotImplementedError

    def depth(self, u, v):
        raise NotImplementedError

    def is_target(self, u, v):
        raise NotImplementedError


def terminal_reference_pixel(ordered_pixels, terminal_index, min_steps=DEFAULT_REFERENCE_STEPS):
    """Pick a pixel further inside the segment to define the outward direction.

    ``ordered_pixels`` must be ordered along the fitted wall direction, so the
    pixel at ``terminal_index`` is one end of the observed patch. The returned
    pixel lies ``min_steps`` positions inward, which makes the direction from
    it to the terminal point outwards along the wall.
    """
    count = len(ordered_pixels)
    if count < 2:
        return None
    index = int(terminal_index)
    if index < 0 or index >= count:
        return None
    steps = max(1, int(min_steps))
    if index == 0:
        candidate = min(count - 1, steps)
    elif index == count - 1:
        candidate = max(0, count - 1 - steps)
    else:
        candidate = index - steps if index >= steps else index + steps
    if candidate == index:
        return None
    return tuple(int(value) for value in ordered_pixels[candidate])


def _valid_depth(value):
    return (
        value is not None
        and not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(float(value))
        and float(value) > 0.0
    )


def classify_wall_terminal(
    sampler,
    *,
    observation_id,
    timestamp_ns,
    which,
    terminal_uv,
    reference_uv,
    width,
    height,
    line_rmse_m,
    project_to_odom,
    camera_odom_xyz_m,
    tf_lookup_stamp_ns,
    camera_info_stamp_ns,
):
    """Classify one wall terminal and build its evidence when it is usable.

    Returns a mapping with the raw ``classification``, the constructed
    ``evidence`` (``None`` when the terminal cannot carry evidence, for example
    because its depth sample is invalid) and a ``reason`` explaining a missing
    evidence record. The caller keeps the classification even when no evidence
    is produced, so an unusable terminal is still reported rather than silently
    dropped.
    """
    terminal_uv = (int(terminal_uv[0]), int(terminal_uv[1]))
    reference_uv = (int(reference_uv[0]), int(reference_uv[1]))
    inside_rgb = sampler.rgb(*terminal_uv)
    raw_inside_depth = sampler.depth(*terminal_uv)
    inside_depth = float(raw_inside_depth) if _valid_depth(raw_inside_depth) else None
    outside_uv = adjacent_outside_pixel(terminal_uv, reference_uv, width, height)
    outside_rgb = sampler.rgb(*outside_uv) if outside_uv is not None else None
    raw_outside_depth = sampler.depth(*outside_uv) if outside_uv is not None else None
    outside_depth = float(raw_outside_depth) if _valid_depth(raw_outside_depth) else None
    inside_is_target = normalize_mask_decision(
        sampler.is_target(*terminal_uv), "inside mask decision"
    )
    outside_is_target = (
        normalize_mask_decision(sampler.is_target(*outside_uv), "outside mask decision")
        if outside_uv is not None
        else None
    )

    classification = classify_terminal(
        inside_uv=terminal_uv,
        reference_uv=reference_uv,
        inside_rgb=inside_rgb,
        inside_depth_m=inside_depth,
        outside_rgb=outside_rgb,
        outside_depth_m=outside_depth,
        width=width,
        height=height,
        inside_is_target=inside_is_target,
        outside_is_target=outside_is_target,
    )

    result = {
        "classification": classification,
        "evidence": None,
        "reason": None,
        "terminal_uv": terminal_uv,
        "reference_uv": reference_uv,
        "outside_uv": outside_uv,
        "inside_rgb": inside_rgb,
        "outside_rgb": outside_rgb,
        "inside_depth_m": inside_depth,
        "outside_depth_m": outside_depth,
    }

    if inside_depth is None:
        result["reason"] = "terminal_depth_invalid"
        return result

    odom_xyz_m = project_to_odom(terminal_uv[0], terminal_uv[1], float(inside_depth))
    outside_odom_xyz_m = (
        project_to_odom(outside_uv[0], outside_uv[1], float(outside_depth))
        if outside_uv is not None and outside_depth is not None
        else None
    )

    result["evidence"] = build_endpoint_evidence(
        classification,
        observation_id=observation_id,
        timestamp_ns=timestamp_ns,
        which=which,
        pixel_uv=terminal_uv,
        depth_m=float(inside_depth),
        odom_xyz_m=odom_xyz_m,
        tf_lookup_stamp_ns=tf_lookup_stamp_ns,
        camera_info_stamp_ns=camera_info_stamp_ns,
        line_rmse_m=line_rmse_m,
        camera_odom_xyz_m=camera_odom_xyz_m,
        outside_odom_xyz_m=outside_odom_xyz_m,
    )
    return result


def physical_candidates_from_evidence(evidence):
    """Return only the XY points that are genuine physical endpoint claims."""
    return physical_endpoint_candidates(evidence)


def is_physical_endpoint(evidence):
    """True when one evidence record shows a single-view physical transition.

    This is deliberately *not* a promotion decision. A single view cannot
    distinguish a longitudinal wall end from a corner, hole, occlusion, floor
    edge or paint boundary, so callers must treat a ``True`` result as a
    candidate and let the estimator's repeated-view gate decide whether the
    endpoint may be reported as observed.
    """
    return (
        evidence is not None
        and evidence.endpoint_class == ENDPOINT_CLASS_PHYSICAL_ENDPOINT
        and evidence.status == "observed"
        and has_physical_mask_transition(evidence)
    )


def is_promoted_physical_endpoint(evidence_items, min_views=2, min_pose_separation_m=0.25):
    """True only when repeated, separated views agree on a physical end.

    ``evidence_items`` must be the evidence attached to one wall end. The gate
    mirrors the estimator's promotion rule: at least ``min_views`` distinct
    captures, camera positions separated by at least ``min_pose_separation_m``,
    and mutually consistent endpoint positions. Anything less stays a
    candidate.
    """
    usable = [
        item
        for item in evidence_items
        if is_physical_endpoint(item)
        and item.camera_odom_xyz_m is not None
        and item.image_border_clearance_px >= 2
    ]
    if len({item.timestamp_ns for item in usable}) < min_views:
        return False
    if len({item.source_observation_id for item in usable}) < min_views:
        return False
    positions = [item.camera_odom_xyz_m[:2] for item in usable]
    separation = 0.0
    for index, first in enumerate(positions):
        for second in positions[index + 1:]:
            separation = max(separation, math.dist(first, second))
    if separation < min_pose_separation_m:
        return False
    points = [(item.odom_xyz_m[0], item.odom_xyz_m[1]) for item in usable]
    spread = 0.0
    for index, first in enumerate(points):
        for second in points[index + 1:]:
            spread = max(spread, math.dist(first, second))
    return spread <= 0.10
