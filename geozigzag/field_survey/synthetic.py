"""Deterministic synthetic parallel-wall observations for offline tests."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .models import (
    EndpointEvidence,
    Point2,
    PointLL,
    SurveyDataset,
    TimedRobotPose,
    WallSegmentObservation,
)


@dataclass(frozen=True)
class SyntheticTruth:
    """Known generated geometry, deliberately separate from estimator input."""

    origin_wgs84: PointLL
    row_direction_deg: float
    row_spacing_m: float
    wall_count: int
    wall_length_m: float
    wall_offsets_m: tuple[float, ...]
    lane_offsets_m: tuple[float, ...]
    wall_endpoints_enu_m: tuple[tuple[Point2, Point2], ...]
    nominal_observation_count: int


@dataclass(frozen=True)
class SyntheticCase:
    dataset: SurveyDataset
    truth: SyntheticTruth


def make_parallel_wall_case(
    *,
    seed: int = 7,
    row_direction_deg: float = 0.0,
    row_spacing_m: float = 1.0,
    wall_count: int = 3,
    wall_length_m: float = 10.0,
    segment_length_m: float = 0.5,
    noise_std_m: float = 0.02,
    missing_observation_probability: float = 0.0,
    outlier_probability: float = 0.0,
    endpoint_evidence: bool = True,
    origin_wgs84: PointLL = (42.0, -5.0),
) -> SyntheticCase:
    """Create noisy local points and explicitly synthetic endpoint fixtures."""
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError("Synthetic seed must be an integer.")
    if isinstance(wall_count, bool) or not isinstance(wall_count, int) or wall_count < 2:
        raise ValueError("Wall count must be an integer of at least two.")
    for name, value in (
        ("Row spacing", row_spacing_m),
        ("Wall length", wall_length_m),
        ("Segment length", segment_length_m),
        ("Noise", noise_std_m),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(f"{name} must be finite and positive.")
    for name, value in (
        ("Missing observation probability", missing_observation_probability),
        ("Outlier probability", outlier_probability),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or not 0.0 <= value < 1.0
        ):
            raise ValueError(f"{name} must be in [0, 1).")
    if (
        isinstance(row_direction_deg, bool)
        or not isinstance(row_direction_deg, (int, float))
        or not math.isfinite(row_direction_deg)
    ):
        raise ValueError("Row direction must be finite.")
    if (
        isinstance(origin_wgs84, (str, bytes))
        or len(origin_wgs84) != 2
        or any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in origin_wgs84
        )
        or not -85.0 <= origin_wgs84[0] <= 85.0
        or not -180.0 <= origin_wgs84[1] <= 180.0
    ):
        raise ValueError("Synthetic origin must be a valid WGS84 coordinate pair.")

    rng = random.Random(seed)
    bearing = math.radians(row_direction_deg % 180.0)
    along = math.sin(bearing), math.cos(bearing)
    normal = math.cos(bearing), -math.sin(bearing)
    offsets = tuple((index - (wall_count - 1) / 2.0) * row_spacing_m for index in range(wall_count))
    lane_offsets = tuple(
        (first + second) / 2.0 for first, second in zip(offsets, offsets[1:])
    )

    start = -wall_length_m / 2.0
    interval_count = math.ceil(wall_length_m / segment_length_m)
    intervals = [
        (start + index * segment_length_m, min(start + (index + 1) * segment_length_m, wall_length_m / 2.0))
        for index in range(interval_count)
    ]
    segments = []
    robot_poses = []
    nominal_observation_count = interval_count * wall_count
    for frame_index, (low, high) in enumerate(intervals):
        middle = (low + high) / 2.0
        robot_position = (
            lane_offsets[0] * normal[0] + middle * along[0],
            lane_offsets[0] * normal[1] + middle * along[1],
        )
        stamp = frame_index * 1_000_000_000
        robot_poses.append(TimedRobotPose(stamp, robot_position, bearing))
        sample_count = max(6, math.ceil((high - low) / 0.08))
        for wall_index, offset in enumerate(offsets):
            if rng.random() < missing_observation_probability:
                continue
            points = []
            for sample_index in range(sample_count):
                fraction = sample_index / (sample_count - 1)
                along_position = low + fraction * (high - low)
                base_x = offset * normal[0] + along_position * along[0]
                base_y = offset * normal[1] + along_position * along[1]
                x = base_x + rng.gauss(0.0, noise_std_m)
                y = base_y + rng.gauss(0.0, noise_std_m)
                z = rng.uniform(0.0, 0.5) + rng.gauss(0.0, noise_std_m)
                if rng.random() < outlier_probability:
                    x += rng.uniform(-0.8, 0.8)
                    y += rng.uniform(-0.8, 0.8)
                    z += rng.uniform(-0.5, 0.5)
                points.append((x, y, z))

            endpoint_candidates = []
            if endpoint_evidence and frame_index == 0:
                endpoint_candidates.append(
                    (
                        offset * normal[0] + start * along[0]
                        + rng.gauss(0.0, noise_std_m),
                        offset * normal[1] + start * along[1]
                        + rng.gauss(0.0, noise_std_m),
                    )
                )
            if endpoint_evidence and frame_index == interval_count - 1:
                endpoint_candidates.append(
                    (
                        offset * normal[0] + wall_length_m / 2.0 * along[0]
                        + rng.gauss(0.0, noise_std_m),
                        offset * normal[1] + wall_length_m / 2.0 * along[1]
                        + rng.gauss(0.0, noise_std_m),
                    )
                )
            endpoint_evidence_items = []
            endpoint_sides = []
            if endpoint_evidence and frame_index < min(3, interval_count):
                endpoint_sides.append(("local_start", start))
            if endpoint_evidence and frame_index >= max(0, interval_count - 3):
                endpoint_sides.append(("local_end", wall_length_m / 2.0))
            for side_index, (which, terminal_s) in enumerate(endpoint_sides):
                u = 200 + wall_index * 20 + frame_index % 10
                v = 180 + wall_index * 10 + side_index * 2
                outside_u = u - 1 if which == "local_start" else u + 1
                inside_depth_m = 2.0
                outside_depth_m = 3.0
                endpoint_xy = (
                    offset * normal[0] + terminal_s * along[0]
                    + rng.gauss(0.0, noise_std_m),
                    offset * normal[1] + terminal_s * along[1]
                    + rng.gauss(0.0, noise_std_m),
                )
                outside_s = terminal_s - 0.2 if which == "local_start" else terminal_s + 0.2
                outside_xy = (
                    offset * normal[0] + outside_s * along[0],
                    offset * normal[1] + outside_s * along[1],
                )
                clearance = min(u, v, 639 - u, 479 - v)
                outside_clearance = min(
                    outside_u, v, 639 - outside_u, 479 - v
                )
                sigma = min(max(math.hypot(noise_std_m, 0.02), 0.02), 0.15)
                endpoint_evidence_items.append(
                    EndpointEvidence(
                        endpoint_class="physical_endpoint",
                        status="observed",
                        uncertainty_1sigma_m=sigma,
                        source_observation_id=(
                            f"wall-{wall_index + 1}-frame-{frame_index + 1}"
                        ),
                        timestamp_ns=stamp,
                        pixel_uv=(u, v),
                        depth_m=inside_depth_m,
                        odom_xyz_m=(*endpoint_xy, 0.5),
                        tf_lookup_stamp_ns=stamp,
                        camera_info_stamp_ns=stamp,
                        visibility="visible",
                        boundary_pair={
                            "inside_pixel_uv": [u, v],
                            "outside_pixel_uv": [outside_u, v],
                            "inside_depth_m": inside_depth_m,
                            "outside_depth_m": outside_depth_m,
                            "inside_rgb": [230, 120, 20],
                            "outside_rgb": [120, 120, 120],
                            "outside_image_border_clearance_px": outside_clearance,
                            "image_width_px": 640,
                            "image_height_px": 480,
                        },
                        image_border_clearance_px=clearance,
                        which=which,
                        notes="synthetic_fixture_endpoint",
                        camera_odom_xyz_m=(*robot_position, 1.0),
                        outside_odom_xyz_m=(*outside_xy, 0.5),
                    )
                )
            segments.append(
                WallSegmentObservation(
                    observation_id=f"wall-{wall_index + 1}-frame-{frame_index + 1}",
                    timestamp_ns=stamp,
                    points_enu_m=tuple(points),
                    endpoint_candidates_enu_m=tuple(endpoint_candidates),
                    endpoint_evidence=tuple(endpoint_evidence_items),
                )
            )

    endpoints = tuple(
        (
            (
                offset * normal[0] + start * along[0],
                offset * normal[1] + start * along[1],
            ),
            (
                offset * normal[0] + wall_length_m / 2.0 * along[0],
                offset * normal[1] + wall_length_m / 2.0 * along[1],
            ),
        )
        for offset in offsets
    )
    truth = SyntheticTruth(
        origin_wgs84=tuple(float(value) for value in origin_wgs84),
        row_direction_deg=row_direction_deg % 180.0,
        row_spacing_m=float(row_spacing_m),
        wall_count=wall_count,
        wall_length_m=float(wall_length_m),
        wall_offsets_m=offsets,
        lane_offsets_m=lane_offsets,
        wall_endpoints_enu_m=endpoints,
        nominal_observation_count=nominal_observation_count,
    )
    dataset = SurveyDataset(
        origin_wgs84=truth.origin_wgs84,
        segments=tuple(segments),
        robot_poses=tuple(robot_poses),
    )
    return SyntheticCase(dataset=dataset, truth=truth)
