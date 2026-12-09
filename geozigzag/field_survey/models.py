"""Source-independent contracts for metric field survey observations."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TypeAlias

from ..robot import RobotProfile

Point2: TypeAlias = tuple[float, float]
Point3: TypeAlias = tuple[float, float, float]
PointLL: TypeAlias = tuple[float, float]
MAX_ENDPOINT_CAMERA_INFO_SKEW_NS = 50_000_000
MIN_ENDPOINT_DEPTH_BOUNDARY_M = 0.15


class _FrozenDict(dict):
    """JSON-compatible immutable dict used for endpoint sample provenance."""

    def __init__(self, values=()):
        dict.__init__(self, values)

    def _immutable(self, *_args, **_kwargs):
        raise TypeError("Endpoint boundary provenance is immutable.")

    __setitem__ = _immutable
    __delitem__ = _immutable
    clear = _immutable
    pop = _immutable
    popitem = _immutable
    setdefault = _immutable
    update = _immutable
    __ior__ = _immutable


def _freeze_boundary_value(value):
    if isinstance(value, dict):
        return _FrozenDict({key: _freeze_boundary_value(item) for key, item in value.items()})
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_boundary_value(item) for item in value)
    return value


class InsufficientObservationsError(ValueError):
    """Raised when observations cannot support the requested field estimate."""

    def __init__(self, message, *, model_selection_candidates=()):
        super().__init__(message)
        self.model_selection_candidates = tuple(model_selection_candidates)


def _finite_tuple(values, length: int, label: str) -> tuple[float, ...]:
    if not isinstance(values, (tuple, list)) or len(values) != length:
        raise ValueError(f"{label} must contain {length} finite numbers.")
    if any(
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        for value in values
    ):
        raise ValueError(f"{label} must contain {length} finite numbers.")
    return tuple(float(value) for value in values)


@dataclass(frozen=True)
class EndpointEvidence:
    """One classified terminal observation for a wall end.

    ``endpoint_class`` records *why* the observed segment stopped, so that an
    image, occlusion or segmentation boundary can never be promoted to a
    physical wall endpoint merely because it aligns with a fitted wall line.
    """

    endpoint_class: str
    status: str
    uncertainty_1sigma_m: float
    source_observation_id: str
    timestamp_ns: int
    pixel_uv: tuple[int, int]
    depth_m: float
    odom_xyz_m: Point3
    tf_lookup_stamp_ns: int
    camera_info_stamp_ns: int
    visibility: str
    boundary_pair: dict[str, object]
    image_border_clearance_px: int
    which: str
    notes: str = ""
    camera_odom_xyz_m: Point3 | None = None
    outside_odom_xyz_m: Point3 | None = None
    # Colour-mask provenance. ``mask_source`` records whether the decisions
    # came from an authoritative mask (for example OpenCV) or from the
    # pure-Python approximation, so the estimator can consume the same decision
    # instead of silently recomputing it from RGB.
    mask_source: str | None = None
    inside_is_target: bool | None = None
    outside_is_target: bool | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.endpoint_class, str) or not self.endpoint_class.strip():
            raise ValueError("Endpoint class must be a non-empty string.")
        if not isinstance(self.status, str) or not self.status.strip():
            raise ValueError("Endpoint status must be a non-empty string.")
        if (
            isinstance(self.uncertainty_1sigma_m, bool)
            or not isinstance(self.uncertainty_1sigma_m, (int, float))
            or not math.isfinite(self.uncertainty_1sigma_m)
            or self.uncertainty_1sigma_m <= 0.0
        ):
            raise ValueError("Endpoint uncertainty must be finite and positive.")
        if (
            not isinstance(self.source_observation_id, str)
            or not self.source_observation_id.strip()
        ):
            raise ValueError("Endpoint evidence needs a source observation id.")
        if (
            isinstance(self.timestamp_ns, bool)
            or not isinstance(self.timestamp_ns, int)
            or self.timestamp_ns < 0
        ):
            raise ValueError(
                "Endpoint evidence timestamp must be a non-negative integer nanosecond value."
            )
        for label, stamp in (
            ("TF lookup", self.tf_lookup_stamp_ns),
            ("CameraInfo", self.camera_info_stamp_ns),
        ):
            if isinstance(stamp, bool) or not isinstance(stamp, int) or stamp < 0:
                raise ValueError(
                    f"Endpoint {label} timestamp must be a non-negative integer nanosecond value."
                )
        if self.tf_lookup_stamp_ns != self.timestamp_ns:
            raise ValueError("Endpoint evidence TF lookup must use the observation timestamp.")
        if abs(self.camera_info_stamp_ns - self.timestamp_ns) > MAX_ENDPOINT_CAMERA_INFO_SKEW_NS:
            raise ValueError("Endpoint CameraInfo timestamp is too far from the capture.")
        if (
            not isinstance(self.pixel_uv, (tuple, list))
            or len(self.pixel_uv) != 2
            or any(
                isinstance(value, bool) or not isinstance(value, int) or value < 0
                for value in self.pixel_uv
            )
        ):
            raise ValueError("Endpoint evidence pixel must be two non-negative integers.")
        if (
            isinstance(self.depth_m, bool)
            or not isinstance(self.depth_m, (int, float))
            or not math.isfinite(self.depth_m)
            or self.depth_m <= 0.0
        ):
            raise ValueError("Endpoint evidence depth must be finite and positive.")
        if self.which not in {"local_start", "local_end"}:
            raise ValueError("Endpoint evidence must identify local_start or local_end.")
        if not isinstance(self.boundary_pair, dict):
            raise ValueError("Endpoint evidence boundary pair must be a mapping.")
        if self.mask_source not in {None, "authoritative", "rgb_approximation"}:
            raise ValueError("Endpoint evidence mask source is unsupported.")
        for label, decision in (
            ("inside", self.inside_is_target),
            ("outside", self.outside_is_target),
        ):
            if decision is not None and type(decision) is not bool:
                raise ValueError(f"Endpoint {label} mask decision must be bool or None.")
        if self.mask_source is None and (
            self.inside_is_target is not None or self.outside_is_target is not None
        ):
            raise ValueError("Endpoint mask decisions need an explicit source.")
        if self.mask_source == "authoritative" and (
            self.inside_is_target is None and self.outside_is_target is None
        ):
            raise ValueError("Authoritative endpoint mask evidence needs at least one decision.")
        if self.endpoint_class == "physical_endpoint" and self.mask_source is not None and (
            self.inside_is_target is not True or self.outside_is_target is not False
        ):
            raise ValueError(
                "Physical endpoint evidence requires a complete target-mask transition."
            )
        if self.endpoint_class == "physical_endpoint":
            boundary = self.boundary_pair
            inside_uv = boundary.get("inside_pixel_uv")
            outside_uv = boundary.get("outside_pixel_uv")

            def valid_pixel(value):
                return (
                    isinstance(value, (tuple, list))
                    and len(value) == 2
                    and all(
                        not isinstance(item, bool)
                        and isinstance(item, int)
                        and item >= 0
                        for item in value
                    )
                )

            if not valid_pixel(inside_uv) or not valid_pixel(outside_uv):
                raise ValueError("Physical endpoint evidence needs two valid boundary pixels.")
            if tuple(inside_uv) != tuple(self.pixel_uv):
                raise ValueError("Physical endpoint inside pixel must match the evidence pixel.")
            if abs(inside_uv[0] - outside_uv[0]) + abs(inside_uv[1] - outside_uv[1]) != 1:
                raise ValueError("Physical endpoint boundary pixels must be 4-connected adjacent.")
            image_width = boundary.get("image_width_px")
            image_height = boundary.get("image_height_px")
            if (
                isinstance(image_width, bool)
                or not isinstance(image_width, int)
                or image_width <= 0
                or isinstance(image_height, bool)
                or not isinstance(image_height, int)
                or image_height <= 0
                or inside_uv[0] >= image_width
                or outside_uv[0] >= image_width
                or inside_uv[1] >= image_height
                or outside_uv[1] >= image_height
            ):
                raise ValueError("Physical endpoint boundary pixels must lie inside the image.")

            inside_depth = boundary.get("inside_depth_m")
            outside_depth = boundary.get("outside_depth_m")
            if (
                isinstance(inside_depth, bool)
                or not isinstance(inside_depth, (int, float))
                or not math.isfinite(inside_depth)
                or abs(float(inside_depth) - float(self.depth_m)) > 0.02
            ):
                raise ValueError("Physical endpoint inside depth must match the evidence depth.")
            if (
                isinstance(outside_depth, bool)
                or not isinstance(outside_depth, (int, float))
                or not math.isfinite(outside_depth)
                or outside_depth <= 0.0
                or float(outside_depth) - float(inside_depth) < MIN_ENDPOINT_DEPTH_BOUNDARY_M
            ):
                raise ValueError("Physical endpoint needs a farther outside depth sample.")

            def valid_rgb(value):
                return (
                    isinstance(value, (tuple, list))
                    and len(value) == 3
                    and all(
                        not isinstance(item, bool)
                        and isinstance(item, int)
                        and 0 <= item <= 255
                        for item in value
                    )
                )

            if not valid_rgb(boundary.get("inside_rgb")) or not valid_rgb(boundary.get("outside_rgb")):
                raise ValueError("Physical endpoint evidence needs both raw RGB boundary samples.")
            outside_clearance = boundary.get("outside_image_border_clearance_px")
            measured_inside_clearance = min(
                inside_uv[0], inside_uv[1], image_width - 1 - inside_uv[0], image_height - 1 - inside_uv[1]
            )
            measured_outside_clearance = min(
                outside_uv[0], outside_uv[1], image_width - 1 - outside_uv[0], image_height - 1 - outside_uv[1]
            )
            if (
                isinstance(outside_clearance, bool)
                or not isinstance(outside_clearance, int)
                or outside_clearance != measured_outside_clearance
                or isinstance(self.image_border_clearance_px, bool)
                or not isinstance(self.image_border_clearance_px, int)
                or self.image_border_clearance_px != measured_inside_clearance
                or outside_clearance < 2
                or self.image_border_clearance_px < 2
            ):
                raise ValueError("Physical endpoint boundary samples must report valid image-border clearance.")
            if self.status != "observed" or self.visibility != "visible":
                raise ValueError("Physical endpoint evidence must be observed and visible.")
        object.__setattr__(self, "pixel_uv", tuple(int(value) for value in self.pixel_uv))
        object.__setattr__(
            self, "odom_xyz_m", _finite_tuple(self.odom_xyz_m, 3, "Endpoint odom point")
        )
        if self.camera_odom_xyz_m is not None:
            object.__setattr__(
                self,
                "camera_odom_xyz_m",
                _finite_tuple(self.camera_odom_xyz_m, 3, "Camera odom point"),
            )
        if self.outside_odom_xyz_m is not None:
            object.__setattr__(
                self,
                "outside_odom_xyz_m",
                _finite_tuple(self.outside_odom_xyz_m, 3, "Outside-boundary odom point"),
            )
        object.__setattr__(self, "uncertainty_1sigma_m", float(self.uncertainty_1sigma_m))
        object.__setattr__(self, "depth_m", float(self.depth_m))
        object.__setattr__(
            self, "image_border_clearance_px", int(self.image_border_clearance_px)
        )
        object.__setattr__(
            self,
            "boundary_pair",
            _FrozenDict({
                key: _freeze_boundary_value(value)
                for key, value in self.boundary_pair.items()
            }),
        )


@dataclass(frozen=True)
class WallSegmentObservation:
    """One RGB-D segmented wall patch after transformation into local ENU."""

    observation_id: str
    timestamp_ns: int
    points_enu_m: tuple[Point3, ...]
    endpoint_candidates_enu_m: tuple[Point2, ...] = ()
    endpoint_evidence: tuple[EndpointEvidence, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.observation_id, str) or not self.observation_id.strip():
            raise ValueError("Observation id must be a non-empty string.")
        if (
            isinstance(self.timestamp_ns, bool)
            or not isinstance(self.timestamp_ns, int)
            or self.timestamp_ns < 0
        ):
            raise ValueError("Observation timestamp must be a non-negative integer nanosecond value.")
        if not isinstance(self.points_enu_m, (tuple, list)) or len(self.points_enu_m) < 2:
            raise ValueError("A wall segment needs at least two ENU points.")
        points = tuple(
            _finite_tuple(point, 3, "Wall point") for point in self.points_enu_m
        )
        candidates = tuple(
            _finite_tuple(point, 2, "Endpoint candidate")
            for point in self.endpoint_candidates_enu_m
        )
        evidence = tuple(self.endpoint_evidence)
        if any(not isinstance(item, EndpointEvidence) for item in evidence):
            raise ValueError("Endpoint evidence must be EndpointEvidence values.")
        if any(
            item.source_observation_id != self.observation_id
            or item.timestamp_ns != self.timestamp_ns
            for item in evidence
        ):
            raise ValueError(
                "Endpoint evidence must reference its parent observation id and timestamp."
            )
        object.__setattr__(self, "points_enu_m", points)
        object.__setattr__(self, "endpoint_candidates_enu_m", candidates)
        object.__setattr__(self, "endpoint_evidence", evidence)


@dataclass(frozen=True)
class TimedRobotPose:
    """Robot pose already expressed in the dataset's local ENU frame."""

    timestamp_ns: int
    position_enu_m: Point2
    heading_rad: float | None = None

    def __post_init__(self) -> None:
        if (
            isinstance(self.timestamp_ns, bool)
            or not isinstance(self.timestamp_ns, int)
            or self.timestamp_ns < 0
        ):
            raise ValueError("Pose timestamp must be a non-negative integer nanosecond value.")
        object.__setattr__(
            self, "position_enu_m", _finite_tuple(self.position_enu_m, 2, "Robot position")
        )
        if self.heading_rad is not None and (
            isinstance(self.heading_rad, bool)
            or not isinstance(self.heading_rad, (int, float))
            or not math.isfinite(self.heading_rad)
        ):
            raise ValueError("Robot heading must be finite when supplied.")
        if self.heading_rad is not None:
            object.__setattr__(self, "heading_rad", float(self.heading_rad))


@dataclass(frozen=True)
class SurveyDataset:
    """Transformed observations and robot poses with a WGS84 ENU origin."""

    origin_wgs84: PointLL
    segments: tuple[WallSegmentObservation, ...]
    robot_poses: tuple[TimedRobotPose, ...] = ()

    def __post_init__(self) -> None:
        origin = _finite_tuple(self.origin_wgs84, 2, "WGS84 origin")
        if not -85.0 <= origin[0] <= 85.0 or not -180.0 <= origin[1] <= 180.0:
            raise ValueError("WGS84 origin latitude/longitude is out of range.")
        if not isinstance(self.segments, (tuple, list)) or not self.segments:
            raise ValueError("Survey dataset needs at least one wall segment.")
        if any(not isinstance(item, WallSegmentObservation) for item in self.segments):
            raise ValueError("Survey segments must be WallSegmentObservation values.")
        ids = [item.observation_id for item in self.segments]
        if len(set(ids)) != len(ids):
            raise ValueError("Wall segment observation ids must be unique.")
        if not isinstance(self.robot_poses, (tuple, list)) or any(
            not isinstance(item, TimedRobotPose) for item in self.robot_poses
        ):
            raise ValueError("Robot poses must be TimedRobotPose values.")
        object.__setattr__(self, "origin_wgs84", origin)
        object.__setattr__(self, "segments", tuple(self.segments))
        object.__setattr__(self, "robot_poses", tuple(self.robot_poses))


@dataclass(frozen=True)
class EstimatorConfig:
    """Noise and minimum-coverage limits for the straight-row estimator."""

    # Kept for source compatibility with older callers. Model selection is
    # evidence-driven and deliberately does not use this legacy hint.
    expected_wall_count: int | None = None
    min_inlier_points: int = 5
    min_segment_span_m: float = 0.25
    point_inlier_threshold_m: float = 0.08
    min_inlier_ratio: float = 0.55
    orientation_tolerance_deg: float = 10.0
    max_model_orientation_spread_deg: float = 2.0
    max_orientation_weight_m: float = 1.0
    endpoint_candidate_tolerance_m: float = 0.15
    endpoint_support_consistency_tolerance_m: float = 0.1
    wall_cluster_tolerance_m: float = 0.25
    min_common_span_m: float = 2.0
    max_unobserved_gap_m: float = 0.75
    equal_spacing_tolerance_m: float = 0.2
    model_ambiguity_relative_tolerance: float = 0.05
    partial_mode_min_observations: int = 2
    partial_mode_min_extent_ratio: float = 0.5

    def __post_init__(self) -> None:
        if self.expected_wall_count is not None and (
            isinstance(self.expected_wall_count, bool)
            or not isinstance(self.expected_wall_count, int)
            or self.expected_wall_count < 2
        ):
            raise ValueError("Legacy expected wall count must be an integer of at least two.")
        if (
            isinstance(self.min_inlier_points, bool)
            or not isinstance(self.min_inlier_points, int)
            or self.min_inlier_points < 2
        ):
            raise ValueError("Minimum inlier point count must be an integer of at least two.")
        if (
            isinstance(self.partial_mode_min_observations, bool)
            or not isinstance(self.partial_mode_min_observations, int)
            or self.partial_mode_min_observations < 2
        ):
            raise ValueError("Partial mode observation minimum must be an integer of at least two.")
        for name in (
            "min_segment_span_m",
            "point_inlier_threshold_m",
            "orientation_tolerance_deg",
            "max_model_orientation_spread_deg",
            "max_orientation_weight_m",
            "endpoint_candidate_tolerance_m",
            "endpoint_support_consistency_tolerance_m",
            "wall_cluster_tolerance_m",
            "min_common_span_m",
            "max_unobserved_gap_m",
            "equal_spacing_tolerance_m",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"{name} must be finite and positive.")
        if not 0.0 < self.min_inlier_ratio <= 1.0:
            raise ValueError("Minimum inlier ratio must be in (0, 1].")
        if (
            isinstance(self.model_ambiguity_relative_tolerance, bool)
            or not isinstance(self.model_ambiguity_relative_tolerance, (int, float))
            or not math.isfinite(self.model_ambiguity_relative_tolerance)
            or not 0.0 < self.model_ambiguity_relative_tolerance < 1.0
        ):
            raise ValueError("Model ambiguity tolerance must be finite and in (0, 1).")
        if (
            isinstance(self.partial_mode_min_extent_ratio, bool)
            or not isinstance(self.partial_mode_min_extent_ratio, (int, float))
            or not math.isfinite(self.partial_mode_min_extent_ratio)
            or not 0.0 < self.partial_mode_min_extent_ratio < 1.0
        ):
            raise ValueError("Partial mode extent ratio must be finite and in (0, 1).")
        if self.orientation_tolerance_deg >= 45.0:
            raise ValueError("Orientation tolerance must be less than 45 degrees.")
        if self.max_model_orientation_spread_deg >= 45.0:
            raise ValueError("Model orientation spread limit must be less than 45 degrees.")


@dataclass(frozen=True)
class PlannerSettings:
    """Fixed navigation settings, kept separate from estimated field values."""

    point_spacing_m: float = 1.0
    start_corner: str = "nw"
    turn_clearance_margin_m: float = 0.1
    endpoint_alignment_tolerance_m: float = 0.15
    endpoint_offset_tolerance_m: float = 0.15
    robot: RobotProfile = field(default_factory=RobotProfile)

    def __post_init__(self) -> None:
        if (
            isinstance(self.point_spacing_m, bool)
            or not isinstance(self.point_spacing_m, (int, float))
            or not math.isfinite(self.point_spacing_m)
            or self.point_spacing_m < 0.1
        ):
            raise ValueError("Point spacing must be finite and at least 0.1 m.")
        if self.start_corner not in {"nw", "ne", "sw", "se"}:
            raise ValueError("Start corner must be nw, ne, sw or se.")
        if (
            isinstance(self.turn_clearance_margin_m, bool)
            or not isinstance(self.turn_clearance_margin_m, (int, float))
            or not math.isfinite(self.turn_clearance_margin_m)
            or self.turn_clearance_margin_m < 0.0
        ):
            raise ValueError("Turn clearance margin must be finite and non-negative.")
        object.__setattr__(self, "turn_clearance_margin_m", float(self.turn_clearance_margin_m))
        if (
            isinstance(self.endpoint_alignment_tolerance_m, bool)
            or not isinstance(self.endpoint_alignment_tolerance_m, (int, float))
            or not math.isfinite(self.endpoint_alignment_tolerance_m)
            or self.endpoint_alignment_tolerance_m <= 0.0
        ):
            raise ValueError("Endpoint alignment tolerance must be finite and positive.")
        object.__setattr__(
            self,
            "endpoint_alignment_tolerance_m",
            float(self.endpoint_alignment_tolerance_m),
        )
        if (
            isinstance(self.endpoint_offset_tolerance_m, bool)
            or not isinstance(self.endpoint_offset_tolerance_m, (int, float))
            or not math.isfinite(self.endpoint_offset_tolerance_m)
            or self.endpoint_offset_tolerance_m <= 0.0
        ):
            raise ValueError("Endpoint offset tolerance must be finite and positive.")
        object.__setattr__(
            self,
            "endpoint_offset_tolerance_m",
            float(self.endpoint_offset_tolerance_m),
        )
        if not isinstance(self.robot, RobotProfile):
            raise ValueError("Robot settings must be a RobotProfile.")


@dataclass(frozen=True)
class WallEstimate:
    normal_offset_m: float
    endpoints_enu_m: tuple[Point2, Point2]
    endpoint_status: tuple[str, str]
    longitudinal_extent_m: tuple[float, float]
    observation_count: int
    mean_residual_m: float
    observed_coverage_intervals_m: tuple[tuple[float, float], ...] = ()
    endpoint_provenance: tuple[dict, dict] = ()


@dataclass(frozen=True)
class FieldEstimate:
    origin_wgs84: PointLL
    row_direction_deg: float
    row_spacing_m: float
    wall_offsets_m: tuple[float, ...]
    lane_offsets_m: tuple[float, ...]
    row_anchor_enu_m: Point2
    common_longitudinal_extent_m: tuple[float, float]
    walls: tuple[WallEstimate, ...]
    lane_count: int
    observation_count: int
    robot_pose_count: int
    survey_distance_m: float | None
    mean_line_residual_m: float
    max_line_residual_m: float
    orientation_spread_deg: float
    spacing_residual_m: float
    common_coverage_m: float
    overlap_fraction: float
    confidence: float
    confidence_method: str = "heuristic"
    model_selection_candidates: tuple[dict, ...] = ()
