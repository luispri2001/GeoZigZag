"""Load finite observation profiles and evaluate them using time and wheel odometry."""

from __future__ import annotations

from dataclasses import dataclass, fields, replace
import json
import math
from pathlib import Path
import re
from typing import Mapping

import yaml

from .scenario import RobotPoseConfig, ScenarioConfig, transform_field_pose


_NANOSECONDS = 1_000_000_000
_ODOMETRY_TIMEOUT_NS = 60 * _NANOSECONDS
_STARTUP_SETTLE_NS = 600_000_000
_MOTION_SETTLE_NS = 350_000_000
_POSITION_TOLERANCE_M = 0.008
_YAW_TOLERANCE_RAD = 0.008
_MAX_DRIVE_STEERING_RAD_S = 0.35
_MAX_ACTIONS = 64
_MAX_OBSERVATION_SECONDS = 60
_MAX_MOTION_SECONDS = 180
_MAX_LINEAR_SPEED_MPS = 0.4
_MAX_ANGULAR_SPEED_RAD_S = 0.9
_MAX_DRIVE_DISTANCE_M = 16.0
# The installed Wildboar collision meshes have a maximum XY radius of 0.245 m.
# Round up to 0.25 m, keep 25% of the remaining corridor as margin, and cap
# the lateral envelope at 0.20 m.
_ROBOT_FOOTPRINT_RADIUS_M = 0.25
_MAX_CROSS_TRACK_M = 0.20
_CROSS_TRACK_CLEARANCE_FRACTION = 0.75
# Simulated GNSS measured 1.042-1.044 times the integrated encoder speed on straight runs.
# Use 1.05 for the stock simulated Wildboar to keep a small margin for travel near field edges.
_SIM_ENCODER_TRAVEL_SCALE = 1.05
_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_-]{0,63}")


@dataclass(frozen=True)
class Observe:
    label: str
    duration_s: float


@dataclass(frozen=True)
class RotateTo:
    yaw_deg: float
    speed_rad_s: float
    timeout_s: float


@dataclass(frozen=True)
class DriveDistance:
    distance_m: float
    speed_mps: float
    timeout_s: float


ObservationAction = Observe | RotateTo | DriveDistance


@dataclass(frozen=True)
class ObservationProfile:
    name: str
    initial_pose: RobotPoseConfig
    pose_presets: Mapping[str, RobotPoseConfig]
    actions: tuple[ObservationAction, ...]


def _mapping(data: object, section: str) -> dict:
    if not isinstance(data, dict):
        raise ValueError(f"{section} must be a mapping")
    return data


def _name(value: object, field: str) -> str:
    if not isinstance(value, str) or not _NAME.fullmatch(value):
        raise ValueError(f"{field} must use a short label with letters, digits, _ or -")
    return value


def _bounded(value: object, field: str, minimum: float, maximum: float) -> None:
    if type(value) not in (int, float) or not minimum <= value <= maximum:
        raise ValueError(f"{field} must be a finite number in [{minimum}, {maximum}]")


def _parse_pose(data: object, section: str) -> RobotPoseConfig:
    try:
        return RobotPoseConfig(**_mapping(data, section))
    except (TypeError, OverflowError) as exc:
        raise ValueError(f"Invalid {section}: {exc}") from exc


def _parse_action(data: object, index: int) -> ObservationAction:
    section = f"actions[{index}]"
    action = _mapping(data, section).copy()
    kind = action.pop("type", None)
    if kind == "observe":
        action_class = Observe
    elif kind == "rotate_to":
        action_class = RotateTo
    elif kind == "drive_distance":
        action_class = DriveDistance
    else:
        raise ValueError(f"{section}.type must be observe, rotate_to or drive_distance")

    try:
        parsed = action_class(**action)
    except TypeError as exc:
        raise ValueError(f"Invalid {section} {kind}: {exc}") from exc

    if isinstance(parsed, Observe):
        _name(parsed.label, f"{section}.label")
        _bounded(parsed.duration_s, f"{section}.duration_s", 0.05, _MAX_OBSERVATION_SECONDS)
    elif isinstance(parsed, RotateTo):
        _bounded(parsed.yaw_deg, f"{section}.yaw_deg", -360.0, 360.0)
        _bounded(parsed.speed_rad_s, f"{section}.speed_rad_s", 0.01, _MAX_ANGULAR_SPEED_RAD_S)
    else:
        _bounded(parsed.distance_m, f"{section}.distance_m", 0.01, _MAX_DRIVE_DISTANCE_M)
        _bounded(parsed.speed_mps, f"{section}.speed_mps", 0.01, _MAX_LINEAR_SPEED_MPS)
    if not isinstance(parsed, Observe):
        _bounded(parsed.timeout_s, f"{section}.timeout_s", 0.05, _MAX_MOTION_SECONDS)
    return parsed


def load_observation_profile(path: Path) -> ObservationProfile:
    """Load a field-local initial pose, optional named poses and finite observation stages."""
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid observation profile YAML in {path}: {exc}") from exc
    data = _mapping(document, "Observation profile")
    unknown = data.keys() - {field.name for field in fields(ObservationProfile)}
    if unknown:
        raise ValueError(f"Unknown observation profile settings: {', '.join(map(str, unknown))}")
    stages = data.get("actions")
    if not isinstance(stages, list) or not 1 <= len(stages) <= _MAX_ACTIONS:
        raise ValueError(f"actions must contain between 1 and {_MAX_ACTIONS} stages")
    presets = _mapping(data.get("pose_presets", {}), "pose_presets")
    return ObservationProfile(
        _name(data.get("name"), "name"),
        _parse_pose(data.get("initial_pose"), "initial_pose"),
        {
            _name(label, "pose_presets key"): _parse_pose(pose, f"pose_presets.{label}")
            for label, pose in presets.items()
        },
        tuple(_parse_action(action, index) for index, action in enumerate(stages)),
    )


def profile_actions(profile: ObservationProfile) -> list[ObservationAction]:
    """Get the ordered list of bounded stages from a profile."""
    return list(profile.actions)


def select_initial_pose(
    profile: ObservationProfile | None,
    scenario_pose: RobotPoseConfig,
    preset: str,
    overrides: Mapping[str, float],
) -> RobotPoseConfig:
    """Apply a profile pose or preset, then apply explicit launch overrides."""
    if preset:
        if profile is None or preset not in profile.pose_presets:
            raise ValueError(f"Unknown observation_pose preset: {preset}")
        pose = profile.pose_presets[preset]
    else:
        pose = scenario_pose if profile is None else profile.initial_pose
    return replace(pose, **overrides)


@dataclass(frozen=True)
class OdometryPose:
    x_m: float
    y_m: float
    yaw_rad: float


class HeadingCorrectedOdometry:
    """Integrate encoder forward speed along the relative IMU heading."""

    def __init__(self) -> None:
        self._pose = None
        self._imu_offset = None
        self._last_stamp_ns = None

    def update(
        self,
        encoder_pose: OdometryPose,
        imu_yaw_rad: float,
        forward_speed_mps: float,
        stamp_ns: int,
    ) -> OdometryPose:
        if self._pose is None:
            self._pose = encoder_pose
            self._imu_offset = encoder_pose.yaw_rad - imu_yaw_rad
        elif stamp_ns > self._last_stamp_ns:
            heading = imu_yaw_rad + self._imu_offset
            turn = math.remainder(heading - self._pose.yaw_rad, math.tau)
            travel_heading = self._pose.yaw_rad + turn / 2.0
            elapsed_s = (stamp_ns - self._last_stamp_ns) / _NANOSECONDS
            distance = _SIM_ENCODER_TRAVEL_SCALE * forward_speed_mps * elapsed_s
            self._pose = OdometryPose(
                self._pose.x_m + distance * math.cos(travel_heading),
                self._pose.y_m + distance * math.sin(travel_heading),
                math.remainder(heading, math.tau),
            )
        else:
            return self._pose
        self._last_stamp_ns = stamp_ns
        return self._pose


@dataclass(frozen=True)
class ObservationStep:
    linear_mps: float = 0.0
    angular_rad_s: float = 0.0
    label: str | None = None
    done: bool = False


def _bounded_angular_command(error: float, speed: float) -> float:
    return math.copysign(min(speed, 1.8 * abs(error)), error)


def timestamp_is_fresh(
    stamp_ns: int, now_ns: int, max_age_ns: int, future_tolerance_ns: int,
) -> bool:
    """Accept sensor stamps within bounded ROS-time age and future skew."""
    age_ns = now_ns - stamp_ns
    return -future_tolerance_ns <= age_ns <= max_age_ns


def is_newer_stamp(stamp_ns: int, previous_stamp_ns: int | None) -> bool:
    """Reject duplicate and out-of-order sensor messages."""
    return previous_stamp_ns is None or stamp_ns > previous_stamp_ns


def motion_feedback_is_fresh(
    odometry_stamp_ns: int | None,
    imu_stamp_ns: int | None,
    now_ns: int,
    max_age_ns: int,
    future_tolerance_ns: int,
) -> bool:
    """Require both timestamped motion feedback streams to be current."""
    return (
        odometry_stamp_ns is not None
        and imu_stamp_ns is not None
        and timestamp_is_fresh(
            odometry_stamp_ns, now_ns, max_age_ns, future_tolerance_ns,
        )
        and timestamp_is_fresh(imu_stamp_ns, now_ns, max_age_ns, future_tolerance_ns)
    )


class ObservationController:
    """Execute predefined stages from ROS time and encoder odometry samples."""

    def __init__(
        self,
        profile: ObservationProfile,
        scenario: ScenarioConfig,
        initial_world_yaw_rad: float | None = None,
    ) -> None:
        self._profile = profile
        self._scenario = scenario
        has_drive = any(isinstance(action, DriveDistance) for action in profile.actions)
        available_side_clearance = (
            scenario.rows.spacing_m - scenario.rows.thickness_m
        ) / 2.0 - _ROBOT_FOOTPRINT_RADIUS_M
        if has_drive and available_side_clearance <= 0.0:
            raise ValueError("Row spacing is too narrow for the Wildboar motion profile")
        self._cross_track_limit_m = (
            min(
                _MAX_CROSS_TRACK_M,
                _CROSS_TRACK_CLEARANCE_FRACTION * available_side_clearance,
            )
            if has_drive else 0.0
        )
        if initial_world_yaw_rad is None:
            _, _, initial_world_yaw_rad = transform_field_pose(
                scenario, profile.initial_pose.x_m, profile.initial_pose.y_m,
                math.radians(profile.initial_pose.yaw_deg),
            )
        if not math.isfinite(initial_world_yaw_rad):
            raise ValueError("initial_world_yaw_rad must be finite")
        self._world_yaw = initial_world_yaw_rad
        self._odom_offset = None
        self._last_ns = None
        self._startup_ns = None
        self._ready_ns = None
        self._action_index = 0
        self._action_started_ns = None
        self._drive_start = None
        self._route_x_m = None
        self._route_y_m = None

    def _finish_action(self, now_ns: int, settle_ns: int) -> ObservationStep:
        self._action_index += 1
        self._action_started_ns = None
        self._ready_ns = now_ns + settle_ns
        finished = self._action_index == len(self._profile.actions) and not settle_ns
        return ObservationStep(done=finished)

    def advance(self, now_ns: int, odom: OdometryPose | None) -> ObservationStep:
        """Return the command for this sample and any observation label that just started."""
        if self._last_ns is not None and now_ns < self._last_ns:
            raise ValueError("Simulation time moved backwards during an observation profile")
        self._last_ns = now_ns
        if self._startup_ns is None:
            self._startup_ns = now_ns
        if self._odom_offset is None:
            if odom is None:
                if now_ns - self._startup_ns >= _ODOMETRY_TIMEOUT_NS:
                    raise TimeoutError("Timed out waiting for initial odometry")
                return ObservationStep()
            # Encoder odometry has its own origin. Align yaw to the ENU spawn pose.
            self._odom_offset = odom.yaw_rad - self._world_yaw
            self._route_x_m, self._route_y_m = odom.x_m, odom.y_m
            self._ready_ns = now_ns + _STARTUP_SETTLE_NS
        if now_ns < self._ready_ns:
            return ObservationStep()
        if self._action_index == len(self._profile.actions):
            return ObservationStep(done=True)
        if odom is None:
            raise TimeoutError("Lost fresh odometry during the observation profile")

        action = self._profile.actions[self._action_index]
        first_tick = self._action_started_ns is None
        if first_tick:
            self._action_started_ns = now_ns
            if isinstance(action, RotateTo):
                _, _, self._world_yaw = transform_field_pose(
                    self._scenario, 0.0, 0.0, math.radians(action.yaw_deg),
                )
            elif isinstance(action, DriveDistance):
                # Track against the configured path accumulated from startup,
                # not the measured position where this stage happens to begin.
                self._drive_start = (self._route_x_m, self._route_y_m)
        elapsed_ns = now_ns - self._action_started_ns
        if isinstance(action, Observe):
            if elapsed_ns >= round(action.duration_s * _NANOSECONDS):
                return self._finish_action(now_ns, 0)
            return ObservationStep(label=action.label if first_tick else None)

        if elapsed_ns >= round(action.timeout_s * _NANOSECONDS):
            stage = self._action_index + 1
            raise TimeoutError(f"{type(action).__name__} timed out at stage {stage}")
        odom_heading = self._world_yaw + self._odom_offset
        heading_error = math.remainder(odom_heading - odom.yaw_rad, math.tau)
        if isinstance(action, RotateTo):
            if abs(heading_error) <= _YAW_TOLERANCE_RAD:
                return self._finish_action(now_ns, _MOTION_SETTLE_NS)
            return ObservationStep(angular_rad_s=_bounded_angular_command(
                heading_error, action.speed_rad_s,
            ))

        dx = odom.x_m - self._drive_start[0]
        dy = odom.y_m - self._drive_start[1]
        cos_yaw, sin_yaw = math.cos(odom_heading), math.sin(odom_heading)
        remaining = action.distance_m - (dx * cos_yaw + dy * sin_yaw)
        cross_track = dy * cos_yaw - dx * sin_yaw
        if abs(cross_track) > self._cross_track_limit_m:
            raise ValueError(
                "DriveDistance exceeded the Wildboar cross-track clearance envelope"
            )
        if remaining <= _POSITION_TOLERANCE_M:
            self._route_x_m += action.distance_m * cos_yaw
            self._route_y_m += action.distance_m * sin_yaw
            return self._finish_action(now_ns, _MOTION_SETTLE_NS)
        steering_error = math.remainder(
            heading_error - math.atan2(cross_track, 0.7), math.tau,
        )
        return ObservationStep(
            linear_mps=min(action.speed_mps, 1.5 * remaining) * max(0.0, math.cos(steering_error)),
            angular_rad_s=_bounded_angular_command(steering_error, _MAX_DRIVE_STEERING_RAD_S),
        )


def observation_event(
    label: str, stamp_ns: int, topics: Mapping[str, str], frames: Mapping[str, str],
) -> str:
    """Serialize a labeled ROS-time marker with stream identifiers only."""
    seconds, nanoseconds = divmod(stamp_ns, _NANOSECONDS)
    return json.dumps({
        "label": label,
        "stamp": {"sec": seconds, "nanosec": nanoseconds},
        "topics": dict(topics),
        "frames": dict(frames),
    }, allow_nan=False)
