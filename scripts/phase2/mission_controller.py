#!/usr/bin/env python3
"""Temporary, fail-closed ROS 2 controller for one provisional Gazebo mission.

This program is artifact-local. It will only connect to the configured local
Gazebo ROS domain, validates an immutable provisional route by SHA-256, waits
for a mission-event recorder subscriber, and requires an interactive arm code
before it publishes any nonzero Twist.

It is not a physical-robot controller and does not provide collision sensing.
Before arming it verifies exact ROS topic types and fully qualified endpoint
identities, including the configured rosbag recorder node.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import secrets
import signal
import socket
import sys
import threading
import time
from typing import Any
from urllib.parse import urlsplit

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))
from geozigzag.phase2_execution import runtime_rotation_anchor


ARTIFACT_ROOT = Path(os.environ.get(
    "GEOZIGZAG_ARTIFACT_ROOT",
    "/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-PLAN-EXEC-003",
)).expanduser().resolve()
EXPECTED_DOMAIN = os.environ.get("GEOZIGZAG_EXPECTED_ROS_DOMAIN_ID", "220")
EXPECTED_LOCAL_ONLY = os.environ.get("GEOZIGZAG_EXPECTED_ROS_LOCALHOST_ONLY", "1")
EXPECTED_MASTER = os.environ.get("GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI", "http://127.0.0.1:11565")
CMD_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_CMD_VEL", "/wildboar_sim/cmd_vel")
ODOM_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_ODOM", "/wildboar_sim/odom")
CLOCK_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_CLOCK", "/clock")
EVENT_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_MISSION_EVENTS", "/wildboar_sim/mission/events")
DEFAULT_RECORDER_FQN = os.environ.get("GEOZIGZAG_RECORDER_FQN", "/nom_exec_bag_recorder")
DIFFERENTIAL_DRIVE_FQN = os.environ.get(
    "GEOZIGZAG_DIFFERENTIAL_DRIVE_FQN", "/wildboar_sim/differential_drive"
)
ODOM_FRAME = "odom"
BASE_FRAME = "base_link"
MAX_LINEAR_SPEED_MPS = 0.20
MAX_ANGULAR_SPEED_RAD_S = 0.35
MAX_HEADLAND_ROTATION_DRIFT_BOUND_M = 0.060
STOP_LINEAR_SPEED_MPS = 0.02
STOP_ANGULAR_SPEED_RAD_S = 0.05
ZERO_PUBLISH_MIN_WALL_S = 1.0
SETTLE_VERIFY_SIM_S = 2.0


class ControllerError(RuntimeError):
    """Raised on any failed mission or runtime safety condition."""


@dataclass(frozen=True)
class Waypoint:
    sequence: int
    x_m: float
    y_m: float
    yaw_rad: float
    action: str
    phase: str


@dataclass(frozen=True)
class EntryPose:
    x_m: float
    y_m: float
    yaw_rad: float
    position_tolerance_m: float
    yaw_tolerance_rad: float


@dataclass(frozen=True)
class Limits:
    hard_cross_track_bound_m: float
    position_tolerance_m: float
    heading_tolerance_rad: float
    lookahead_m: float
    max_linear_speed_mps: float
    max_angular_speed_rad_s: float
    heading_gain: float
    waypoint_sim_timeout_s: float
    waypoint_wall_timeout_s: float
    path_sim_deadline_s: float
    path_wall_deadline_s: float
    stall_wall_timeout_s: float
    progress_epsilon_m: float
    odom_max_age_s: float
    clock_stale_wall_s: float
    preflight_wall_timeout_s: float
    stop_wall_timeout_s: float
    headland_rotation_drift_bound_m: float = 0.030


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ControllerError(message)


def finite_number(value: object, label: str) -> float:
    require(type(value) in (int, float), f"{label} must be a JSON number")
    result = float(value)
    require(math.isfinite(result), f"{label} must be finite")
    return result


def positive(value: float, label: str) -> float:
    require(math.isfinite(value) and value > 0.0, f"{label} must be finite and positive")
    return value


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def distance_xy(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def resolve_artifact_path(raw: str, *, must_exist: bool) -> Path:
    candidate = Path(raw).expanduser()
    if must_exist:
        candidate = candidate.resolve(strict=True)
    else:
        candidate = candidate.resolve(strict=False)
    require(candidate.is_relative_to(ARTIFACT_ROOT), f"path must remain under {ARTIFACT_ROOT}")
    return candidate


def validate_environment() -> None:
    expected = {
        "ROS_DOMAIN_ID": EXPECTED_DOMAIN,
        "ROS_LOCALHOST_ONLY": EXPECTED_LOCAL_ONLY,
        "GAZEBO_MASTER_URI": EXPECTED_MASTER,
    }
    mismatches = [f"{key}={os.environ.get(key)!r} (expected {value!r})"
                  for key, value in expected.items() if os.environ.get(key) != value]
    require(not mismatches, "simulation environment mismatch: " + "; ".join(mismatches))
    master = urlsplit(os.environ["GAZEBO_MASTER_URI"])
    require(master.scheme == "http" and master.hostname == "127.0.0.1" and master.port is not None,
            "Gazebo master must use a configured loopback address and explicit port")


def validate_master_reachable() -> None:
    """Check the configured local Gazebo master before creating a ROS node."""
    try:
        master = urlsplit(EXPECTED_MASTER)
        with socket.create_connection(("127.0.0.1", master.port), timeout=1.0):
            return
    except OSError as error:
        raise ControllerError(f"configured Gazebo master is not reachable on loopback: {error}") from error


def load_route(path_arg: str, expected_sha256: str, position_tolerance_hint: float | None) -> tuple[dict[str, Any], list[Waypoint], EntryPose, str, float]:
    require(len(expected_sha256) == 64 and all(ch in "0123456789abcdef" for ch in expected_sha256),
            "--expected-sha256 must be 64 lowercase hexadecimal characters")
    path = resolve_artifact_path(path_arg, must_exist=True)
    require(path.is_file(), "route path must name a regular file")
    raw_route = path.read_bytes()
    actual_sha256 = hashlib.sha256(raw_route).hexdigest()
    require(actual_sha256 == expected_sha256, f"route SHA-256 mismatch (actual {actual_sha256})")
    try:
        route = json.loads(raw_route.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ControllerError(f"route is not valid UTF-8 JSON: {error}") from error

    require(isinstance(route, dict), "route root must be a JSON object")
    require(route.get("status") == "provisional_simulation_only",
            "route status must be provisional_simulation_only")
    require(route.get("frame_id") == ODOM_FRAME, "route frame_id must be odom")
    units = route.get("units")
    if units is not None:
        require(isinstance(units, dict) and units.get("position") == "m" and units.get("yaw") == "rad",
                "route units must be metres and radians")
    if "latitude" in route or "longitude" in route:
        raise ControllerError("route must use local Odom XY; geographic coordinates are forbidden")
    if "row_count" in route:
        require(type(route["row_count"]) is int and route["row_count"] >= 1,
                "route row_count must be an integer >= 1")

    gate = route.get("entry_gate")
    require(isinstance(gate, dict), "route entry_gate object is required")
    require(gate.get("open_headland_verified") is True,
            "route entry gate must carry open_headland_verified=true")
    reference = gate.get("reference_pose_odom")
    require(isinstance(reference, dict), "entry_gate.reference_pose_odom is required")
    entry_position_tolerance = positive(
        finite_number(gate.get("position_tolerance_m"), "entry_gate.position_tolerance_m"),
        "entry_gate.position_tolerance_m",
    )
    entry_yaw_tolerance = positive(
        finite_number(gate.get("yaw_tolerance_rad"), "entry_gate.yaw_tolerance_rad"),
        "entry_gate.yaw_tolerance_rad",
    )
    if position_tolerance_hint is not None:
        require(abs(position_tolerance_hint - entry_position_tolerance) <= 1e-9,
                "CLI entry-position tolerance must equal the frozen mission entry gate")
    entry = EntryPose(
        finite_number(reference.get("x_m"), "entry_gate.reference_pose_odom.x_m"),
        finite_number(reference.get("y_m"), "entry_gate.reference_pose_odom.y_m"),
        finite_number(reference.get("yaw_rad"), "entry_gate.reference_pose_odom.yaw_rad"),
        entry_position_tolerance,
        entry_yaw_tolerance,
    )

    connection = gate.get("entry_connection")
    if connection is not None:
        require(isinstance(connection, dict), "entry_gate.entry_connection must be an object")
        require(connection.get("accepted") is True,
                "entry_gate.entry_connection must be accepted before execution")
        require(connection.get("frame_id") == ODOM_FRAME,
                "entry_gate.entry_connection must be expressed in the odom frame")
        require(connection.get("same_frame") is True,
                "entry_gate.entry_connection must declare a shared frame")
        require(connection.get("origin_identity_verified") is True,
                "entry_gate.entry_connection must verify a shared Odom origin")
        connection_distance = finite_number(
            connection.get("connection_distance_m"), "entry_gate.entry_connection.connection_distance_m"
        )
        require(connection_distance <= entry_position_tolerance + 1e-9,
                "entry_gate.entry_connection exceeds the frozen entry position tolerance")
        require(connection_distance <= finite_number(
            connection.get("hard_cross_track_bound_m"),
            "entry_gate.entry_connection.hard_cross_track_bound_m",
        ) + 1e-9, "entry_gate.entry_connection exceeds the hard cross-track bound")
        connection_clearance = finite_number(
            connection.get("connection_wall_clearance_m"),
            "entry_gate.entry_connection.connection_wall_clearance_m",
        )
        require(connection_clearance + 1e-6 >= finite_number(
            connection.get("clearance_required_m"),
            "entry_gate.entry_connection.clearance_required_m",
        ), "entry_gate.entry_connection violates the configured crop-wall clearance")
        execution_pose = connection.get("execution_pose_odom")
        require(isinstance(execution_pose, dict),
                "entry_gate.entry_connection.execution_pose_odom is required")
        require(distance_xy(
            (finite_number(execution_pose.get("x_m"), "entry_gate.entry_connection.execution_pose_odom.x_m"),
             finite_number(execution_pose.get("y_m"), "entry_gate.entry_connection.execution_pose_odom.y_m")),
            (entry.x_m, entry.y_m),
        ) <= 1e-9, "entry_gate.entry_connection execution pose must match the entry reference pose")

    limits = route.get("execution_limits", {})
    require(isinstance(limits, dict), "execution_limits must be an object when present")
    route_position_tolerance = limits.get("position_tolerance_m")
    if route_position_tolerance is not None:
        route_position_tolerance = positive(finite_number(route_position_tolerance, "execution_limits.position_tolerance_m"),
                                            "execution_limits.position_tolerance_m")
    route_length_m = route.get("route_length_m")
    if route_length_m is not None:
        route_length_m = positive(finite_number(route_length_m, "route_length_m"), "route_length_m")
    else:
        route_length_m = 0.0

    raw_waypoints = route.get("waypoints")
    require(isinstance(raw_waypoints, list) and len(raw_waypoints) >= 2,
            "route needs an ordered waypoints list with at least two entries")
    waypoints: list[Waypoint] = []
    expected_sequences: list[int] = []
    for index, raw in enumerate(raw_waypoints):
        require(isinstance(raw, dict), f"waypoints[{index}] must be an object")
        require(not ("latitude" in raw or "longitude" in raw),
                f"waypoints[{index}] must contain local XY rather than latitude/longitude")
        sequence = raw.get("sequence")
        require(type(sequence) is int, f"waypoints[{index}].sequence must be an integer")
        expected_sequences.append(sequence)
        action, phase = raw.get("action"), raw.get("phase")
        require(action in {"drive", "rotate"}, f"waypoints[{index}].action must be drive or rotate")
        require(isinstance(phase, str) and phase.strip(),
                f"waypoints[{index}].phase must be a non-empty string")
        waypoints.append(Waypoint(
            sequence=sequence,
            x_m=finite_number(raw.get("x_m"), f"waypoints[{index}].x_m"),
            y_m=finite_number(raw.get("y_m"), f"waypoints[{index}].y_m"),
            yaw_rad=finite_number(raw.get("yaw_rad"), f"waypoints[{index}].yaw_rad"),
            action=action,
            phase=phase,
        ))
    first_sequence = expected_sequences[0]
    require(first_sequence in (0, 1), "waypoint sequence must start at zero or one")
    require(expected_sequences == list(range(first_sequence, first_sequence + len(waypoints))),
            "waypoint sequence values must be strictly ordered and contiguous")
    require(any(point.phase.casefold().startswith("row") for point in waypoints),
            "route has no row-phase waypoints")

    previous_xy = (entry.x_m, entry.y_m)
    geometry_tolerance = route_position_tolerance or entry.position_tolerance_m
    for index, point in enumerate(waypoints):
        point_xy = (point.x_m, point.y_m)
        leg_length = distance_xy(previous_xy, point_xy)
        # The first leg is the validated entry connection from the live execution pose
        # to the frozen route, so it is bounded by the entry tolerance rather than the
        # arrival tolerance used for every subsequent leg.
        leg_tolerance = entry.position_tolerance_m if index == 0 else geometry_tolerance
        if point.action == "rotate":
            require(leg_length <= leg_tolerance,
                    f"rotate waypoint {point.sequence} is not in-place")
        else:
            require(leg_length > leg_tolerance,
                    f"drive waypoint {point.sequence} has no measurable translation")
        previous_xy = point_xy

    declared_length = sum(
        distance_xy((a.x_m, a.y_m), (b.x_m, b.y_m))
        for a, b in zip([Waypoint(-1, entry.x_m, entry.y_m, entry.yaw_rad, "drive", "headland")] + waypoints[:-1], waypoints)
    )
    if route_length_m:
        require(abs(route_length_m - declared_length) <= max(0.05, 0.01 * declared_length),
                "route_length_m does not match the ordered waypoint polyline")
    else:
        route_length_m = declared_length
    return route, waypoints, entry, actual_sha256, route_length_m


def resolve_limits(args: argparse.Namespace, route: dict[str, Any], entry: EntryPose) -> Limits:
    declared = route.get("execution_limits", {})
    if not isinstance(declared, dict):
        declared = {}

    def value(cli_name: str, route_name: str, *, required: bool = True, default: float | None = None) -> float:
        cli = getattr(args, cli_name)
        result = cli if cli is not None else declared.get(route_name)
        if result is None:
            result = default
        if result is None and required:
            raise ControllerError(f"supply --{cli_name.replace('_', '-')} or execution_limits.{route_name}")
        if result is None:
            return 0.0
        return finite_number(result, route_name)

    hard_cross = positive(value("hard_cross_track_bound_m", "hard_cross_track_bound_m"), "hard cross-track bound")
    position_tol = positive(value("position_tolerance_m", "position_tolerance_m"), "position tolerance")
    heading_tol = positive(value("heading_tolerance_rad", "heading_tolerance_rad"), "heading tolerance")
    lookahead = positive(value("lookahead_m", "lookahead_m"), "lookahead distance")
    max_linear = positive(value("max_linear_speed_mps", "max_linear_speed_mps", default=0.15), "linear speed")
    max_angular = positive(value("max_angular_speed_rad_s", "max_angular_speed_rad_s", default=0.25), "angular speed")
    heading_gain = positive(value("heading_gain", "heading_gain", default=1.5), "heading gain")
    waypoint_sim = positive(value("waypoint_sim_timeout_s", "waypoint_sim_timeout_s"), "waypoint simulation timeout")
    waypoint_wall = positive(value("waypoint_wall_timeout_s", "waypoint_wall_timeout_s"), "waypoint wall timeout")
    path_sim = positive(value("path_sim_deadline_s", "path_sim_deadline_s"), "path simulation deadline")
    path_wall = positive(value("path_wall_deadline_s", "path_wall_deadline_s"), "path wall deadline")
    stall_wall = positive(value("stall_wall_timeout_s", "stall_wall_timeout_s"), "stall wall timeout")
    progress_epsilon = positive(value("progress_epsilon_m", "progress_epsilon_m", default=0.03), "progress epsilon")
    odom_age = positive(value("odom_max_age_s", "odom_max_age_s", default=0.25), "odometry maximum age")
    clock_stale = positive(value("clock_stale_wall_s", "clock_stale_wall_s", default=0.75), "clock staleness timeout")
    preflight = positive(value("preflight_wall_timeout_s", "preflight_wall_timeout_s", default=15.0), "preflight timeout")
    stop_timeout = positive(value("stop_wall_timeout_s", "stop_wall_timeout_s", default=12.0), "stop verification timeout")
    require(max_linear <= MAX_LINEAR_SPEED_MPS,
            f"linear speed must be <= {MAX_LINEAR_SPEED_MPS:.2f} m/s")
    require(max_angular <= MAX_ANGULAR_SPEED_RAD_S,
            f"angular speed must be <= {MAX_ANGULAR_SPEED_RAD_S:.2f} rad/s")
    require(position_tol <= hard_cross,
            "position_tolerance_m must not exceed the hard cross-track bound")
    require(heading_tol < math.pi, "heading tolerance must be less than pi radians")
    require(entry.position_tolerance_m <= hard_cross,
            "entry gate position tolerance must not exceed the hard cross-track bound")
    raw_headland_rot = declared.get("headland_rotation_drift_bound_m")
    if raw_headland_rot is None:
        headland_rot_bound = hard_cross
    else:
        headland_rot_bound = positive(
            finite_number(raw_headland_rot, "execution_limits.headland_rotation_drift_bound_m"),
            "headland rotation drift bound",
        )
        require(headland_rot_bound >= hard_cross - 1e-9,
                "headland_rotation_drift_bound_m must be >= hard_cross_track_bound_m")
        require(headland_rot_bound <= MAX_HEADLAND_ROTATION_DRIFT_BOUND_M + 1e-9,
                f"headland_rotation_drift_bound_m must be <= {MAX_HEADLAND_ROTATION_DRIFT_BOUND_M:.3f} m")
        if headland_rot_bound > hard_cross + 1e-9:
            cert = route.get("headland_rotation_certification")
            require(isinstance(cert, dict) and cert.get("certified") is True,
                    "elevated headland_rotation_drift_bound_m requires reconstructed-geometry certification")
            require(cert.get("ground_truth_used") is False,
                    "headland_rotation_certification must never use operational ground truth")
            require(cert.get("source") == "reconstructed_walls_and_measured_boundary",
                    "headland_rotation_certification must cite reconstructed walls and measured boundary")
            seqs = cert.get("certified_rotate_sequences")
            require(isinstance(seqs, list) and len(seqs) > 0 and all(type(s) is int for s in seqs),
                    "headland_rotation_certification must declare integer certified_rotate_sequences")
    return Limits(
        hard_cross, position_tol, heading_tol, lookahead, max_linear, max_angular,
        heading_gain, waypoint_sim, waypoint_wall, path_sim, path_wall,
        stall_wall, progress_epsilon, odom_age, clock_stale, preflight, stop_timeout,
        headland_rot_bound,
    )


def pose_yaw(orientation: Any) -> float:
    qx, qy, qz, qw = map(float, (orientation.x, orientation.y, orientation.z, orientation.w))
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    require(math.isfinite(norm) and norm > 1e-9, "odometry quaternion is invalid")
    qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
    return math.atan2(2.0 * (qw*qz + qx*qy), 1.0 - 2.0 * (qy*qy + qz*qz))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def segment_projection(pose_xy: tuple[float, float], start_xy: tuple[float, float], target_xy: tuple[float, float]) -> tuple[float, float, float]:
    dx, dy = target_xy[0] - start_xy[0], target_xy[1] - start_xy[1]
    length = math.hypot(dx, dy)
    require(length > 1e-9, "drive segment has zero length")
    ux, uy = dx / length, dy / length
    rx, ry = pose_xy[0] - start_xy[0], pose_xy[1] - start_xy[1]
    along = rx * ux + ry * uy
    clamped_along = clamp(along, 0.0, length)
    closest = (start_xy[0] + clamped_along * ux, start_xy[1] + clamped_along * uy)
    cross_track = distance_xy(pose_xy, closest)
    progress = clamp(along / length, 0.0, 1.0)
    return length, cross_track, progress


def validate_live_data_freshness(
    now_wall_s: float, clock_receive_wall_s: float | None,
    clock_advance_wall_s: float | None, odom_receive_wall_s: float | None,
    max_clock_stale_wall_s: float, max_odom_stale_wall_s: float,
) -> None:
    """Validate arrival freshness without comparing asynchronously sampled ROS clocks."""
    positive(max_clock_stale_wall_s, "clock maximum receive age")
    positive(max_odom_stale_wall_s, "odometry maximum receive age")
    require(clock_receive_wall_s is not None, "no /clock sample received")
    require(clock_advance_wall_s is not None, "no advancing /clock sample received")
    require(odom_receive_wall_s is not None, "no odometry receive sample received")
    require(now_wall_s - clock_receive_wall_s <= max_clock_stale_wall_s,
            "/clock receive stream is stale")
    require(now_wall_s - clock_advance_wall_s <= max_clock_stale_wall_s,
            "/clock stopped advancing or is stale")
    require(now_wall_s - odom_receive_wall_s <= max_odom_stale_wall_s,
            "odometry receive stream is stale")


class MissionController(Node):
    def __init__(self, route: dict[str, Any], waypoints: list[Waypoint], entry: EntryPose,
                 route_sha256: str, route_length_m: float, limits: Limits,
                 events_path: Path, args: argparse.Namespace) -> None:
        super().__init__("phase2_provisional_mission_controller")
        self.route = route
        self.waypoints = waypoints
        self.entry = entry
        self.route_sha256 = route_sha256
        self.route_length_m = route_length_m
        self.limits = limits
        self.args = args
        cert = route.get("headland_rotation_certification")
        if (
            isinstance(cert, dict)
            and cert.get("certified") is True
            and cert.get("ground_truth_used") is False
            and isinstance(cert.get("certified_rotate_sequences"), list)
        ):
            self.certified_headland_rotate_sequences = frozenset(
                int(s) for s in cert["certified_rotate_sequences"]
            )
        else:
            self.certified_headland_rotate_sequences = frozenset()
        self.cmd_pub = self.create_publisher(Twist, CMD_TOPIC, 10)
        self.event_pub = self.create_publisher(String, EVENT_TOPIC, 10)
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, sensor_qos)
        self.create_subscription(Clock, CLOCK_TOPIC, self._on_clock, sensor_qos)
        self.event_file = events_path.open("x", encoding="utf-8", buffering=1)
        self.pose: dict[str, float] | None = None
        self.odom_stamp_ns: int | None = None
        self.odom_receive_wall: float | None = None
        self.clock_stamp_ns: int | None = None
        self.clock_receive_wall: float | None = None
        self.clock_advance_wall: float | None = None
        self.last_graph_check_wall = 0.0
        self.failure_reason: str | None = None
        self.last_twist = (math.inf, math.inf, math.inf)
        self.twist_samples: deque[tuple[int, float, float, float]] = deque(maxlen=2000)
        self.active_waypoint: Waypoint | None = None
        self.runtime_rotation_anchors: dict[int, dict[str, Any]] = {}
        self.input_lines: queue.Queue[str] = queue.Queue()
        self.arm_code = secrets.token_hex(4)
        self._stop_requested = threading.Event()
        self._start_stdin_reader()
        self.route_start_wall: float | None = None
        self.route_start_sim_ns: int | None = None
        self._last_progress_wall = time.monotonic()
        self._max_progress = 0.0

    def _start_stdin_reader(self) -> None:
        if not sys.stdin.isatty():
            raise ControllerError("interactive TTY required for explicit ARM handshake")

        def read_lines() -> None:
            while True:
                try:
                    line = sys.stdin.readline()
                    self.input_lines.put(line)
                except Exception:
                    return
                if line == "":
                    return

        threading.Thread(target=read_lines, name="mission-arm-input", daemon=True).start()

    def _on_clock(self, msg: Clock) -> None:
        stamp_ns = int(msg.clock.sec) * 1_000_000_000 + int(msg.clock.nanosec)
        now = time.monotonic()
        if self.clock_stamp_ns is not None and stamp_ns < self.clock_stamp_ns:
            self.failure_reason = f"/clock regressed from {self.clock_stamp_ns} to {stamp_ns} ns"
            return
        if self.clock_stamp_ns is None or stamp_ns > self.clock_stamp_ns:
            self.clock_advance_wall = now
        self.clock_stamp_ns = stamp_ns
        self.clock_receive_wall = now

    def _on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if self.odom_stamp_ns is not None and stamp_ns < self.odom_stamp_ns:
            self.failure_reason = f"odometry header regressed from {self.odom_stamp_ns} to {stamp_ns} ns"
            return
        if msg.header.frame_id != ODOM_FRAME or msg.child_frame_id != BASE_FRAME:
            self.failure_reason = (f"unexpected odometry frames header={msg.header.frame_id!r}, "
                                   f"child={msg.child_frame_id!r}")
            return
        try:
            p = msg.pose.pose.position
            yaw = pose_yaw(msg.pose.pose.orientation)
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            wz = float(msg.twist.twist.angular.z)
            values = (float(p.x), float(p.y), yaw, vx, vy, wz)
            require(all(math.isfinite(value) for value in values), "odometry contains non-finite pose/twist")
        except (ControllerError, ValueError, OverflowError) as error:
            self.failure_reason = f"invalid odometry: {error}"
            return
        self.pose = {"x_m": values[0], "y_m": values[1], "yaw_rad": values[2]}
        self.last_twist = (values[3], values[4], values[5])
        new_odom_sample = self.odom_stamp_ns is None or stamp_ns > self.odom_stamp_ns
        self.odom_stamp_ns = stamp_ns
        self.odom_receive_wall = now
        if new_odom_sample:
            self.twist_samples.append((stamp_ns, values[3], values[4], values[5]))

    @staticmethod
    def _endpoint_fqn(node_name: str, node_namespace: str) -> str:
        namespace = str(node_namespace).rstrip("/")
        return f"{namespace}/{node_name}" if namespace else f"/{node_name}"

    def _endpoint_summary(self, topic: str, method: str) -> list[dict[str, str]]:
        infos = getattr(self, method)(topic)
        return [
            {
                "fqn": self._endpoint_fqn(info.node_name, info.node_namespace),
                "topic_type": str(info.topic_type),
            }
            for info in infos
        ]

    @staticmethod
    def _require_single_endpoint(
        endpoints: list[dict[str, str]], *, label: str, expected_fqn: str, expected_type: str
    ) -> None:
        require(len(endpoints) == 1, f"unexpected {label} endpoint count/content: {endpoints}")
        require(endpoints[0]["fqn"] == expected_fqn,
                f"unexpected {label} node identity: {endpoints}; expected {expected_fqn}")
        require(endpoints[0]["topic_type"] == expected_type,
                f"unexpected {label} type: {endpoints}; expected {expected_type}")

    @staticmethod
    def _require_endpoint_set(
        endpoints: list[dict[str, str]], *, label: str,
        expected: set[tuple[str, str]],
    ) -> None:
        actual = {(endpoint["fqn"], endpoint["topic_type"]) for endpoint in endpoints}
        require(len(actual) == len(endpoints), f"duplicate {label} endpoint identity: {endpoints}")
        require(actual == expected,
                f"unexpected {label} endpoint set: {endpoints}; expected {sorted(expected)}")

    @classmethod
    def _require_cmd_subscribers(
        cls, endpoints: list[dict[str, str]], *, differential_drive_fqn: str,
        recorder_fqn: str, require_recorder: bool,
    ) -> None:
        twist_type = "geometry_msgs/msg/Twist"
        expected = {(differential_drive_fqn, twist_type)}
        recorder_endpoint = (recorder_fqn, twist_type)
        actual = {(endpoint["fqn"], endpoint["topic_type"]) for endpoint in endpoints}
        if require_recorder or recorder_endpoint in actual:
            expected.add(recorder_endpoint)
        cls._require_endpoint_set(
            endpoints, label=f"{CMD_TOPIC} subscriber", expected=expected
        )

    def _check_graph(self, *, require_event_recorder: bool) -> None:
        differential_drive_fqn = DIFFERENTIAL_DRIVE_FQN
        controller_fqn = self.get_fully_qualified_name()
        recorder_fqn = str(self.args.expected_recorder_fqn)
        require(recorder_fqn.startswith("/") and len(recorder_fqn) > 1 and not recorder_fqn.endswith("/"),
                "--expected-recorder-fqn must be an absolute ROS node name")

        publishers = self._endpoint_summary(CMD_TOPIC, "get_publishers_info_by_topic")
        self._require_single_endpoint(
            publishers, label=f"{CMD_TOPIC} publisher", expected_fqn=controller_fqn,
            expected_type="geometry_msgs/msg/Twist",
        )
        subscribers = self._endpoint_summary(CMD_TOPIC, "get_subscriptions_info_by_topic")
        self._require_cmd_subscribers(
            subscribers, differential_drive_fqn=differential_drive_fqn,
            recorder_fqn=recorder_fqn, require_recorder=require_event_recorder,
        )
        odom_publishers = self._endpoint_summary(ODOM_TOPIC, "get_publishers_info_by_topic")
        self._require_single_endpoint(
            odom_publishers, label=f"{ODOM_TOPIC} publisher", expected_fqn=differential_drive_fqn,
            expected_type="nav_msgs/msg/Odometry",
        )
        event_publishers = self._endpoint_summary(EVENT_TOPIC, "get_publishers_info_by_topic")
        self._require_single_endpoint(
            event_publishers, label=f"{EVENT_TOPIC} publisher", expected_fqn=controller_fqn,
            expected_type="std_msgs/msg/String",
        )
        if require_event_recorder:
            event_subscribers = self._endpoint_summary(EVENT_TOPIC, "get_subscriptions_info_by_topic")
            self._require_single_endpoint(
                event_subscribers, label=f"{EVENT_TOPIC} recorder subscriber",
                expected_fqn=recorder_fqn, expected_type="std_msgs/msg/String",
            )

    def _check_fresh_data(self) -> None:
        now = time.monotonic()
        require(self.clock_stamp_ns is not None, "no /clock sample received")
        require(self.pose is not None and self.odom_stamp_ns is not None,
                "no valid odometry sample received")
        validate_live_data_freshness(
            now, self.clock_receive_wall, self.clock_advance_wall,
            self.odom_receive_wall, self.limits.clock_stale_wall_s,
            self.limits.odom_max_age_s,
        )

    def _maybe_check_runtime(self, *, require_event_recorder: bool = True) -> None:
        self._check_fresh_data()
        now = time.monotonic()
        if now - self.last_graph_check_wall >= 0.5:
            self._check_graph(require_event_recorder=require_event_recorder)
            self.last_graph_check_wall = now

    def _publish_twist(self, linear: float, angular: float) -> None:
        require(math.isfinite(linear) and math.isfinite(angular), "refusing non-finite command")
        require(abs(linear) <= self.limits.max_linear_speed_mps + 1e-9,
                "command exceeds configured linear-speed cap")
        require(abs(angular) <= self.limits.max_angular_speed_rad_s + 1e-9,
                "command exceeds configured angular-speed cap")
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def _zero(self) -> None:
        if self.cmd_pub is not None and rclpy.ok():
            try:
                msg = Twist()
                self.cmd_pub.publish(msg)
            except Exception as error:  # emergency best effort
                self.get_logger().error(f"zero Twist publish failed: {error}")

    def _event(self, event: str, *, waypoint: Waypoint | None = None, **extra: Any) -> dict[str, Any]:
        event_waypoint = waypoint or self.active_waypoint or self.waypoints[0]
        payload: dict[str, Any] = {
            "event": event,
            "sim_stamp_ns": int(self.clock_stamp_ns) if self.clock_stamp_ns is not None else None,
            "mission_sha256": self.route_sha256,
            "waypoint_sequence": event_waypoint.sequence,
            "actual_pose": dict(self.pose) if self.pose is not None else None,
            "phase": event_waypoint.phase,
            "action": event_waypoint.action,
        }
        if waypoint is not None:
            payload["target_pose"] = {"x_m": waypoint.x_m, "y_m": waypoint.y_m, "yaw_rad": waypoint.yaw_rad}
        elif self.active_waypoint is not None:
            payload["target_pose"] = {
                "x_m": event_waypoint.x_m,
                "y_m": event_waypoint.y_m,
                "yaw_rad": event_waypoint.yaw_rad,
            }
        payload.update(extra)
        encoded = json.dumps(payload, allow_nan=False, separators=(",", ":"))
        self.event_file.write(encoded + "\n")
        self.event_file.flush()
        message = String()
        message.data = encoded
        self.event_pub.publish(message)
        return payload

    def _spin(self, timeout_s: float = 0.02) -> None:
        if self.failure_reason:
            raise ControllerError(self.failure_reason)
        rclpy.spin_once(self, timeout_sec=timeout_s)
        if self.failure_reason:
            raise ControllerError(self.failure_reason)

    def _wait_for_ready(self) -> None:
        deadline = time.monotonic() + self.limits.preflight_wall_timeout_s
        print("Waiting for advancing /clock, fresh Odom, and isolated Gazebo graph.", flush=True)
        while time.monotonic() < deadline:
            if self._stop_requested.is_set():
                raise ControllerError("termination signal received during preflight")
            self._spin(0.05)
            try:
                self._check_fresh_data()
                self._check_graph(require_event_recorder=False)
                self._event("controller_ready", status="disarmed", route_length_m=self.route_length_m)
                return
            except ControllerError:
                continue
        raise ControllerError("preflight endpoints/data did not become ready before timeout")

    def _wait_for_arm(self) -> None:
        print("\nCONTROLLER DISARMED. Start ros2 bag record now and verify it is recording.", flush=True)
        print(f"Recorder must subscribe to {EVENT_TOPIC}; then type: ARM {self.arm_code}", flush=True)
        arm_deadline = time.monotonic() + self.args.arm_wall_timeout_s
        while time.monotonic() < arm_deadline:
            if self._stop_requested.is_set():
                raise ControllerError("termination signal received before ARM handshake")
            self._spin(0.05)
            self._check_fresh_data()
            now = time.monotonic()
            if now - self.last_graph_check_wall >= 0.5:
                self._check_graph(require_event_recorder=False)
                self.last_graph_check_wall = now
            self._zero()
            try:
                line = self.input_lines.get_nowait()
            except queue.Empty:
                continue
            if line == "":
                raise ControllerError("stdin closed before ARM handshake")
            command = line.strip()
            if command == f"ARM {self.arm_code}":
                self._check_graph(require_event_recorder=True)
                self._check_fresh_data()
                self._check_entry_pose()
                return
            if command.upper() == "ABORT":
                raise ControllerError("operator aborted while controller was disarmed")
            print("Ignoring invalid handshake. Type the exact ARM code or ABORT.", flush=True)
        raise ControllerError("ARM handshake timed out; no nonzero command was sent")

    def _check_entry_pose(self) -> None:
        self._check_fresh_data()
        assert self.pose is not None
        error = distance_xy((self.pose["x_m"], self.pose["y_m"]), (self.entry.x_m, self.entry.y_m))
        yaw_error = abs(wrap_angle(self.pose["yaw_rad"] - self.entry.yaw_rad))
        require(error <= self.entry.position_tolerance_m,
                f"live start pose misses entry reference by {error:.3f} m")
        require(yaw_error <= self.entry.yaw_tolerance_rad,
                f"live start yaw misses entry reference by {yaw_error:.3f} rad")
        require(error <= self.limits.hard_cross_track_bound_m,
                "live start offset exceeds the frozen hard cross-track bound")

    def wait_for_arm(self) -> None:
        self._wait_for_ready()
        self._wait_for_arm()

    def run_mission(self) -> None:
        self._check_graph(require_event_recorder=True)
        self._check_entry_pose()
        self.route_start_wall = time.monotonic()
        self.route_start_sim_ns = int(self.clock_stamp_ns)
        first = self.waypoints[0]
        self.active_waypoint = first
        self._event("mission_start", waypoint=first, route_length_m=self.route_length_m,
                    entry_connection=self.route.get("entry_gate", {}).get("entry_connection"),
                    controller_limits={
                        "hard_cross_track_bound_m": self.limits.hard_cross_track_bound_m,
                        "headland_rotation_drift_bound_m": self.limits.headland_rotation_drift_bound_m,
                        "certified_headland_rotate_sequences": sorted(self.certified_headland_rotate_sequences),
                        "max_linear_speed_mps": self.limits.max_linear_speed_mps,
                        "max_angular_speed_rad_s": self.limits.max_angular_speed_rad_s,
                    })
        previous_xy = (self.entry.x_m, self.entry.y_m)
        for idx, waypoint in enumerate(self.waypoints):
            next_action = self.waypoints[idx + 1].action if idx + 1 < len(self.waypoints) else None
            self.active_waypoint = waypoint
            self._execute_waypoint(waypoint, previous_xy, next_action=next_action)
            self._zero()
            self._event("waypoint_reached", waypoint=waypoint,
                        cross_track_error_m=self._current_cross_track(waypoint, previous_xy),
                        position_error_m=distance_xy((self.pose["x_m"], self.pose["y_m"]),
                                                      (waypoint.x_m, waypoint.y_m)),
                        runtime_rotation_anchor=self.runtime_rotation_anchors.get(waypoint.sequence))
            previous_xy = (waypoint.x_m, waypoint.y_m)
        stop_ok, stop_report = self._verify_settled_stop("mission route completed")
        require(stop_ok, "all waypoints were reached but final settled-stop verification failed")
        final = self.waypoints[-1]
        self._event("mission_complete", waypoint=final, settled_stop_verified=True,
                    stop_verification=stop_report, completed_waypoint_count=len(self.waypoints))

    def _execute_waypoint(
        self,
        waypoint: Waypoint,
        start_xy: tuple[float, float],
        *,
        next_action: str | None = None,
    ) -> None:
        self._check_fresh_data()
        require(self.pose is not None and self.clock_stamp_ns is not None, "no pose/clock at waypoint start")
        rotation_target_xy = (waypoint.x_m, waypoint.y_m)
        is_entry_leg = waypoint.sequence == self.waypoints[0].sequence
        if waypoint.action == "rotate":
            # The first leg is the validated entry connection from the live execution pose
            # to the frozen route, so it is bounded by the entry tolerance. Every later
            # rotate waypoint must be colocated within the arrival tolerance.
            colocation_tolerance = (
                self.entry.position_tolerance_m if is_entry_leg
                else self.limits.position_tolerance_m
            )
            require(distance_xy(start_xy, (waypoint.x_m, waypoint.y_m)) <= colocation_tolerance,
                    f"rotate waypoint {waypoint.sequence} is not colocated with the prior route pose")
            if self.route.get("rotation_anchor_policy") == "runtime_midpoint":
                current_xy = (self.pose["x_m"], self.pose["y_m"])
                start_error = distance_xy(current_xy, rotation_target_xy)
                anchor_tolerance = (
                    self.entry.position_tolerance_m if is_entry_leg
                    else self.limits.position_tolerance_m
                )
                try:
                    rotation_target_xy = runtime_rotation_anchor(
                        planned_xy=rotation_target_xy,
                        current_xy=current_xy,
                        position_tolerance_m=anchor_tolerance,
                        hard_cross_track_bound_m=self.limits.hard_cross_track_bound_m,
                    )
                except ValueError as error:
                    raise ControllerError(
                        f"rotate waypoint {waypoint.sequence}: {error}"
                    ) from error
                self.runtime_rotation_anchors[waypoint.sequence] = {
                    "policy": "runtime_midpoint",
                    "entry_leg": is_entry_leg,
                    "anchor_position_tolerance_m": anchor_tolerance,
                    "planned_xy_m": [waypoint.x_m, waypoint.y_m],
                    "current_xy_at_rotation_start_m": [current_xy[0], current_xy[1]],
                    "effective_xy_m": [rotation_target_xy[0], rotation_target_xy[1]],
                    "start_error_to_planned_m": start_error,
                }
        segment_length = distance_xy(start_xy, (waypoint.x_m, waypoint.y_m))
        start_sim_ns = int(self.clock_stamp_ns)
        start_wall = time.monotonic()
        self._last_progress_wall = start_wall
        if waypoint.action == "drive":
            _, _, progress = segment_projection((self.pose["x_m"], self.pose["y_m"]), start_xy,
                                                 (waypoint.x_m, waypoint.y_m))
            progress_value = progress * segment_length
            progress_epsilon = self.limits.progress_epsilon_m
            regression_bound = self.limits.hard_cross_track_bound_m
        else:
            progress_value = abs(wrap_angle(waypoint.yaw_rad - self.pose["yaw_rad"]))
            progress_epsilon = max(0.005, self.limits.heading_tolerance_rad * 0.25)
            regression_bound = max(0.15, 2.0 * self.limits.heading_tolerance_rad)
        self._max_progress = progress_value
        self._event("waypoint_started", waypoint=waypoint, planned_segment_length_m=segment_length)
        tick_period_s = 1.0 / self.args.control_rate_hz
        next_tick_wall = time.monotonic()
        init_cos, init_sin = math.cos(self.pose["yaw_rad"]), math.sin(self.pose["yaw_rad"])
        init_dx = self.pose["x_m"] - rotation_target_xy[0]
        init_dy = self.pose["y_m"] - rotation_target_xy[1]
        rot_rx_filt = init_dx * init_cos + init_dy * init_sin
        rot_ry_filt = -init_dx * init_sin + init_dy * init_cos
        rot_int_x = 0.0
        rot_int_y = 0.0
        recentering = False
        last_rot_tick = start_wall
        while True:
            if self._stop_requested.is_set():
                raise ControllerError("termination signal received during mission")
            self._spin(min(0.02, tick_period_s))
            self._maybe_check_runtime(require_event_recorder=True)
            assert self.pose is not None and self.clock_stamp_ns is not None
            if self.route_start_wall is None or self.route_start_sim_ns is None:
                raise ControllerError("route timer was not initialized")
            if time.monotonic() - self.route_start_wall > self.limits.path_wall_deadline_s:
                raise ControllerError("route wall-clock deadline exceeded")
            if (self.clock_stamp_ns - self.route_start_sim_ns) / 1e9 > self.limits.path_sim_deadline_s:
                raise ControllerError("route simulation-time deadline exceeded")
            if time.monotonic() - start_wall > self.limits.waypoint_wall_timeout_s:
                raise ControllerError(f"waypoint {waypoint.sequence} wall-clock timeout")
            if (self.clock_stamp_ns - start_sim_ns) / 1e9 > self.limits.waypoint_sim_timeout_s:
                raise ControllerError(f"waypoint {waypoint.sequence} simulation-time timeout")

            pose_xy = (self.pose["x_m"], self.pose["y_m"])
            if waypoint.action == "drive":
                length, cross_track, progress = segment_projection(pose_xy, start_xy,
                                                                   (waypoint.x_m, waypoint.y_m))
                require(cross_track <= self.limits.hard_cross_track_bound_m,
                        f"waypoint {waypoint.sequence} cross-track {cross_track:.3f} m exceeds bound")
                progress_value = progress * length
                position_error = distance_xy(pose_xy, (waypoint.x_m, waypoint.y_m))
                yaw_error = wrap_angle(waypoint.yaw_rad - self.pose["yaw_rad"])
                seg_dx = waypoint.x_m - start_xy[0]
                seg_dy = waypoint.y_m - start_xy[1]
                seg_len = max(1e-9, math.hypot(seg_dx, seg_dy))
                along_remaining = (
                    (waypoint.x_m - pose_xy[0]) * seg_dx + (waypoint.y_m - pose_xy[1]) * seg_dy
                ) / seg_len
                arrived = position_error <= self.limits.position_tolerance_m and (
                    next_action != "rotate"
                    or along_remaining <= min(0.005, 0.25 * self.limits.position_tolerance_m)
                )
                if arrived:
                    self._publish_twist(0.0, clamp(self.limits.heading_gain * yaw_error,
                                                   -self.limits.max_angular_speed_rad_s,
                                                   self.limits.max_angular_speed_rad_s))
                    if abs(yaw_error) <= self.limits.heading_tolerance_rad:
                        self._zero()
                        return
                else:
                    self._update_progress(progress_value, start_wall, maximize=True,
                                          progress_epsilon=progress_epsilon,
                                          regression_bound=regression_bound)
                    linear, angular = self._drive_command(waypoint, start_xy, pose_xy, cross_track)
                    if (
                        next_action == "rotate"
                        and position_error <= self.limits.position_tolerance_m
                        and abs(yaw_error) < math.pi / 4.0
                    ):
                        linear = clamp(
                            max(linear, min(0.02, 0.2 * self.limits.max_linear_speed_mps)),
                            0.0,
                            self.limits.max_linear_speed_mps,
                        )
                    self._publish_twist(linear, angular)
            else:
                rot_certified = waypoint.sequence in self.certified_headland_rotate_sequences
                rot_drift_bound = (
                    self.limits.headland_rotation_drift_bound_m
                    if rot_certified
                    else self.limits.hard_cross_track_bound_m
                )
                drift = distance_xy(pose_xy, rotation_target_xy)
                planned_drift = distance_xy(pose_xy, (waypoint.x_m, waypoint.y_m))
                require(drift <= rot_drift_bound,
                        f"rotate waypoint {waypoint.sequence} runtime-anchor drift {drift:.3f} m exceeds bound")
                require(planned_drift <= rot_drift_bound,
                        f"rotate waypoint {waypoint.sequence} drift {planned_drift:.3f} m exceeds bound")
                yaw_error = wrap_angle(waypoint.yaw_rad - self.pose["yaw_rad"])
                if abs(yaw_error) <= self.limits.heading_tolerance_rad:
                    planned_tolerance = (
                        self.entry.position_tolerance_m if is_entry_leg
                        else self.limits.position_tolerance_m
                    )
                    anchor_end_tol = self.limits.position_tolerance_m
                    if rot_certified:
                        # Certified headland pivots must still finish strictly below
                        # hard_cross_track_bound_m so the next drive segment starts inside 30 mm.
                        end_cap = max(self.limits.position_tolerance_m, self.limits.hard_cross_track_bound_m - 0.001)
                        planned_tolerance = max(planned_tolerance, end_cap)
                        anchor_end_tol = max(anchor_end_tol, planned_tolerance)
                    if drift <= anchor_end_tol and planned_drift <= planned_tolerance:
                        self._zero()
                        return
                    cos_y, sin_y = math.cos(self.pose["yaw_rad"]), math.sin(self.pose["yaw_rad"])
                    ry_anchor = abs(-(pose_xy[0] - rotation_target_xy[0]) * sin_y + (pose_xy[1] - rotation_target_xy[1]) * cos_y)
                    ry_planned = abs(-(pose_xy[0] - waypoint.x_m) * sin_y + (pose_xy[1] - waypoint.y_m) * cos_y)
                    if ry_anchor > anchor_end_tol or ry_planned > planned_tolerance:
                        require(drift <= anchor_end_tol,
                                f"rotate waypoint {waypoint.sequence} did not remain in place")
                        require(planned_drift <= planned_tolerance,
                                f"rotate waypoint {waypoint.sequence} endpoint misses the planned position tolerance")
                    if not recentering:
                        recentering = True
                        self._max_progress = max(drift, planned_drift)
                        self._last_progress_wall = time.monotonic()
                    self._update_progress(
                        max(drift, planned_drift), start_wall, maximize=False,
                        progress_epsilon=0.002,
                        regression_bound=rot_drift_bound,
                    )
                    mid_xy = (
                        0.5 * (rotation_target_xy[0] + waypoint.x_m),
                        0.5 * (rotation_target_xy[1] + waypoint.y_m),
                    )
                    now_rot = time.monotonic()
                    dt_rot = clamp(now_rot - last_rot_tick, 0.0, 0.25)
                    last_rot_tick = now_rot
                    linear, angular, rot_rx_filt, rot_ry_filt, rot_int_x, rot_int_y = self._rotate_command(
                        mid_xy, pose_xy, self.pose["yaw_rad"], yaw_error,
                        rot_rx_filt, rot_ry_filt, rot_int_x, rot_int_y, dt_rot,
                        recenter_only=True,
                    )
                    self._publish_twist(linear, angular)
                else:
                    if recentering:
                        recentering = False
                        self._max_progress = abs(yaw_error)
                    self._update_progress(abs(yaw_error), start_wall, maximize=False,
                                          progress_epsilon=progress_epsilon,
                                          regression_bound=regression_bound)
                    now_rot = time.monotonic()
                    dt_rot = clamp(now_rot - last_rot_tick, 0.0, 0.25)
                    last_rot_tick = now_rot
                    linear, angular, rot_rx_filt, rot_ry_filt, rot_int_x, rot_int_y = self._rotate_command(
                        rotation_target_xy, pose_xy, self.pose["yaw_rad"], yaw_error,
                        rot_rx_filt, rot_ry_filt, rot_int_x, rot_int_y, dt_rot,
                        recenter_only=False,
                    )
                    self._publish_twist(linear, angular)

            next_tick_wall += tick_period_s
            now = time.monotonic()
            if next_tick_wall < now - tick_period_s:
                next_tick_wall = now
            time.sleep(max(0.0, next_tick_wall - time.monotonic()))

    def _rotate_command(
        self,
        target_xy: tuple[float, float],
        pose_xy: tuple[float, float],
        yaw_rad: float,
        yaw_error: float,
        rx_filt: float,
        ry_filt: float,
        int_x: float,
        int_y: float,
        dt_s: float,
        *,
        recenter_only: bool = False,
    ) -> tuple[float, float, float, float, float, float]:
        """Coupled nonholonomic pivot-hold compensating longitudinal creep and lateral ICR slip."""
        cos_y, sin_y = math.cos(yaw_rad), math.sin(yaw_rad)
        dx = pose_xy[0] - target_xy[0]
        dy = pose_xy[1] - target_xy[1]
        rx = dx * cos_y + dy * sin_y
        ry = -dx * sin_y + dy * cos_y
        alpha = 0.25
        rx_filt = (1.0 - alpha) * rx_filt + alpha * rx
        ry_filt = (1.0 - alpha) * ry_filt + alpha * ry

        angular = clamp(
            self.limits.heading_gain * yaw_error,
            -self.limits.max_angular_speed_rad_s,
            self.limits.max_angular_speed_rad_s,
        )
        if recenter_only:
            rx_ref = 0.0
        else:
            sign_w = 1.0 if angular >= 0.0 else -1.0
            int_y = clamp(int_y + ry_filt * abs(angular) * dt_s, -0.008, 0.008)
            taper = clamp((abs(yaw_error) - self.limits.heading_tolerance_rad) / 0.25, 0.0, 1.0)
            rx_max = min(0.017, 0.85 * self.limits.position_tolerance_m)
            rx_ref = taper * clamp(sign_w * (2.5 * ry_filt + 5.0 * int_y), -rx_max, rx_max)

        err_x = rx_ref - rx_filt
        int_x = clamp(int_x + err_x * dt_s, -0.025, 0.025)
        rot_linear_cap = min(0.05, 0.5 * self.limits.max_linear_speed_mps)
        linear = clamp(2.8 * err_x + 2.5 * int_x, -rot_linear_cap, rot_linear_cap)
        return linear, angular, rx_filt, ry_filt, int_x, int_y

    def _drive_command(self, waypoint: Waypoint, start_xy: tuple[float, float],
                       pose_xy: tuple[float, float], cross_track: float) -> tuple[float, float]:
        dx = waypoint.x_m - start_xy[0]
        dy = waypoint.y_m - start_xy[1]
        length = math.hypot(dx, dy)
        ux, uy = dx / length, dy / length
        along = (pose_xy[0] - start_xy[0]) * ux + (pose_xy[1] - start_xy[1]) * uy
        aim_along = clamp(along + self.limits.lookahead_m, 0.0, length)
        aim_xy = (start_xy[0] + aim_along * ux, start_xy[1] + aim_along * uy)
        aim_dx, aim_dy = aim_xy[0] - pose_xy[0], aim_xy[1] - pose_xy[1]
        if math.hypot(aim_dx, aim_dy) < 1e-6:
            desired_heading = waypoint.yaw_rad
        else:
            desired_heading = math.atan2(aim_dy, aim_dx)
        heading_error = wrap_angle(desired_heading - self.pose["yaw_rad"])
        angular = clamp(self.limits.heading_gain * heading_error,
                        -self.limits.max_angular_speed_rad_s,
                        self.limits.max_angular_speed_rad_s)
        if abs(heading_error) > math.pi / 2.0:
            return 0.0, angular
        remaining = distance_xy(pose_xy, (waypoint.x_m, waypoint.y_m))
        speed_scale = min(1.0, remaining / self.limits.lookahead_m)
        linear = self.limits.max_linear_speed_mps * max(0.0, math.cos(heading_error)) * speed_scale
        # A small deterministic correction steers back toward the checked line;
        # its contribution remains bounded by the angular-speed limit.
        line_dx, line_dy = waypoint.x_m - start_xy[0], waypoint.y_m - start_xy[1]
        line_norm = math.hypot(line_dx, line_dy)
        signed_cross = (line_dx * (pose_xy[1] - start_xy[1]) - line_dy * (pose_xy[0] - start_xy[0])) / line_norm
        angular -= 0.4 * signed_cross
        angular = clamp(angular, -self.limits.max_angular_speed_rad_s,
                        self.limits.max_angular_speed_rad_s)
        return clamp(linear, 0.0, self.limits.max_linear_speed_mps), angular

    def _update_progress(self, progress_value: float, waypoint_start_wall: float, *,
                         maximize: bool, progress_epsilon: float,
                         regression_bound: float) -> None:
        improved = progress_value > self._max_progress if maximize else progress_value < self._max_progress
        if improved:
            improvement = abs(progress_value - self._max_progress)
            self._max_progress = progress_value
            if improvement >= progress_epsilon:
                self._last_progress_wall = time.monotonic()
        elif abs(self._max_progress - progress_value) > regression_bound:
            raise ControllerError("route progress regressed beyond the frozen tracking bound")
        if time.monotonic() - self._last_progress_wall > self.limits.stall_wall_timeout_s:
            if time.monotonic() - waypoint_start_wall > self.limits.stall_wall_timeout_s:
                raise ControllerError("waypoint progress stalled")

    def _current_cross_track(self, waypoint: Waypoint, start_xy: tuple[float, float]) -> float:
        if self.pose is None:
            return math.inf
        pose_xy = (self.pose["x_m"], self.pose["y_m"])
        if waypoint.action == "rotate":
            return distance_xy(pose_xy, (waypoint.x_m, waypoint.y_m))
        _, error, _ = segment_projection(pose_xy, start_xy, (waypoint.x_m, waypoint.y_m))
        return error

    def _verify_settled_stop(self, reason: str) -> tuple[bool, dict[str, Any]]:
        settle_start_odom_ns = self.odom_stamp_ns
        self._zero()
        zero_wall_start = time.monotonic()
        while time.monotonic() - zero_wall_start < ZERO_PUBLISH_MIN_WALL_S:
            if not rclpy.ok():
                break
            rclpy.spin_once(self, timeout_sec=0.02)
            self._zero()
        wall_deadline = time.monotonic() + self.limits.stop_wall_timeout_s
        low_since_sim: int | None = None
        observed_low_samples = 0
        last_processed_odom_ns = settle_start_odom_ns if settle_start_odom_ns is not None else -1
        failure = None
        while time.monotonic() < wall_deadline and rclpy.ok():
            try:
                self._spin(0.02)
                self._maybe_check_runtime(require_event_recorder=False)
            except ControllerError as error:
                failure = str(error)
                break
            self._zero()
            for odom_ns, vx, vy, wz in tuple(self.twist_samples):
                if odom_ns <= last_processed_odom_ns:
                    continue
                last_processed_odom_ns = odom_ns
                linear_speed = math.hypot(vx, vy)
                if (linear_speed < STOP_LINEAR_SPEED_MPS
                        and abs(wz) < STOP_ANGULAR_SPEED_RAD_S):
                    if low_since_sim is None:
                        low_since_sim = odom_ns
                        observed_low_samples = 1
                    else:
                        observed_low_samples += 1
                    settle_duration_s = (odom_ns - low_since_sim) / 1e9
                    if settle_duration_s >= SETTLE_VERIFY_SIM_S and observed_low_samples >= 5:
                        report = {
                            "reason": reason,
                            "zero_twist_published_wall_s": round(time.monotonic() - zero_wall_start, 3),
                            "settle_duration_sim_s": round(settle_duration_s, 3),
                            "settled_linear_speed_mps": linear_speed,
                            "settled_lateral_speed_mps": vy,
                            "settled_angular_speed_rad_s": wz,
                            "threshold_linear_mps": STOP_LINEAR_SPEED_MPS,
                            "threshold_angular_rad_s": STOP_ANGULAR_SPEED_RAD_S,
                            "low_speed_samples": observed_low_samples,
                            "verified": True,
                        }
                        self._event("stop_verified", settled_stop_verified=True, stop_verification=report)
                        return True, report
                else:
                    low_since_sim = None
                    observed_low_samples = 0
            time.sleep(0.02)
        vx, vy, wz = self.last_twist
        report = {
            "reason": reason,
            "zero_twist_published_wall_s": round(time.monotonic() - zero_wall_start, 3),
            "settle_duration_sim_s": None if low_since_sim is None or self.odom_stamp_ns is None else round((self.odom_stamp_ns - low_since_sim) / 1e9, 3),
            "settled_linear_speed_mps": math.hypot(vx, vy),
            "settled_lateral_speed_mps": vy,
            "settled_angular_speed_rad_s": wz,
            "low_speed_samples": observed_low_samples,
            "verified": False,
            "failure": failure or "settled stop did not meet duration/sample gates before timeout",
        }
        self._event("stop_unverified", settled_stop_verified=False, stop_verification=report)
        return False, report

    def safe_stop(self, reason: str) -> tuple[bool, dict[str, Any]]:
        try:
            self._event("mission_stop_requested", stop_reason=reason)
        except Exception as error:
            self.get_logger().error(f"could not record stop-request event: {error}")
        return self._verify_settled_stop(reason)

    def close_artifacts(self) -> None:
        try:
            self.event_file.flush()
            self.event_file.close()
        except Exception:
            pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", required=True, help="Artifact-local normalized provisional route JSON")
    parser.add_argument("--expected-sha256", required=True, help="Frozen route SHA-256")
    parser.add_argument("--events-jsonl", required=True, help="New artifact-local event JSONL output")
    parser.add_argument("--expected-recorder-fqn", default=DEFAULT_RECORDER_FQN,
                        help="Exact fully qualified rosbag recorder node subscribing to mission events")
    parser.add_argument("--hard-cross-track-bound-m", dest="hard_cross_track_bound_m", type=float)
    parser.add_argument("--position-tolerance-m", dest="position_tolerance_m", type=float)
    parser.add_argument("--heading-tolerance-rad", dest="heading_tolerance_rad", type=float)
    parser.add_argument("--lookahead-m", dest="lookahead_m", type=float)
    parser.add_argument("--max-linear-speed-mps", dest="max_linear_speed_mps", type=float)
    parser.add_argument("--max-angular-speed-rad-s", dest="max_angular_speed_rad_s", type=float)
    parser.add_argument("--heading-gain", dest="heading_gain", type=float)
    parser.add_argument("--waypoint-sim-timeout-s", dest="waypoint_sim_timeout_s", type=float)
    parser.add_argument("--waypoint-wall-timeout-s", dest="waypoint_wall_timeout_s", type=float)
    parser.add_argument("--path-sim-deadline-s", dest="path_sim_deadline_s", type=float)
    parser.add_argument("--path-wall-deadline-s", dest="path_wall_deadline_s", type=float)
    parser.add_argument("--stall-wall-timeout-s", dest="stall_wall_timeout_s", type=float)
    parser.add_argument("--progress-epsilon-m", dest="progress_epsilon_m", type=float)
    parser.add_argument("--odom-max-age-s", dest="odom_max_age_s", type=float)
    parser.add_argument("--clock-stale-wall-s", dest="clock_stale_wall_s", type=float)
    parser.add_argument("--preflight-wall-timeout-s", dest="preflight_wall_timeout_s", type=float)
    parser.add_argument("--stop-wall-timeout-s", dest="stop_wall_timeout_s", type=float)
    parser.add_argument("--arm-wall-timeout-s", type=float, default=300.0,
                        help="Maximum wall time waiting for recorder and explicit ARM")
    parser.add_argument("--control-rate-hz", type=float, default=20.0)
    parser.add_argument("--entry-position-tolerance-m", type=float,
                        help="Optional assertion; must equal the frozen entry_gate tolerance")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    node: MissionController | None = None
    route: dict[str, Any] | None = None
    waypoints: list[Waypoint] = []
    entry: EntryPose | None = None
    route_sha256 = args.expected_sha256
    limits: Limits | None = None
    events_path: Path | None = None
    stop_result: tuple[bool, dict[str, Any]] | None = None
    mission_completed = False
    stop_signal = {"received": False, "name": None}

    def request_stop(signum: int, _frame: Any) -> None:
        stop_signal["received"] = True
        stop_signal["name"] = signal.Signals(signum).name
        if node is not None:
            node._stop_requested.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        validate_environment()
        validate_master_reachable()
        require(sys.stdin.isatty(), "interactive TTY required for explicit ARM handshake")
        events_path = resolve_artifact_path(args.events_jsonl, must_exist=False)
        events_path.parent.mkdir(parents=True, exist_ok=True)
        require(not events_path.exists(), f"refusing to overwrite event log {events_path}")
        route, waypoints, entry, route_sha256, route_length = load_route(
            args.mission, args.expected_sha256, args.entry_position_tolerance_m)
        limits = resolve_limits(args, route, entry)
        positive(args.control_rate_hz, "control rate")
        require(args.control_rate_hz <= 50.0, "control rate must be <= 50 Hz")
        positive(args.arm_wall_timeout_s, "arm wall timeout")

        rclpy.init(args=None)
        node = MissionController(route, waypoints, entry, route_sha256, route_length,
                                  limits, events_path, args)
        node.wait_for_arm()
        node.run_mission()
        mission_completed = True
        print("MISSION_COMPLETE: all waypoints acknowledged and settled stop verified", flush=True)
        return 0
    except KeyboardInterrupt:
        stop_signal["received"] = True
        stop_signal["name"] = "KeyboardInterrupt"
        reason = "KeyboardInterrupt"
        print(f"ABORT: {reason}", file=sys.stderr, flush=True)
    except BaseException as error:
        reason = f"{stop_signal['name']}: {error}" if stop_signal["received"] else f"{type(error).__name__}: {error}"
        print(f"MISSION_FAILED: {reason}", file=sys.stderr, flush=True)
    finally:
        if node is not None and rclpy.ok() and not mission_completed:
            try:
                stop_result = node.safe_stop(reason if "reason" in locals() else "controller shutdown")
                try:
                    node._event("mission_failed", waypoint=node.active_waypoint,
                                stop_reason=reason if "reason" in locals() else "controller shutdown",
                                settled_stop_verified=bool(stop_result[0]),
                                stop_verification=stop_result[1])
                except Exception as event_error:
                    node.get_logger().error(f"could not record mission_failed event: {event_error}")
            except Exception as stop_error:
                print(f"EMERGENCY_ZERO_ATTEMPT_FAILED: {stop_error}", file=sys.stderr, flush=True)
                node._zero()
        if node is not None:
            node.close_artifacts()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
