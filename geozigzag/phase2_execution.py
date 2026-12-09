"""Isolated Gazebo execution, preflight validation, and controller contract for GeoZigZag Phase 2."""

from __future__ import annotations

import json
import math
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

from .phase2_contracts import (
    _db3_for_bag,
    _overlay_command,
    _run_capture,
    _run_logged,
    _start_logged,
    _stop_process,
    sha256_file,
    write_json_new,
)


def runtime_rotation_anchor(
    *,
    planned_xy: tuple[float, float],
    current_xy: tuple[float, float],
    position_tolerance_m: float,
    hard_cross_track_bound_m: float,
) -> tuple[float, float]:
    """Center a pivot on the current run's measured pose without prior-run tuning."""
    values = (*planned_xy, *current_xy, position_tolerance_m, hard_cross_track_bound_m)
    if any(
        isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value))
        for value in values
    ):
        raise ValueError("Rotation anchor inputs must be finite numbers.")
    if position_tolerance_m <= 0 or hard_cross_track_bound_m < position_tolerance_m:
        raise ValueError("Rotation tolerances must be positive and within the hard cross-track bound.")
    error = math.dist(planned_xy, current_xy)
    if error > position_tolerance_m:
        raise ValueError(
            f"Current pose is outside position tolerance before rotation ({error:.6f} m)."
        )
    anchor = (
        (float(planned_xy[0]) + float(current_xy[0])) / 2.0,
        (float(planned_xy[1]) + float(current_xy[1])) / 2.0,
    )
    if math.dist(planned_xy, anchor) > hard_cross_track_bound_m:
        raise ValueError("Runtime rotation anchor exceeds hard cross-track bound.")
    return anchor


def _wrap_angle(angle: float) -> float:
    """Wrap an angle into the half-open interval (-pi, pi]."""
    wrapped = math.fmod(angle + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def _point_to_segment_distance(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    """Shortest Euclidean distance from a point to a closed line segment."""
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared <= 0.0:
        return math.dist(point, start)
    t = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    t = min(1.0, max(0.0, t))
    return math.dist(point, (start[0] + t * dx, start[1] + t * dy))


def _segment_to_segment_distance(
    a_start: tuple[float, float],
    a_end: tuple[float, float],
    b_start: tuple[float, float],
    b_end: tuple[float, float],
) -> float:
    """Shortest distance between two closed segments in the plane."""

    def cross(
        origin: tuple[float, float],
        first: tuple[float, float],
        second: tuple[float, float],
    ) -> float:
        return (
            (first[0] - origin[0]) * (second[1] - origin[1])
            - (first[1] - origin[1]) * (second[0] - origin[0])
        )

    d1 = cross(b_start, b_end, a_start)
    d2 = cross(b_start, b_end, a_end)
    d3 = cross(a_start, a_end, b_start)
    d4 = cross(a_start, a_end, b_end)
    if ((d1 > 0.0) != (d2 > 0.0)) and ((d3 > 0.0) != (d4 > 0.0)):
        return 0.0
    return min(
        _point_to_segment_distance(a_start, b_start, b_end),
        _point_to_segment_distance(a_end, b_start, b_end),
        _point_to_segment_distance(b_start, a_start, a_end),
        _point_to_segment_distance(b_end, a_start, a_end),
    )


def _observed_wall_segments(
    geometry_model: dict[str, Any],
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Rebuild the observed crop-wall segments in local Odom XY from the geometry model."""
    data = geometry_model.get("data_derived")
    assumptions = geometry_model.get("assumptions")
    if not isinstance(data, dict) or not isinstance(assumptions, dict):
        raise ValueError(
            "Geometry model lacks the data-derived wall modes needed to check the entry connection."
        )
    modes = data.get("wall_modes")
    direction = assumptions.get("row_direction_deg_local_odom")
    if not isinstance(modes, list) or not modes:
        raise ValueError("Geometry model has no observed wall modes to check the entry connection against.")
    if (
        isinstance(direction, bool)
        or not isinstance(direction, (int, float))
        or not math.isfinite(float(direction))
    ):
        raise ValueError("Geometry model lacks a finite local row direction for wall reconstruction.")
    theta = math.radians(float(direction))
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))
    segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for mode in modes:
        offset = mode.get("offset_m")
        interval = mode.get("robust_observed_s_interval_m")
        if (
            isinstance(offset, bool)
            or not isinstance(offset, (int, float))
            or not math.isfinite(float(offset))
        ):
            raise ValueError("Observed wall mode has a non-finite normal offset.")
        if (
            not isinstance(interval, list)
            or len(interval) != 2
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                for value in interval
            )
        ):
            raise ValueError("Observed wall mode lacks a finite longitudinal interval.")
        low, high = float(interval[0]), float(interval[1])
        if high <= low:
            raise ValueError("Observed wall mode has an empty longitudinal interval.")
        offset_value = float(offset)
        segments.append(
            (
                (low * along[0] + offset_value * normal[0], low * along[1] + offset_value * normal[1]),
                (high * along[0] + offset_value * normal[0], high * along[1] + offset_value * normal[1]),
            )
        )
    return segments


def _pose_xy_yaw(pose: dict[str, Any], label: str) -> tuple[float, float, float]:
    """Extract a finite local Odom pose from a provenance record."""
    if not isinstance(pose, dict):
        raise ValueError(f"{label} must be a local Odom pose record.")
    values = []
    for key in ("x_m", "y_m", "yaw_rad"):
        value = pose.get(key)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(float(value))
        ):
            raise ValueError(f"{label}.{key} must be a finite number.")
        values.append(float(value))
    return values[0], values[1], values[2]


def build_entry_connection(
    recognition_pose: dict[str, Any],
    execution_pose: dict[str, Any],
    first_waypoint: dict[str, Any],
    wall_segments: list[tuple[tuple[float, float], tuple[float, float]]],
    *,
    frame_id: str,
    entry_position_tolerance_m: float,
    entry_yaw_tolerance_rad: float,
    hard_cross_track_bound_m: float,
    clearance_m: float,
    registration_transform: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Validate the connection between the recognition pose and the execution start.

    The recognition pose is where the survey bag began. The execution pose is where
    the robot actually is when the mission starts. Sharing ``frame_id=odom`` does not
    by itself prove a shared origin, so the two poses are compared explicitly. When a
    registration transform is supplied it maps the recognition pose into the execution
    frame and the residual is validated instead. Any unsafe connection raises.
    """
    if frame_id != "odom":
        raise ValueError("Entry connection requires a local Odom route frame.")
    for label, value in (
        ("entry_position_tolerance_m", entry_position_tolerance_m),
        ("entry_yaw_tolerance_rad", entry_yaw_tolerance_rad),
        ("hard_cross_track_bound_m", hard_cross_track_bound_m),
        ("clearance_m", clearance_m),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(float(value))
            or float(value) <= 0.0
        ):
            raise ValueError(f"{label} must be a positive finite number.")
    if entry_position_tolerance_m > hard_cross_track_bound_m:
        raise ValueError("Entry position tolerance must not exceed the hard cross-track bound.")
    if not wall_segments:
        raise ValueError("Entry connection requires observed crop-wall segments to check clearance.")

    recognition_x, recognition_y, recognition_yaw = _pose_xy_yaw(recognition_pose, "recognition_pose")
    execution_x, execution_y, execution_yaw = _pose_xy_yaw(execution_pose, "execution_pose")
    waypoint_x, waypoint_y, waypoint_yaw = _pose_xy_yaw(first_waypoint, "first_waypoint")

    recognition_in_execution_frame = None
    if registration_transform is not None:
        transform_x, transform_y, transform_yaw = _pose_xy_yaw(
            registration_transform, "registration_transform"
        )
        cos_yaw, sin_yaw = math.cos(transform_yaw), math.sin(transform_yaw)
        mapped_x = transform_x + cos_yaw * recognition_x - sin_yaw * recognition_y
        mapped_y = transform_y + sin_yaw * recognition_x + cos_yaw * recognition_y
        mapped_yaw = _wrap_angle(recognition_yaw + transform_yaw)
        recognition_in_execution_frame = {"x_m": mapped_x, "y_m": mapped_y, "yaw_rad": mapped_yaw}
        residual_xy = math.dist((mapped_x, mapped_y), (execution_x, execution_y))
        residual_yaw = abs(_wrap_angle(mapped_yaw - execution_yaw))
        origin_identity_method = "registration_transform"
    else:
        residual_xy = math.dist((recognition_x, recognition_y), (execution_x, execution_y))
        residual_yaw = abs(_wrap_angle(recognition_yaw - execution_yaw))
        origin_identity_method = "gazebo_same_simulation_odom_pose_agreement"

    origin_identity_verified = (
        residual_xy <= entry_position_tolerance_m
        and residual_yaw <= entry_yaw_tolerance_rad
    )
    connection_distance = math.dist((execution_x, execution_y), (waypoint_x, waypoint_y))
    connection_wall_clearance = min(
        _segment_to_segment_distance(
            (execution_x, execution_y), (waypoint_x, waypoint_y), wall_start, wall_end
        )
        for wall_start, wall_end in wall_segments
    )

    record = {
        "frame_id": "odom",
        "same_frame": True,
        "origin_identity_verified": origin_identity_verified,
        "origin_identity_method": origin_identity_method,
        "registration_transform": (
            None
            if registration_transform is None
            else {
                "x_m": float(registration_transform["x_m"]),
                "y_m": float(registration_transform["y_m"]),
                "yaw_rad": float(registration_transform["yaw_rad"]),
            }
        ),
        "recognition_pose_odom": {
            "source": "survey_bag_initial_odom",
            "x_m": recognition_x,
            "y_m": recognition_y,
            "yaw_rad": recognition_yaw,
        },
        "execution_pose_odom": {
            "source": (
                "fresh_no_command_preflight"
                if execution_pose is not recognition_pose
                else "survey_bag_initial_odom"
            ),
            "x_m": execution_x,
            "y_m": execution_y,
            "yaw_rad": execution_yaw,
        },
        "recognition_in_execution_frame_odom": recognition_in_execution_frame,
        "frame_identity_residual_xy_m": residual_xy,
        "frame_identity_residual_yaw_rad": residual_yaw,
        "first_waypoint_odom": {
            "sequence": first_waypoint.get("sequence"),
            "x_m": waypoint_x,
            "y_m": waypoint_y,
            "yaw_rad": waypoint_yaw,
        },
        "connection_distance_m": connection_distance,
        "connection_wall_clearance_m": connection_wall_clearance,
        "clearance_required_m": float(clearance_m),
        "entry_position_tolerance_m": float(entry_position_tolerance_m),
        "entry_yaw_tolerance_rad": float(entry_yaw_tolerance_rad),
        "hard_cross_track_bound_m": float(hard_cross_track_bound_m),
        "accepted": True,
    }

    if not origin_identity_verified:
        raise ValueError(
            f"Recognition and execution poses disagree by {residual_xy:.4f} m / "
            f"{residual_yaw:.4f} rad, beyond the configured entry tolerance; "
            "the shared Odom origin cannot be verified."
        )
    if connection_distance > entry_position_tolerance_m:
        raise ValueError(
            f"Execution pose is {connection_distance:.4f} m from the first route waypoint, "
            "beyond the configured entry position tolerance."
        )
    if connection_distance > hard_cross_track_bound_m:
        raise ValueError(
            f"Execution pose is {connection_distance:.4f} m from the first route waypoint, "
            "beyond the hard cross-track bound."
        )
    if connection_wall_clearance + 1e-6 < clearance_m:
        raise ValueError(
            f"Entry connection passes {connection_wall_clearance:.4f} m from an observed crop wall, "
            f"below the configured {clearance_m:.4f} m clearance."
        )
    return record


def build_execution_mission(
    route_data: dict[str, Any],
    geometry_model: dict[str, Any],
    config: dict[str, Any],
    *,
    preflight: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Export the checked local-metric planner route to the controller contract."""
    if route_data.get("frame_id") != "odom" or route_data.get("row_count") != 2:
        raise ValueError("The nominal execution contract requires two local-odom lanes.")
    if route_data.get("status") != "provisional_entry_inclusive_route_not_execution_authorized":
        raise ValueError("Planner route is not a provisional entry-inclusive route.")
    gate_data = route_data.get("initial_entry_corridor")
    if not isinstance(gate_data, dict):
        raise ValueError("Planner route lacks an initial-entry corridor check.")
    if route_data.get("working_route_within_planner_envelope") is not True:
        raise ValueError("Planner route is outside its configured field envelope.")
    wall_clearances = route_data.get("wall_clearances_m")
    clearance = float(config["planner"]["clearance_m"])
    if not isinstance(wall_clearances, list) or not wall_clearances or any(
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(float(value))
        or float(value) + 1e-6 < clearance
        for value in wall_clearances
    ):
        raise ValueError("Planner route failed the measured crop-wall clearance gate.")
    if gate_data.get("from_measured_bag_pose_to_open_headland_approach") is not True:
        raise ValueError("Planner route lacks a measured entry-to-headland corridor check.")
    station_limit = route_data.get("initial_entry_station_limit_s_m")
    if not isinstance(station_limit, (int, float)) or not math.isfinite(float(station_limit)):
        raise ValueError("Route is missing its configured initial-entry station limit.")
    if gate_data.get("maximum_station_s_m", math.inf) > float(station_limit) + 1e-6:
        raise ValueError("Entry corridor advances beyond its configured headland station limit.")
    execution_config = config["execution"]
    if execution_config.get("open_headland_assumed_clear") is not True:
        raise ValueError("Simulation config must explicitly declare the prepared open headland.")
    limits = dict(execution_config["controller"])
    if limits.get("rotation_anchor_policy") != "runtime_midpoint":
        raise ValueError("Nominal pipeline requires current-run midpoint rotation anchoring.")
    position_tolerance = float(limits["position_tolerance_m"])
    hard_bound = float(limits["hard_cross_track_bound_m"])
    entry_config = execution_config["preflight"]
    entry_position_tolerance = float(entry_config["entry_position_tolerance_m"])
    entry_yaw_tolerance = float(entry_config["entry_yaw_tolerance_rad"])
    if not (0 < position_tolerance <= hard_bound and 0 < entry_position_tolerance <= hard_bound):
        raise ValueError("Position tolerances must be positive and within the hard cross-track bound.")

    bag_entry = geometry_model.get("planner_request_assumptions", {}).get(
        "initial_odom_pose_measured_from_bag"
    )
    if not isinstance(bag_entry, dict):
        raise ValueError("Mission export requires measured survey-bag Odom entry pose provenance.")
    live_entry = None
    if preflight is not None:
        if preflight.get("status") != "PASS" or not all(preflight.get("gates", {}).values()):
            raise ValueError("Fresh no-command Gazebo preflight did not pass all gates.")
        live_entry = preflight.get("median_live_pose_odom")
        if not isinstance(live_entry, dict):
            raise ValueError("Preflight PASS is missing its median live Odom pose.")
        for gate in ("odom_frames_are_odom_to_base_link", "odom_to_base_link_tf_available"):
            if preflight.get("gates", {}).get(gate) is not True:
                raise ValueError(
                    f"Preflight gate {gate} must pass before the Odom origin can be trusted."
                )
    execution_pose = live_entry or bag_entry

    waypoints = route_data.get("waypoints")
    if not isinstance(waypoints, list) or len(waypoints) < 2:
        raise ValueError("Planner route requires at least two waypoints.")
    if any(item.get("action") not in {"drive", "rotate"} for item in waypoints):
        raise ValueError("Planner waypoints contain an unsupported action.")

    registration_transform = execution_config.get("registration_transform")
    if registration_transform is not None and not isinstance(registration_transform, dict):
        raise ValueError("Configured registration_transform must be an object when present.")
    entry_connection = build_entry_connection(
        bag_entry,
        execution_pose,
        waypoints[0],
        _observed_wall_segments(geometry_model),
        frame_id=str(route_data.get("frame_id")),
        entry_position_tolerance_m=entry_position_tolerance,
        entry_yaw_tolerance_rad=entry_yaw_tolerance,
        hard_cross_track_bound_m=hard_bound,
        clearance_m=clearance,
        registration_transform=registration_transform,
    )
    previous_xy = (float(execution_pose["x_m"]), float(execution_pose["y_m"]))
    previous_sequence = None
    for index, waypoint in enumerate(waypoints):
        sequence = waypoint.get("sequence")
        if type(sequence) is not int or (previous_sequence is not None and sequence != previous_sequence + 1):
            raise ValueError("Planner waypoint sequence must be contiguous integers.")
        point_xy = (float(waypoint["x_m"]), float(waypoint["y_m"]))
        leg_length = math.dist(previous_xy, point_xy)
        # The first leg is the validated entry connection from the live execution pose
        # to the frozen route, so it is bounded by the entry tolerance. Every later leg
        # keeps the arrival tolerance.
        leg_tolerance = entry_position_tolerance if index == 0 else position_tolerance
        if waypoint["action"] == "rotate" and leg_length > leg_tolerance:
            raise ValueError("Rotate waypoints must remain within the configured position tolerance.")
        if waypoint["action"] == "drive" and leg_length <= leg_tolerance:
            raise ValueError("Drive waypoints must contain measurable translation.")
        previous_xy = point_xy
        previous_sequence = sequence
    allowed_provenance = {"detected", "inferred", "configured"}
    provenance = geometry_model.get("parameter_provenance")
    if not isinstance(provenance, dict) or not provenance:
        raise ValueError("Geometry model must identify detected, inferred and configured parameters.")
    if any(item.get("status") not in allowed_provenance for item in provenance.values()):
        raise ValueError("Geometry model contains an unclassified parameter.")

    route_length = math.dist(
        (float(execution_pose["x_m"]), float(execution_pose["y_m"])),
        (float(waypoints[0]["x_m"]), float(waypoints[0]["y_m"])),
    )
    for first, second in zip(waypoints, waypoints[1:]):
        route_length += math.dist(
            (float(first["x_m"]), float(first["y_m"])),
            (float(second["x_m"]), float(second["y_m"])),
        )
    truth_context = bool(
        geometry_model.get("planner_request_assumptions", {}).get(
            "axis_assumption_informed_by_prior_ground_truth_context", False
        )
    )
    mission = {
        "task_id": config["experiment"]["task_id"],
        "classification": "configured-axis local-metric pilot; isolated Gazebo only",
        "status": "provisional_simulation_only" if live_entry else "provisional_candidate_not_execution_authorized",
        "frame_id": "odom",
        "units": {"position": "m", "yaw": "rad"},
        "row_count": 2,
        "waypoints": waypoints,
        "route_length_m": route_length,
        "rotation_anchor_policy": "runtime_midpoint",
        "entry_gate": {
            "open_headland_verified": bool(live_entry),
            "open_headland_assumption": "configured prepared Gazebo scenario",
            "verification_scope": (
                "Configured prepared open headland, measured survey-entry approach station, "
                "and planner clearance checks against all observed crop-wall segments. Fresh "
                "no-command Odom/clock checks are added before execution."
            ),
            "position_tolerance_m": entry_position_tolerance,
            "yaw_tolerance_rad": entry_yaw_tolerance,
            "reference_pose_odom": {
                "source": "fresh_no_command_preflight" if live_entry else "survey_bag_initial_odom",
                "x_m": float(execution_pose["x_m"]),
                "y_m": float(execution_pose["y_m"]),
                "yaw_rad": float(execution_pose["yaw_rad"]),
            },
            "recognition_reference_pose_odom": {
                "source": "survey_bag_initial_odom",
                "x_m": float(bag_entry["x_m"]),
                "y_m": float(bag_entry["y_m"]),
                "yaw_rad": float(bag_entry["yaw_rad"]),
            },
            "entry_connection": entry_connection,
        },
        "execution_limits": limits,
        "acceptance": {
            "all_waypoints_must_be_reached_once_in_order": True,
            "mission_complete_event_required": True,
            "settled_stop_required": True,
            "maximum_waypoint_position_error_m": position_tolerance,
            "maximum_waypoint_heading_error_rad": float(limits["heading_tolerance_rad"]),
            "hard_cross_track_bound_m": hard_bound,
            "collision_contact_status": "not measured; no contact sensor is in the recorded graph",
        },
        "parameter_provenance": provenance,
        "source": geometry_model["source"],
        "geometry_status": {
            "row_start_and_spacing_data_derived": True,
            "row_axis_configured": True,
            "axis_informed_by_prior_truth_context": truth_context,
            "ground_truth_used_as_reconstruction_or_planner_input": False,
            "turn_adjustments_from_previous_execution_used": False,
        },
        "planner_validation": {
            "minimum_observed_wall_clearance_m": min(float(value) for value in wall_clearances),
            "working_route_within_planner_envelope": route_data.get("working_route_within_planner_envelope"),
            "entry_corridor": gate_data,
        },
        "known_limitations": [
            "The configured axis is not inferred by the nominal pilot estimator.",
            "The standard reconstruction reports orientation-family/model ambiguity outside this scoped pilot.",
            "Only a configured two-lane pilot is currently emitted by the mission controller contract.",
            "Dynamic collision/contact is not measured by this simulator graph.",
        ],
    }
    if live_entry:
        mission["entry_gate"]["preflight_status"] = preflight["status"]
        mission["entry_gate"]["preflight_output"] = preflight.get("output")
    return mission


def _ros_nodes(root: Path, env: dict[str, str], overlay_setup: Path | None) -> list[str]:
    result = _run_capture(
        ["ros2", "node", "list"],
        env=env,
        cwd=root,
        overlay_setup=overlay_setup,
        timeout_s=10.0,
    )
    if result.returncode:
        raise RuntimeError(f"Unable to inspect ROS graph: {result.stderr.strip()}")
    return sorted(line.strip() for line in result.stdout.splitlines() if line.strip().startswith("/"))


def _assert_loopback_port_free(uri: str) -> tuple[str, int]:
    parsed = urlsplit(uri)
    if parsed.scheme != "http" or parsed.hostname != "127.0.0.1" or parsed.port is None:
        raise ValueError("Gazebo master must use HTTP on an explicit 127.0.0.1 port.")
    try:
        with socket.create_connection((parsed.hostname, parsed.port), timeout=0.25):
            raise RuntimeError(f"Configured Gazebo port is already in use: {uri}")
    except ConnectionRefusedError:
        pass
    except TimeoutError:
        raise RuntimeError(f"Unable to verify that Gazebo port is free: {uri}")
    return parsed.hostname, parsed.port


def _wait_for_gazebo(
    process: subprocess.Popen,
    *,
    uri: str,
    expected_robot_fqn: str,
    root: Path,
    env: dict[str, str],
    overlay_setup: Path,
    timeout_s: float,
) -> list[str]:
    host, port = urlsplit(uri).hostname, urlsplit(uri).port
    deadline = time.monotonic() + timeout_s
    last_nodes: list[str] = []
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"Gazebo launch exited early with code {process.returncode}.")
        try:
            with socket.create_connection((host, port), timeout=0.25):
                last_nodes = _ros_nodes(root, env, overlay_setup)
                if expected_robot_fqn in last_nodes:
                    return last_nodes
        except (ConnectionRefusedError, TimeoutError, OSError):
            pass
        time.sleep(1.0)
    raise TimeoutError(
        f"Gazebo did not expose {expected_robot_fqn} within {timeout_s:.1f} s; "
        f"last ROS nodes: {last_nodes}."
    )


def _wait_for_node(
    process: subprocess.Popen,
    *,
    expected_fqn: str,
    root: Path,
    env: dict[str, str],
    overlay_setup: Path,
    timeout_s: float,
) -> list[str]:
    deadline = time.monotonic() + timeout_s
    last_nodes: list[str] = []
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"ROS recorder exited early with code {process.returncode}.")
        try:
            last_nodes = _ros_nodes(root, env, overlay_setup)
        except (OSError, RuntimeError, subprocess.TimeoutExpired):
            last_nodes = []
        if expected_fqn in last_nodes:
            return last_nodes
        time.sleep(0.5)
    raise TimeoutError(f"ROS recorder {expected_fqn} did not start; last ROS nodes: {last_nodes}.")


def _run_interactive_controller(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path,
) -> int:
    if not sys.stdin.isatty():
        raise RuntimeError("Gazebo execution requires a TTY for the controller's explicit ARM handshake.")
    wrapped = _overlay_command(command, overlay_setup)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("x", encoding="utf-8") as log:
        process = subprocess.Popen(
            wrapped,
            cwd=cwd,
            env=env,
            stdin=None,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        assert process.stdout is not None
        for line in process.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            log.write(line)
            log.flush()
        return process.wait()


def _execute_gazebo(
    *,
    root: Path,
    run_dir: Path,
    config: dict[str, Any],
    env: dict[str, str],
    route_data: dict[str, Any],
    geometry_model: dict[str, Any],
    stages: dict[str, Any],
) -> dict[str, Any]:
    execution = config["execution"]
    preflight_config = execution["preflight"]
    controller_config = execution["controller"]
    topics = config["topics"]
    namespace = str(execution.get("namespace", "wildboar_sim")).strip("/")
    if not namespace:
        raise ValueError("Gazebo robot namespace must be non-empty.")
    if not sys.stdin.isatty():
        raise RuntimeError("Use a terminal for --execute; the controller requires its explicit ARM handshake.")

    master_uri = str(execution["gazebo_master_uri"])
    _assert_loopback_port_free(master_uri)
    expected_robot_fqn = f"/{namespace}/differential_drive"
    existing_nodes = _ros_nodes(root, env, None)
    if existing_nodes:
        raise RuntimeError(
            f"ROS domain {env['ROS_DOMAIN_ID']} is not isolated; existing nodes: {existing_nodes}."
        )

    ros_build = run_dir / "ros_build"
    ros_install = run_dir / "ros_install"
    ros_logs = run_dir / "logs" / "colcon"
    print("[phase2] Building the Gazebo overlay in the run artifact directory.", flush=True)
    build = _run_logged(
        [
            "colcon",
            "--log-base",
            str(ros_logs),
            "build",
            "--base-paths",
            str(root / "ros2" / "geozigzag_gazebo"),
            "--packages-select",
            "geozigzag_gazebo",
            "--build-base",
            str(ros_build),
            "--install-base",
            str(ros_install),
            "--merge-install",
        ],
        run_dir / "logs" / "colcon_build.log",
        env=env,
        cwd=root / "ros2",
        timeout_s=600.0,
    )
    overlay_setup = ros_install / "local_setup.bash"
    if not overlay_setup.is_file():
        raise FileNotFoundError(f"Colcon did not produce the expected overlay: {overlay_setup}")
    stages["ros_build"] = {
        "status": "PASS",
        "return_code": build.returncode,
        "install": str(ros_install),
    }

    share_dir = ros_install / "share" / "geozigzag_gazebo"
    scenario_arg = Path(str(execution["scenario"]))
    if not scenario_arg.is_absolute():
        scenario_arg = share_dir / "config" / "scenarios" / scenario_arg
    mapping_arg = Path(str(execution["mapping"]))
    if not mapping_arg.is_absolute():
        mapping_arg = share_dir / "config" / "mappings" / mapping_arg
    for required in (scenario_arg, mapping_arg):
        if not required.is_file():
            raise FileNotFoundError(f"Configured Gazebo asset does not exist: {required}")

    simulator_output = run_dir / "simulator_output"
    if simulator_output.exists():
        raise FileExistsError(f"Refusing to overwrite simulator output: {simulator_output}")
    simulator_output.mkdir(parents=True)
    launch_command = [
        "ros2",
        "launch",
        "geozigzag_gazebo",
        "phase2.launch.py",
        f"scenario:={scenario_arg}",
        f"mapping:={mapping_arg}",
        f"output_dir:={simulator_output}",
        f"ros_domain_id:={env['ROS_DOMAIN_ID']}",
        f"namespace:={namespace}",
        f"gui:={str(bool(execution.get('gui', False))).lower()}",
        f"rviz:={str(bool(execution.get('rviz', False))).lower()}",
        f"teleop:={str(bool(execution.get('teleop', False))).lower()}",
        "record:=false",
        f"camera_sensors:={str(bool(execution.get('camera_sensors', False))).lower()}",
        f"initial_x_m:={float(execution['initial_x_m'])}",
        f"initial_y_m:={float(execution['initial_y_m'])}",
        f"initial_yaw_deg:={float(execution['initial_yaw_deg'])}",
    ]
    simulator_proc: subprocess.Popen | None = None
    simulator_log = None
    recorder_proc: subprocess.Popen | None = None
    recorder_log = None
    controller_exit = None
    mission_path = run_dir / "planning" / "mission.json"
    bag_path = run_dir / "execution" / "rosbag" / "phase2_execution"
    recorder_name = str(execution.get("recorder_node_name", "phase2_bag_recorder"))
    if "/" in recorder_name or not recorder_name:
        raise ValueError("recorder_node_name must be a simple ROS node name.")
    recorder_fqn = f"/{recorder_name}"
    bag_db3 = None
    evaluation: dict[str, Any] = {}
    try:
        sim_env = dict(env)
        sim_env["GAZEBO_MASTER_URI"] = master_uri
        sim_env["ROS_MASTER_URI"] = master_uri
        simulator_proc, simulator_log = _start_logged(
            launch_command,
            run_dir / "logs" / "gazebo_launch.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        nodes_after_start = _wait_for_gazebo(
            simulator_proc,
            uri=master_uri,
            expected_robot_fqn=expected_robot_fqn,
            root=root,
            env=sim_env,
            overlay_setup=overlay_setup,
            timeout_s=float(execution.get("startup_timeout_s", 45.0)),
        )
        stages["gazebo_startup"] = {
            "status": "PASS",
            "master_uri": master_uri,
            "expected_robot_fqn": expected_robot_fqn,
            "observed_ros_nodes": nodes_after_start,
        }

        record_topics = [
            topics["clock"],
            topics["tf"],
            topics["tf_static"],
            topics["odom"],
            topics["cmd_vel"],
            topics["mission_events"],
            topics["imu"],
        ]
        bag_path.parent.mkdir(parents=True, exist_ok=True)
        if bag_path.exists():
            raise FileExistsError(f"Refusing to overwrite rosbag output: {bag_path}")
        recorder_command = [
            "ros2",
            "bag",
            "record",
            "--node-name",
            recorder_name,
            "-o",
            str(bag_path),
            *record_topics,
        ]
        recorder_proc, recorder_log = _start_logged(
            recorder_command,
            run_dir / "logs" / "rosbag_record.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        nodes_after_recorder = _wait_for_node(
            recorder_proc,
            expected_fqn=recorder_fqn,
            root=root,
            env=sim_env,
            overlay_setup=overlay_setup,
            timeout_s=float(execution.get("recorder_start_timeout_s", 10.0)),
        )
        stages["rosbag_recorder"] = {
            "status": "PASS",
            "node_fqn": recorder_fqn,
            "topics": record_topics,
            "observed_ros_nodes": nodes_after_recorder,
        }

        bag_entry = geometry_model["planner_request_assumptions"]["initial_odom_pose_measured_from_bag"]
        preflight_path = run_dir / "preflight" / "live_preflight.json"
        preflight_path.parent.mkdir(parents=True, exist_ok=True)
        preflight_command = [
            sys.executable,
            str(root / "scripts" / "phase2" / "preflight_no_command.py"),
            "--output",
            str(preflight_path),
            "--task-id",
            str(config["experiment"]["task_id"]),
            "--bag-entry-x-m",
            str(bag_entry["x_m"]),
            "--bag-entry-y-m",
            str(bag_entry["y_m"]),
            "--bag-entry-yaw-rad",
            str(bag_entry["yaw_rad"]),
            "--odom-topic",
            str(topics["odom"]),
            "--clock-topic",
            str(topics["clock"]),
            "--cmd-topic",
            str(topics["cmd_vel"]),
            "--expected-recorder-fqn",
            recorder_fqn,
            "--recorder-liveness-topic",
            str(topics["odom"]),
            "--wall-timeout-s",
            str(preflight_config["wall_timeout_s"]),
            "--minimum-odom-samples",
            str(preflight_config["minimum_odom_samples"]),
            "--minimum-clock-span-s",
            str(preflight_config["minimum_clock_span_s"]),
            "--maximum-position-drift-m",
            str(preflight_config["maximum_quiet_position_drift_m"]),
            "--maximum-yaw-drift-rad",
            str(preflight_config["maximum_quiet_yaw_drift_rad"]),
            "--maximum-entry-error-m",
            str(preflight_config["entry_position_tolerance_m"]),
        ]
        print("[phase2] Running the no-command Odom, clock, TF, and graph preflight.", flush=True)
        _run_logged(
            preflight_command,
            run_dir / "logs" / "preflight.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
            timeout_s=float(preflight_config["wall_timeout_s"]) + 10.0,
        )
        preflight = json.loads(preflight_path.read_text(encoding="utf-8"))
        if preflight.get("status") != "PASS" or not all(preflight.get("gates", {}).values()):
            raise RuntimeError("No-command preflight failed; mission execution remains disarmed.")
        stages["preflight"] = {
            "status": "PASS",
            "output": str(preflight_path),
            "gates": preflight["gates"],
        }

        mission = build_execution_mission(route_data, geometry_model, config, preflight=preflight)
        write_json_new(mission_path, mission)
        mission_sha = sha256_file(mission_path)
        event_path = run_dir / "execution" / "events.jsonl"
        controller_env = dict(sim_env)
        controller_env["GEOZIGZAG_ARTIFACT_ROOT"] = str(run_dir.resolve())
        controller_env["GEOZIGZAG_EXPECTED_ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
        controller_env["GEOZIGZAG_EXPECTED_ROS_LOCALHOST_ONLY"] = "1"
        controller_env["GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI"] = master_uri
        controller_env["GEOZIGZAG_RECORDER_FQN"] = recorder_fqn
        controller_env["GEOZIGZAG_DIFFERENTIAL_DRIVE_FQN"] = expected_robot_fqn
        controller_command = [
            sys.executable,
            str(root / "scripts" / "phase2" / "mission_controller.py"),
            "--mission",
            str(mission_path),
            "--expected-sha256",
            mission_sha,
            "--events-jsonl",
            str(event_path),
            "--expected-recorder-fqn",
            recorder_fqn,
        ]
        print(
            "[phase2] Mission, hash, recorder, and no-command gates are ready. "
            "The controller now requires the exact fresh ARM code before motion.",
            flush=True,
        )
        controller_exit = _run_interactive_controller(
            controller_command,
            run_dir / "logs" / "mission_controller.log",
            env=controller_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        stages["mission_execution"] = {
            "status": "PASS" if controller_exit == 0 else "ABORTED_OR_FAILED",
            "controller_exit_code": controller_exit,
            "mission": str(mission_path),
            "mission_sha256": mission_sha,
            "events": str(event_path),
        }
        time.sleep(float(execution.get("post_mission_record_s", 2.1)))
    finally:
        _stop_process(recorder_proc, recorder_log)
        _stop_process(simulator_proc, simulator_log)

    if bag_path.exists():
        bag_db3 = _db3_for_bag(bag_path)
        analysis_root = run_dir / "analysis"
        analysis_root.mkdir(parents=True, exist_ok=True)
        bag_validation_path = analysis_root / "bag_validation.json"
        validator_env = dict(env)
        validator_command = [
            sys.executable,
            str(root / "scripts" / "phase2" / "validate_execution_bag.py"),
            "--bag",
            str(bag_path),
            "--db3",
            str(bag_db3),
            "--output-json",
            str(bag_validation_path),
        ]
        _run_logged(
            validator_command,
            run_dir / "logs" / "bag_validation.log",
            env=validator_env,
            cwd=root,
            overlay_setup=overlay_setup,
            timeout_s=180.0,
        )
        validation = json.loads(bag_validation_path.read_text(encoding="utf-8"))
        stages["bag_validation"] = {
            "status": (
                "PASS"
                if (
                    validation.get("sqlite_integrity_check") == "ok"
                    and validation.get("required_topics_present") is True
                    and validation.get("required_odom_tf_pair_present") is True
                    and validation.get("clock", {}).get("strictly_monotonic") is True
                    and validation.get("odom", {}).get("header_strictly_monotonic") is True
                )
                else "FAIL"
            ),
            "output": str(bag_validation_path),
            "db3_sha256": validation.get("db3_sha256"),
        }
        if mission_path.exists():
            metrics_dir = analysis_root / "route_comparison"
            analysis_command = [
                sys.executable,
                str(root / "scripts" / "phase2" / "analyze_execution.py"),
                "--mission",
                str(mission_path),
                "--bag",
                str(bag_path),
                "--out",
                str(metrics_dir),
                "--clock-topic",
                str(topics["clock"]),
                "--odom-topic",
                str(topics["odom"]),
                "--cmd-topic",
                str(topics["cmd_vel"]),
                "--events-topic",
                str(topics["mission_events"]),
                "--max-speed-mps",
                str(controller_config["max_linear_speed_mps"]),
                "--coverage-tolerance-m",
                str(controller_config["position_tolerance_m"]),
            ]
            _run_logged(
                analysis_command,
                run_dir / "logs" / "route_analysis.log",
                env=validator_env,
                cwd=root,
                overlay_setup=overlay_setup,
                timeout_s=240.0,
            )
            metrics_path = metrics_dir / "metrics.json"
            metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
            waypoints_pass = metrics.get("waypoint_arrivals", {}).get("complete_ordered_arrival_stream") is True
            complete_pass = (
                metrics.get("mission_complete", {}).get("status") == "observed"
                and metrics.get("mission_complete", {}).get("event_count") == 1
            )
            stop_pass = metrics.get("stop_evidence", {}).get("controller_status") == "settled_stop_verified"
            max_waypoint_error = metrics.get("waypoint_arrival_position_error_raw_m", {}).get("max")
            position_pass = (
                isinstance(max_waypoint_error, (int, float))
                and max_waypoint_error <= float(controller_config["position_tolerance_m"]) + 1e-9
            )
            evaluation = {
                "status": (
                    "PASS"
                    if (
                        stages["bag_validation"]["status"] == "PASS"
                        and controller_exit == 0
                        and waypoints_pass
                        and complete_pass
                        and stop_pass
                        and position_pass
                    )
                    else "FAIL"
                ),
                "metrics": str(metrics_path),
                "waypoints_complete_in_order": waypoints_pass,
                "mission_complete_event": complete_pass,
                "controller_settled_stop": stop_pass,
                "waypoint_position_tolerance": {
                    "maximum_error_m": max_waypoint_error,
                    "limit_m": float(controller_config["position_tolerance_m"]),
                    "pass": position_pass,
                },
                "collision_contact": metrics.get("collision_contact_status"),
            }
            stages["route_evaluation"] = evaluation
    return {
        "controller_exit_code": controller_exit,
        "bag": str(bag_path) if bag_path.exists() else None,
        "bag_db3": str(bag_db3) if bag_db3 else None,
        "evaluation": evaluation,
        "mission": str(mission_path) if mission_path.exists() else None,
    }
