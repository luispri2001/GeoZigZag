#!/usr/bin/env python3
"""Compare a normalized local-metric mission with recorded Gazebo execution.

Reads only the supplied mission JSON and ROS 2 bag topics for clock, odometry,
velocity commands, and optional mission events. It never reads simulator state
or ground truth. Outputs are artifact-local metrics, CSV traces, and a manifest.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import shlex
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any


DEFAULT_CLOCK_TOPIC = "/clock"
DEFAULT_ODOM_TOPIC = "/wildboar_sim/odom"
DEFAULT_CMD_TOPIC = "/wildboar_sim/cmd_vel"
DEFAULT_EVENTS_TOPIC = "/wildboar_sim/mission/events"
ODOM_FRAME = "odom"
BASE_FRAME = "base_link"
ZERO_COMMAND_EPSILON = 1e-4
STOP_LINEAR_LIMIT_MPS = 0.02
STOP_ANGULAR_LIMIT_RADPS = 0.05
STOP_VERIFY_WINDOW_S = 2.0
BACKTRACK_ALLOWANCE_M = 0.05
MAX_ODOM_CLOCK_OFFSET_S = 0.50


class AnalysisError(RuntimeError):
    """Raised when input provenance or required measurements are invalid."""


@dataclass(frozen=True)
class Waypoint:
    index: int
    sequence: int
    x_m: float
    y_m: float
    yaw_rad: float
    action: str
    phase: str


@dataclass(frozen=True)
class RouteSegment:
    index: int
    sequence_start: int
    sequence_end: int
    x0: float
    y0: float
    x1: float
    y1: float
    yaw0: float
    yaw1: float
    phase: str
    action: str
    row_run: int | None
    s0: float
    s1: float


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def sha256_bytes(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()


def finite_number(value: Any, label: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise AnalysisError(f"{label} must be a finite JSON number")
    return float(value)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_phase(phase: str) -> str:
    value = phase.strip().lower()
    if value.startswith("row"):
        return "row"
    if value.startswith("headland"):
        return "headland"
    if value == "entry_connector":
        return "entry_connector"
    return "other"


def pose_yaw_from_quaternion(q: Any) -> float:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    norm2 = x * x + y * y + z * z + w * w
    if not math.isfinite(norm2) or norm2 < 1e-12:
        raise AnalysisError("odometry quaternion is invalid")
    return math.atan2(2.0 * (w * z + x * y), norm2 - 2.0 * (y * y + z * z))


def load_mission(path: Path) -> tuple[dict, list[Waypoint], str, tuple[float, float, float]]:
    resolved = path.resolve(strict=True)
    if not resolved.is_file():
        raise AnalysisError(f"mission is not a regular file: {resolved}")
    raw_bytes = resolved.read_bytes()
    mission_hash = sha256_bytes(raw_bytes)
    try:
        mission = json.loads(raw_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise AnalysisError(f"mission is not valid UTF-8 JSON: {exc}") from exc
    if not isinstance(mission, dict):
        raise AnalysisError("mission root must be a JSON object")
    raw_waypoints = mission.get("waypoints")
    if not isinstance(raw_waypoints, list) or len(raw_waypoints) < 2:
        raise AnalysisError("mission must contain at least two ordered waypoints")

    waypoints = []
    seen_sequences = set()
    previous_sequence = None
    for index, record in enumerate(raw_waypoints):
        if not isinstance(record, dict):
            raise AnalysisError(f"waypoints[{index}] must be an object")
        sequence = record.get("sequence")
        if type(sequence) is not int:
            raise AnalysisError(f"waypoints[{index}].sequence must be an integer")
        if sequence in seen_sequences or (previous_sequence is not None and sequence <= previous_sequence):
            raise AnalysisError("waypoint sequence values must be unique and strictly increasing")
        seen_sequences.add(sequence)
        previous_sequence = sequence
        action, phase = record.get("action"), record.get("phase")
        if not isinstance(action, str) or not action.strip():
            raise AnalysisError(f"waypoints[{index}].action must be a non-empty string")
        if not isinstance(phase, str) or not phase.strip():
            raise AnalysisError(f"waypoints[{index}].phase must be a non-empty string")
        waypoints.append(Waypoint(
            index=index,
            sequence=sequence,
            x_m=finite_number(record.get("x_m"), f"waypoints[{index}].x_m"),
            y_m=finite_number(record.get("y_m"), f"waypoints[{index}].y_m"),
            yaw_rad=finite_number(record.get("yaw_rad"), f"waypoints[{index}].yaw_rad"),
            action=action,
            phase=normalize_phase(phase),
        ))

    entry = mission.get("entry_gate", {})
    if isinstance(entry, dict) and isinstance(entry.get("reference_pose_odom"), dict):
        pose = entry["reference_pose_odom"]
        reference = (
            finite_number(pose.get("x_m"), "entry_gate.reference_pose_odom.x_m"),
            finite_number(pose.get("y_m"), "entry_gate.reference_pose_odom.y_m"),
            finite_number(pose.get("yaw_rad"), "entry_gate.reference_pose_odom.yaw_rad"),
        )
    else:
        first = waypoints[0]
        reference = (first.x_m, first.y_m, first.yaw_rad)
    return mission, waypoints, mission_hash, reference


def build_route_segments(
    waypoints: list[Waypoint],
    translation: tuple[float, float] = (0.0, 0.0),
    entry_pose: tuple[float, float, float] | None = None,
) -> list[RouteSegment]:
    segments = []
    cumulative = 0.0
    previous_phase = None
    row_run = -1
    first = waypoints[0]
    if entry_pose is not None:
        dx = first.x_m - entry_pose[0]
        dy = first.y_m - entry_pose[1]
        length = math.hypot(dx, dy)
        if length > 1e-9:
            segments.append(RouteSegment(
                index=0,
                sequence_start=first.sequence,
                sequence_end=first.sequence,
                x0=entry_pose[0] + translation[0],
                y0=entry_pose[1] + translation[1],
                x1=first.x_m + translation[0],
                y1=first.y_m + translation[1],
                yaw0=entry_pose[2],
                yaw1=first.yaw_rad,
                phase="entry_connector",
                action="entry_connector",
                row_run=None,
                s0=0.0,
                s1=length,
            ))
            cumulative = length
            previous_phase = "entry_connector"
    for index, (first, second) in enumerate(zip(waypoints, waypoints[1:])):
        dx, dy = second.x_m - first.x_m, second.y_m - first.y_m
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        if second.phase == "row" and previous_phase != "row":
            row_run += 1
        current_row_run = row_run if second.phase == "row" else None
        segments.append(RouteSegment(
            index=len(segments),
            sequence_start=first.sequence,
            sequence_end=second.sequence,
            x0=first.x_m + translation[0],
            y0=first.y_m + translation[1],
            x1=second.x_m + translation[0],
            y1=second.y_m + translation[1],
            yaw0=first.yaw_rad,
            yaw1=second.yaw_rad,
            phase=second.phase,
            action=second.action,
            row_run=current_row_run,
            s0=cumulative,
            s1=cumulative + length,
        ))
        cumulative += length
        previous_phase = second.phase
    if not segments:
        raise AnalysisError("mission has no nonzero spatial segments")
    return segments


def route_length_by_phase(segments: list[RouteSegment]) -> dict[str, float]:
    output: dict[str, float] = {}
    for segment in segments:
        output[segment.phase] = output.get(segment.phase, 0.0) + segment.s1 - segment.s0
    output["total_spatial"] = sum(value for key, value in output.items() if key != "total_spatial")
    return output


def discover_db3_files(path: Path) -> list[Path]:
    if path.is_file() and path.suffix == ".db3":
        return [path.resolve()]
    if not path.is_dir():
        raise AnalysisError(f"bag path must be a rosbag directory or .db3 file: {path}")
    files = sorted(path.rglob("*.db3"))
    if not files:
        raise AnalysisError(f"no .db3 files found under bag path: {path}")
    return files


def map_receive_time_to_sim(receive_ns: int, clock_receive_ns: list[int], clock_sim_ns: list[int]) -> float:
    if len(clock_receive_ns) < 2:
        raise AnalysisError("at least two /clock samples are required to map unstamped topics")
    index = bisect.bisect_right(clock_receive_ns, receive_ns)
    if index <= 0:
        return clock_sim_ns[0] / 1e9
    if index >= len(clock_receive_ns):
        return clock_sim_ns[-1] / 1e9
    t0, t1 = clock_receive_ns[index - 1], clock_receive_ns[index]
    s0, s1 = clock_sim_ns[index - 1], clock_sim_ns[index]
    fraction = (receive_ns - t0) / max(1, t1 - t0)
    return (s0 + fraction * (s1 - s0)) / 1e9


def read_bag(path: Path, clock_topic: str, odom_topic: str, cmd_topic: str, events_topic: str) -> dict:
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except Exception as exc:
        raise AnalysisError("ROS 2 Humble Python rosbag dependencies are unavailable; source /opt/ros/humble/setup.bash") from exc

    reader = rosbag2_py.SequentialReader()
    storage_uri = str(path.resolve())
    reader.open(
        rosbag2_py.StorageOptions(uri=storage_uri, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    topic_counts: dict[str, int] = {topic: 0 for topic in topic_types}
    needed = {clock_topic, odom_topic, cmd_topic, events_topic}
    missing_core = {clock_topic, odom_topic, cmd_topic} - set(topic_types)
    if missing_core:
        raise AnalysisError(f"bag is missing required topics: {sorted(missing_core)}")

    classes = {topic: get_message(topic_types[topic]) for topic in needed if topic in topic_types}
    clock_rows = []
    odom_rows = []
    cmd_rows = []
    event_rows = []
    while reader.has_next():
        topic, serialized, receive_ns = reader.read_next()
        topic_counts[topic] = topic_counts.get(topic, 0) + 1
        if topic not in needed or topic not in classes:
            continue
        msg = deserialize_message(serialized, classes[topic])
        receive_ns = int(receive_ns)
        if topic == clock_topic:
            clock = msg.clock
            clock_ns = int(clock.sec) * 1_000_000_000 + int(clock.nanosec)
            clock_rows.append({"receive_ns": receive_ns, "sim_ns": clock_ns})
        elif topic == odom_topic:
            position = msg.pose.pose.position
            twist = msg.twist.twist
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            odom_rows.append({
                "sim_ns": stamp_ns,
                "receive_ns": receive_ns,
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,
                "x_m": float(position.x),
                "y_m": float(position.y),
                "yaw_rad": pose_yaw_from_quaternion(msg.pose.pose.orientation),
                "linear_x_mps": float(twist.linear.x),
                "angular_z_radps": float(twist.angular.z),
            })
        elif topic == cmd_topic:
            cmd_rows.append({"receive_ns": receive_ns, "linear_x_mps": float(msg.linear.x), "angular_z_radps": float(msg.angular.z)})
        elif topic == events_topic:
            text = str(msg.data)
            try:
                payload = json.loads(text)
            except json.JSONDecodeError:
                payload = {"raw": text}
            event_rows.append({"receive_ns": receive_ns, "payload": payload})

    clock_rows.sort(key=lambda row: row["receive_ns"])
    clock_receive_ns, clock_sim_ns = [], []
    for row in clock_rows:
        if clock_receive_ns and row["receive_ns"] == clock_receive_ns[-1]:
            # Keep the latest value at a duplicate bag receive stamp.
            clock_sim_ns[-1] = row["sim_ns"]
        else:
            clock_receive_ns.append(row["receive_ns"])
            clock_sim_ns.append(row["sim_ns"])
    if len(clock_sim_ns) >= 2 and any(b < a for a, b in zip(clock_sim_ns, clock_sim_ns[1:])):
        clock_monotonic = False
    else:
        clock_monotonic = len(clock_sim_ns) >= 2
    if clock_monotonic:
        for row in cmd_rows:
            row["sim_time_s"] = map_receive_time_to_sim(row["receive_ns"], clock_receive_ns, clock_sim_ns)
        for row in event_rows:
            row["sim_time_s"] = event_sim_time(row["payload"])
            if row["sim_time_s"] is None:
                row["sim_time_s"] = map_receive_time_to_sim(row["receive_ns"], clock_receive_ns, clock_sim_ns)
        for row in odom_rows:
            mapped_s = map_receive_time_to_sim(row["receive_ns"], clock_receive_ns, clock_sim_ns)
            row["clock_mapped_sim_time_s"] = mapped_s
            row["header_vs_clock_receive_offset_s"] = row["sim_ns"] / 1e9 - mapped_s
    return {
        "topic_types": topic_types,
        "topic_counts": topic_counts,
        "clock_rows": clock_rows,
        "clock_receive_ns": clock_receive_ns,
        "clock_sim_ns": clock_sim_ns,
        "clock_monotonic": clock_monotonic,
        "clock_plateau_count": sum(b == a for a, b in zip(clock_sim_ns, clock_sim_ns[1:])),
        "odom_rows": odom_rows,
        "cmd_rows": sorted(cmd_rows, key=lambda row: row["receive_ns"]),
        "event_rows": sorted(event_rows, key=lambda row: row["receive_ns"]),
        "events_topic_present": events_topic in topic_types,
    }


def validate_odom_receive_order(odom_rows: list[dict], max_clock_offset_s: float) -> dict:
    """Reject duplicate/backward Odom headers and stale clock-aligned samples before sorting."""
    if not odom_rows:
        raise AnalysisError("bag contains no odometry messages")
    for index in range(1, len(odom_rows)):
        previous_stamp = odom_rows[index - 1]["sim_ns"]
        current_stamp = odom_rows[index]["sim_ns"]
        if current_stamp <= previous_stamp:
            kind = "duplicate" if current_stamp == previous_stamp else "non-monotone"
            raise AnalysisError(
                f"Odom receive-order header stamps are {kind} at message index {index}; "
                "refusing to sort or use an ambiguous stream"
            )
    finite_fields = ("x_m", "y_m", "yaw_rad", "linear_x_mps", "angular_z_radps", "header_vs_clock_receive_offset_s")
    for index, row in enumerate(odom_rows):
        if any(not math.isfinite(float(row[field])) for field in finite_fields):
            raise AnalysisError(f"Odom contains non-finite pose/twist/time data at receive-order index {index}")
    offsets = [row["header_vs_clock_receive_offset_s"] for row in odom_rows]
    stale = [(index, offset) for index, offset in enumerate(offsets) if abs(offset) > max_clock_offset_s]
    if stale:
        index, offset = max(stale, key=lambda pair: abs(pair[1]))
        raise AnalysisError(
            f"stale/misaligned Odom: header-vs-/clock receive offset {offset:.6f}s "
            f"at receive-order index {index} exceeds {max_clock_offset_s:.6f}s"
        )
    return {
        "receive_order_header_stamps_strictly_increasing": True,
        "max_abs_header_vs_clock_receive_offset_s": max((abs(value) for value in offsets), default=None),
        "max_allowed_abs_clock_offset_s": max_clock_offset_s,
        "header_vs_clock_receive_offset_s": summarize_errors(offsets),
    }


def event_sim_time(payload: Any) -> float | None:
    if not isinstance(payload, dict):
        return None
    for key in ("sim_time_s", "sim_time", "time_s"):
        value = payload.get(key)
        if type(value) in (float, int) and math.isfinite(float(value)):
            return float(value)
    for key in ("sim_stamp_ns", "stamp_ns", "timestamp_ns"):
        value = payload.get(key)
        if type(value) is int and value >= 0:
            return value / 1e9
    stamp = payload.get("stamp")
    if isinstance(stamp, dict) and type(stamp.get("sec")) is int and type(stamp.get("nanosec")) is int:
        return (stamp["sec"] * 1_000_000_000 + stamp["nanosec"]) / 1e9
    return None


def interpolate_pose(odom_rows: list[dict], sim_time_s: float) -> dict | None:
    if not odom_rows:
        return None
    stamps = [row["sim_ns"] / 1e9 for row in odom_rows]
    index = bisect.bisect_left(stamps, sim_time_s)
    if index <= 0:
        return dict(odom_rows[0])
    if index >= len(odom_rows):
        return dict(odom_rows[-1])
    a, b = odom_rows[index - 1], odom_rows[index]
    ta, tb = a["sim_ns"] / 1e9, b["sim_ns"] / 1e9
    fraction = (sim_time_s - ta) / max(1e-12, tb - ta)
    result = dict(a)
    result["sim_ns"] = int(round(sim_time_s * 1e9))
    for key in ("x_m", "y_m", "linear_x_mps", "angular_z_radps"):
        result[key] = a[key] + fraction * (b[key] - a[key])
    result["yaw_rad"] = wrap_angle(a["yaw_rad"] + fraction * wrap_angle(b["yaw_rad"] - a["yaw_rad"]))
    result["frame_id"] = a["frame_id"] if fraction < 0.5 else b["frame_id"]
    result["child_frame_id"] = a["child_frame_id"] if fraction < 0.5 else b["child_frame_id"]
    return result


def classify_event(payload: Any) -> tuple[str, int | None]:
    if not isinstance(payload, dict):
        return "", None
    name = str(payload.get("event", payload.get("type", payload.get("label", "")))).strip().lower()
    sequence = payload.get("waypoint_sequence", payload.get("sequence"))
    if sequence is None and isinstance(payload.get("waypoint"), dict):
        sequence = payload["waypoint"].get("sequence")
    if type(sequence) is not int:
        sequence = None
    return name, sequence


def event_actual_pose(payload: Any) -> tuple[float, float, float] | None:
    if not isinstance(payload, dict):
        return None
    pose = payload.get("actual_pose", payload.get("pose"))
    if not isinstance(pose, dict):
        return None
    try:
        return (
            finite_number(pose.get("x_m"), "event.actual_pose.x_m"),
            finite_number(pose.get("y_m"), "event.actual_pose.y_m"),
            finite_number(pose.get("yaw_rad"), "event.actual_pose.yaw_rad"),
        )
    except AnalysisError:
        return None


def select_execution_window(bag: dict, waypoints: list[Waypoint]) -> dict:
    events = bag["event_rows"]
    starts = []
    terminal_events = []
    mission_complete_events = []
    waypoint_events = []
    for row in events:
        name, sequence = classify_event(row["payload"])
        t = row.get("sim_time_s")
        if t is None:
            continue
        event_record = {"sim_time_s": float(t), "name": name, "payload": row["payload"]}
        if name == "mission_start":
            starts.append(float(t))
        if name in {"mission_complete", "mission_abort", "mission_failed"}:
            terminal_events.append(event_record)
        if name == "mission_complete":
            mission_complete_events.append(event_record)
        if name == "waypoint_reached":
            waypoint_events.append({
                "sim_time_s": float(t), "sequence": sequence, "name": name, "payload": row["payload"]
            })

    moving = [row for row in bag["cmd_rows"] if row.get("sim_time_s") is not None and (abs(row["linear_x_mps"]) > ZERO_COMMAND_EPSILON or abs(row["angular_z_radps"]) > ZERO_COMMAND_EPSILON)]
    start = min(starts) if starts else (moving[0]["sim_time_s"] if moving else None)
    relevant_terminals = [event for event in terminal_events if start is not None and event["sim_time_s"] >= start]
    end = min(event["sim_time_s"] for event in relevant_terminals) if relevant_terminals else (moving[-1]["sim_time_s"] if moving else None)
    if start is None or end is None or end < start:
        raise AnalysisError("could not establish execution time window from mission events or nonzero cmd_vel")
    source = "mission_events" if starts and relevant_terminals else ("mission_start_plus_cmd_vel_end" if starts else "inferred_from_cmd_vel")
    waypoint_events = [event for event in waypoint_events if start <= event["sim_time_s"] <= end]
    mission_complete_events = [event for event in mission_complete_events if start <= event["sim_time_s"] <= end]
    relevant_terminals = [event for event in relevant_terminals if start <= event["sim_time_s"] <= end]
    return {
        "start_time_s": float(start),
        "end_time_s": float(end),
        "duration_s": float(end - start),
        "source": source,
        "waypoint_events": waypoint_events,
        "mission_complete_events": mission_complete_events,
        "terminal_events": relevant_terminals,
        "mission_start_event_available": bool(starts),
        "mission_end_event_available": bool(terminal_events),
    }


def clip_odom_window(odom_rows: list[dict], start_s: float, end_s: float) -> list[dict]:
    selected = [row for row in odom_rows if start_s <= row["sim_ns"] / 1e9 <= end_s]
    first = interpolate_pose(odom_rows, start_s)
    last = interpolate_pose(odom_rows, end_s)
    if first is not None and (not selected or first["sim_ns"] < selected[0]["sim_ns"]):
        selected.insert(0, first)
    if last is not None and (not selected or last["sim_ns"] > selected[-1]["sim_ns"]):
        selected.append(last)
    return selected


def project_pose_to_segment(x: float, y: float, segment: RouteSegment) -> dict:
    dx, dy = segment.x1 - segment.x0, segment.y1 - segment.y0
    length2 = dx * dx + dy * dy
    length = math.sqrt(length2)
    along_track_unclamped = ((x - segment.x0) * dx + (y - segment.y0) * dy) / length
    fraction = min(1.0, max(0.0, along_track_unclamped / length))
    rx, ry = segment.x0 + fraction * dx, segment.y0 + fraction * dy
    ex, ey = x - rx, y - ry
    lateral_cross = (dx * ey - dy * ex) / length
    overshoot_before = max(0.0, -along_track_unclamped)
    overshoot_after = max(0.0, along_track_unclamped - length)
    endpoint_overshoot = max(overshoot_before, overshoot_after)
    segment_error = math.hypot(lateral_cross, endpoint_overshoot)
    route_s = segment.s0 + fraction * length
    yaw_error_target = wrap_angle(segment.yaw1 - segment.yaw0)
    ref_yaw = wrap_angle(segment.yaw0 + fraction * yaw_error_target)
    return {
        "route_s_m": route_s,
        "route_fraction": fraction,
        "reference_x_m": rx,
        "reference_y_m": ry,
        "reference_yaw_rad": ref_yaw,
        "cross_track_signed_m": lateral_cross,
        "cross_track_abs_m": segment_error,
        "finite_segment_error_m": segment_error,
        "endpoint_overshoot_before_m": overshoot_before,
        "endpoint_overshoot_after_m": overshoot_after,
        "endpoint_overshoot_m": endpoint_overshoot,
        "position_distance_m": segment_error,
        "segment_index": segment.index,
        "sequence_start": segment.sequence_start,
        "sequence_end": segment.sequence_end,
        "phase": segment.phase,
        "row_run": segment.row_run,
    }


def project_trace(odom_rows: list[dict], segments: list[RouteSegment], max_speed_mps: float) -> list[dict]:
    trace = []
    previous_s = segments[0].s0
    previous_segment_index = segments[0].index
    previous_time = None
    for pose in odom_rows:
        sim_time = pose["sim_ns"] / 1e9
        dt = 0.0 if previous_time is None else max(0.0, sim_time - previous_time)
        lookahead = max(0.20, max_speed_mps * dt * 4.0 + 0.05)
        eligible = [segment for segment in segments
                    if segment.s1 >= previous_s - BACKTRACK_ALLOWANCE_M
                    and segment.s0 <= previous_s + lookahead
                    and segment.index >= max(0, previous_segment_index - 1)]
        if not eligible:
            eligible = [segment for segment in segments if segment.s1 >= previous_s - BACKTRACK_ALLOWANCE_M]
        if not eligible:
            eligible = [segments[-1]]
        projected = [(project_pose_to_segment(pose["x_m"], pose["y_m"], segment), segment) for segment in eligible]
        projection, selected_segment = min(
            projected,
            key=lambda item: (item[0]["position_distance_m"], abs(item[0]["route_s_m"] - previous_s), item[1].index),
        )
        previous_s = max(previous_s, projection["route_s_m"])
        previous_segment_index = selected_segment.index
        heading_error = wrap_angle(pose["yaw_rad"] - projection["reference_yaw_rad"])
        trace.append({
            "sim_time_s": sim_time,
            "x_m": pose["x_m"],
            "y_m": pose["y_m"],
            "yaw_rad": pose["yaw_rad"],
            "linear_x_mps": pose["linear_x_mps"],
            "angular_z_radps": pose["angular_z_radps"],
            "heading_error_rad": heading_error,
            "heading_error_abs_rad": abs(heading_error),
            **projection,
        })
        previous_time = sim_time
    return trace


def summarize_errors(values: list[float]) -> dict:
    if not values:
        return {"count": 0, "mean": None, "rmse": None, "p95": None, "max": None}
    absolute = [abs(float(value)) for value in values]
    ordered = sorted(absolute)
    p95_index = max(0, min(len(ordered) - 1, math.ceil(0.95 * len(ordered)) - 1))
    return {
        "count": len(values),
        "signed_mean": statistics.fmean(values),
        "mean": statistics.fmean(absolute),
        "rmse": math.sqrt(statistics.fmean(value * value for value in values)),
        "p95": ordered[p95_index],
        "max": ordered[-1],
    }


def phase_metrics(trace: list[dict]) -> dict:
    output = {}
    phases = list(dict.fromkeys(["row", "headland", *(row["phase"] for row in trace)]))
    for phase in phases:
        subset = [row for row in trace if row["phase"] == phase]
        output[phase] = {
            "sample_count": len(subset),
            "cross_track_m": summarize_errors([row["finite_segment_error_m"] for row in subset]),
            "lateral_cross_track_m": summarize_errors([row["cross_track_signed_m"] for row in subset]),
            "endpoint_overshoot_m": summarize_errors([row["endpoint_overshoot_m"] for row in subset]),
            "heading_error_rad": summarize_errors([row["heading_error_rad"] for row in subset]),
        }
    row_runs = sorted({row["row_run"] for row in trace if row["phase"] == "row" and row["row_run"] is not None})
    output["rows"] = []
    for row_run in row_runs:
        subset = [row for row in trace if row["row_run"] == row_run]
        output["rows"].append({
            "row_run_index": row_run,
            "sample_count": len(subset),
            "route_interval_m": [min(row["route_s_m"] for row in subset), max(row["route_s_m"] for row in subset)] if subset else None,
            "cross_track_m": summarize_errors([row["finite_segment_error_m"] for row in subset]),
            "lateral_cross_track_m": summarize_errors([row["cross_track_signed_m"] for row in subset]),
            "endpoint_overshoot_m": summarize_errors([row["endpoint_overshoot_m"] for row in subset]),
            "heading_error_rad": summarize_errors([row["heading_error_rad"] for row in subset]),
        })
    return output


def compute_row_coverage(trace: list[dict], segments: list[RouteSegment], bin_m: float, tolerance_m: float | None) -> dict:
    rows = {}
    for segment in segments:
        if segment.phase != "row" or segment.row_run is None:
            continue
        record = rows.setdefault(segment.row_run, {
            "start_s": segment.s0, "end_s": segment.s1, "end_segment_index": segment.index
        })
        record["start_s"] = min(record["start_s"], segment.s0)
        if segment.s1 >= record["end_s"]:
            record["end_s"] = segment.s1
            record["end_segment_index"] = segment.index
    output = []
    for row_run, extent in sorted(rows.items()):
        length = max(0.0, extent["end_s"] - extent["start_s"])
        n_bins = max(1, int(math.ceil(length / bin_m)))
        if tolerance_m is None or tolerance_m <= 0.0:
            output.append({"row_run_index": row_run, "planned_row_length_m": length, "covered_bin_count": None, "total_bin_count": n_bins, "route_station_coverage_fraction": None, "status": "not_computed_no_predeclared_lateral_tolerance"})
            continue
        covered = set()
        for sample in trace:
            if sample["row_run"] != row_run or sample["phase"] != "row":
                continue
            if sample["cross_track_abs_m"] > tolerance_m:
                continue
            if sample["segment_index"] == extent["end_segment_index"] and sample["endpoint_overshoot_after_m"] > 0.0:
                continue
            offset = min(max(0.0, sample["route_s_m"] - extent["start_s"]), max(0.0, length - 1e-12))
            covered.add(min(n_bins - 1, int(offset / bin_m)))
        output.append({
            "row_run_index": row_run,
            "planned_row_length_m": length,
            "covered_bin_count": len(covered),
            "total_bin_count": n_bins,
            "route_station_coverage_fraction": len(covered) / n_bins,
            "status": "computed_from_monotone_odom_route_projection",
            "lateral_tolerance_m": tolerance_m,
            "along_track_bin_m": bin_m,
        })
    return {"method": "route-station bins visited by Odom samples within the predeclared finite-segment error tolerance; terminal bins are not credited for samples beyond the row endpoint; this is path coverage, not crop-area coverage", "rows": output}


def summarize_waypoint_events(events: list[dict], waypoints: list[Waypoint], odom_rows: list[dict], start_s: float, translation: tuple[float, float]) -> dict:
    sequence_map = {waypoint.sequence: waypoint for waypoint in waypoints}
    expected_sequences = [waypoint.sequence for waypoint in waypoints]
    expected_index = 0
    seen_sequences = set()
    arrival_rows = []
    accepted_rows = []
    violations = []
    for event in events:
        sequence = event["sequence"]
        waypoint = sequence_map.get(sequence)
        accepted = False
        rejection_reason = None
        if sequence is None:
            rejection_reason = "missing_waypoint_sequence"
        elif waypoint is None:
            rejection_reason = "sequence_not_in_mission"
        elif sequence in seen_sequences:
            rejection_reason = "duplicate_sequence"
        else:
            seen_sequences.add(sequence)
            if expected_index >= len(expected_sequences):
                rejection_reason = "arrival_after_all_waypoints"
            elif sequence != expected_sequences[expected_index]:
                rejection_reason = f"out_of_order_expected_{expected_sequences[expected_index]}"
            else:
                accepted = True
                expected_index += 1
        if rejection_reason is not None:
            violations.append({"sim_time_s": event["sim_time_s"], "sequence": sequence, "reason": rejection_reason})
        if waypoint is None:
            arrival_rows.append({
                "event_time_s": event["sim_time_s"],
                "elapsed_from_execution_start_s": event["sim_time_s"] - start_s,
                "waypoint_sequence": sequence,
                "event_name": event["name"],
                "accepted_for_completion": False,
                "rejection_reason": rejection_reason,
                "raw_position_error_m": None,
                "start_offset_adjusted_position_error_m": None,
                "wrapped_yaw_error_rad": None,
            })
            continue
        payload = event["payload"]
        actual = event_actual_pose(payload)
        pose_source = "mission_event"
        if actual is None:
            odom_pose = interpolate_pose(odom_rows, event["sim_time_s"])
            if odom_pose is None:
                continue
            actual = (odom_pose["x_m"], odom_pose["y_m"], odom_pose["yaw_rad"])
            pose_source = "interpolated_odom_at_event_time"
        target_x, target_y = waypoint.x_m, waypoint.y_m
        position_error = math.hypot(actual[0] - target_x, actual[1] - target_y)
        adjusted_error = math.hypot(actual[0] - (target_x + translation[0]), actual[1] - (target_y + translation[1]))
        yaw_error = wrap_angle(actual[2] - waypoint.yaw_rad)
        arrival_rows.append({
            "event_time_s": event["sim_time_s"],
            "elapsed_from_execution_start_s": event["sim_time_s"] - start_s,
            "waypoint_sequence": waypoint.sequence,
            "waypoint_index": waypoint.index,
            "event_name": event["name"],
            "accepted_for_completion": accepted,
            "rejection_reason": rejection_reason,
            "action": waypoint.action,
            "phase": waypoint.phase,
            "target_x_m": waypoint.x_m,
            "target_y_m": waypoint.y_m,
            "target_yaw_rad": waypoint.yaw_rad,
            "actual_x_m": actual[0],
            "actual_y_m": actual[1],
            "actual_yaw_rad": actual[2],
            "pose_source": pose_source,
            "raw_position_error_m": position_error,
            "start_offset_adjusted_position_error_m": adjusted_error,
            "wrapped_yaw_error_rad": yaw_error,
        })
        if accepted:
            accepted_rows.append(arrival_rows[-1])
    accepted_sequences = [row["waypoint_sequence"] for row in accepted_rows]
    complete_ordered_stream = accepted_sequences == expected_sequences and not violations
    return {
        "status": "valid_ordered_stream" if complete_ordered_stream else ("order_or_uniqueness_violation" if violations else ("incomplete_ordered_stream" if arrival_rows else "no_recognized_waypoint_events")),
        "arrival_event_count": len(arrival_rows),
        "accepted_unique_ordered_arrivals": len(accepted_rows),
        "total_waypoints": len(waypoints),
        "waypoint_event_completion_fraction": len(accepted_rows) / len(waypoints),
        "arrival_sequence_strictly_increasing": None if not arrival_rows else not violations,
        "complete_ordered_arrival_stream": complete_ordered_stream,
        "order_or_uniqueness_violations": violations,
        "accepted_rows": accepted_rows,
        "rows": arrival_rows,
    }


def _summarize_bag_stop_evidence(bag: dict, window: dict) -> dict:
    commands = [row for row in bag["cmd_rows"] if window["start_time_s"] <= row.get("sim_time_s", -math.inf) <= window["end_time_s"] + STOP_VERIFY_WINDOW_S]
    if not commands:
        return {"status": "unavailable_no_cmd_vel_in_execution_window"}
    moving_indices = [i for i, row in enumerate(commands) if abs(row["linear_x_mps"]) > ZERO_COMMAND_EPSILON or abs(row["angular_z_radps"]) > ZERO_COMMAND_EPSILON]
    if not moving_indices:
        return {"status": "no_nonzero_cmd_vel_observed"}
    last_motion_index = moving_indices[-1]
    last_motion_time = commands[last_motion_index]["sim_time_s"]
    final_zero = None
    for row in commands[last_motion_index + 1:]:
        if abs(row["linear_x_mps"]) <= ZERO_COMMAND_EPSILON and abs(row["angular_z_radps"]) <= ZERO_COMMAND_EPSILON:
            final_zero = row["sim_time_s"]
            break
    if final_zero is None:
        return {"status": "no_zero_cmd_after_last_motion", "last_nonzero_command_time_s": last_motion_time}
    stop_window_end = final_zero + STOP_VERIFY_WINDOW_S
    odom = [row for row in bag["odom_rows"] if final_zero <= row["sim_ns"] / 1e9 <= stop_window_end]
    odom_duration = (max(row["sim_ns"] for row in odom) - min(row["sim_ns"] for row in odom)) / 1e9 if len(odom) >= 2 else 0.0
    max_linear = max((abs(row["linear_x_mps"]) for row in odom), default=None)
    max_angular = max((abs(row["angular_z_radps"]) for row in odom), default=None)
    verified = odom_duration >= STOP_VERIFY_WINDOW_S and max_linear is not None and max_angular is not None and max_linear <= STOP_LINEAR_LIMIT_MPS and max_angular <= STOP_ANGULAR_LIMIT_RADPS
    return {
        "status": "settled_stop_verified" if verified else "stop_evidence_incomplete_or_moving",
        "last_nonzero_command_time_s": last_motion_time,
        "first_zero_command_after_last_motion_time_s": final_zero,
        "zero_cmd_observed": True,
        "required_odom_settle_window_s": STOP_VERIFY_WINDOW_S,
        "observed_odom_settle_window_s": odom_duration,
        "odom_samples_in_settle_window": len(odom),
        "max_abs_odom_linear_x_mps": max_linear,
        "max_abs_odom_angular_z_radps": max_angular,
        "linear_threshold_mps": STOP_LINEAR_LIMIT_MPS,
        "angular_threshold_radps": STOP_ANGULAR_LIMIT_RADPS,
    }


def summarize_stop_evidence(bag: dict, window: dict) -> dict:
    bag_evidence = _summarize_bag_stop_evidence(bag, window)
    bag_status = bag_evidence.get("status")
    controller_event = None
    for event in window.get("terminal_events", []):
        if event.get("name") not in {"mission_complete", "mission_abort", "mission_failed"}:
            continue
        payload = event.get("payload")
        if not isinstance(payload, dict):
            continue
        verification = payload.get("stop_verification")
        if (payload.get("settled_stop_verified") is True
                and isinstance(verification, dict)
                and verification.get("verified") is True):
            controller_event = event
            break

    bag_evidence["bag_status"] = bag_status
    if controller_event is not None:
        bag_evidence["controller_status"] = "settled_stop_verified"
        bag_evidence["controller_terminal_event"] = {
            "name": controller_event.get("name"),
            "sim_time_s": controller_event.get("sim_time_s"),
            "stop_verification": controller_event["payload"]["stop_verification"],
        }
        if bag_status == "settled_stop_verified":
            bag_evidence["status"] = "settled_stop_verified"
            bag_evidence["source"] = "controller_event_and_rosbag_cmd_odom"
        else:
            bag_evidence["status"] = "controller_settled_stop_verified"
            bag_evidence["source"] = "controller_event_with_independent_bag_status"
        return bag_evidence

    bag_evidence["controller_status"] = "not_verified"
    bag_evidence["source"] = "rosbag_cmd_odom"
    return bag_evidence


def make_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        path.write_text("\n", encoding="utf-8")
        return
    fields = list(rows[0].keys())
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def bag_file_hashes(db3_files: list[Path]) -> dict[str, str]:
    return {str(path): sha256_file(path) for path in db3_files}


def run_analysis(args: argparse.Namespace) -> dict:
    mission_path = Path(args.mission).resolve(strict=True)
    bag_path = Path(args.bag).resolve(strict=True)
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    mission, waypoints, mission_hash, start_reference = load_mission(mission_path)
    db3_files = discover_db3_files(bag_path)
    bag = read_bag(bag_path, args.clock_topic, args.odom_topic, args.cmd_topic, args.events_topic)
    if not bag["clock_monotonic"]:
        raise AnalysisError("/clock is missing, too sparse, or non-monotonic; cannot compare unstamped topics safely")
    odom_validation = validate_odom_receive_order(bag["odom_rows"], args.max_odom_clock_offset_s)
    wrong_frames = [row for row in bag["odom_rows"] if row["frame_id"] != ODOM_FRAME or row["child_frame_id"] != BASE_FRAME]
    if wrong_frames:
        raise AnalysisError(f"odometry frame contract mismatch in {len(wrong_frames)} messages; expected odom/base_link")

    window = select_execution_window(bag, waypoints)
    odom_window = clip_odom_window(bag["odom_rows"], window["start_time_s"], window["end_time_s"])
    if len(odom_window) < 2:
        raise AnalysisError("execution window contains fewer than two odometry poses")
    actual_start = odom_window[0]
    delta = (actual_start["x_m"] - start_reference[0], actual_start["y_m"] - start_reference[1])
    yaw_delta = wrap_angle(actual_start["yaw_rad"] - start_reference[2])

    entry = mission.get("entry_gate", {})
    has_entry_reference = isinstance(entry, dict) and isinstance(entry.get("reference_pose_odom"), dict)
    entry_pose = start_reference if has_entry_reference else None
    raw_segments = build_route_segments(waypoints, entry_pose=entry_pose)
    adjusted_segments = build_route_segments(waypoints, delta, entry_pose=entry_pose)
    raw_trace = project_trace(odom_window, raw_segments, args.max_speed_mps)
    adjusted_trace = project_trace(odom_window, adjusted_segments, args.max_speed_mps)
    raw_metrics = phase_metrics(raw_trace)
    adjusted_metrics = phase_metrics(adjusted_trace)

    tolerance = args.coverage_tolerance_m
    if tolerance is None:
        tolerance = mission.get("acceptance", {}).get("cross_track_limit_m") if isinstance(mission.get("acceptance"), dict) else None
    if tolerance is not None:
        tolerance = finite_number(tolerance, "coverage_tolerance_m")
    row_coverage = compute_row_coverage(raw_trace, raw_segments, args.coverage_bin_m, tolerance)

    actual_distance = sum(math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]) for a, b in zip(odom_window, odom_window[1:]))
    raw_planned = route_length_by_phase(raw_segments)
    adjusted_planned = route_length_by_phase(adjusted_segments)
    waypoint_events = window["waypoint_events"]
    waypoint_result = summarize_waypoint_events(waypoint_events, waypoints, bag["odom_rows"], window["start_time_s"], delta) if bag["events_topic_present"] else {
        "status": "unavailable_events_topic_missing", "arrival_event_count": 0,
        "accepted_unique_ordered_arrivals": 0, "total_waypoints": len(waypoints),
        "waypoint_event_completion_fraction": None, "arrival_sequence_strictly_increasing": None,
        "complete_ordered_arrival_stream": None, "order_or_uniqueness_violations": [],
        "accepted_rows": [], "rows": [],
    }

    event_names = [classify_event(row["payload"])[0] for row in bag["event_rows"]]
    mission_stop_events = [name for name in event_names if name in {"mission_complete", "mission_abort", "mission_failed"}]
    mission_complete = {
        "status": "unavailable_events_topic_missing" if not bag["events_topic_present"] else ("observed" if window["mission_complete_events"] else "not_observed"),
        "event_count": len(window["mission_complete_events"]),
        "events": window["mission_complete_events"],
    }
    stop_evidence = summarize_stop_evidence(bag, window)
    raw_arrival_errors = [row["raw_position_error_m"] for row in waypoint_result["accepted_rows"]]
    adjusted_arrival_errors = [row["start_offset_adjusted_position_error_m"] for row in waypoint_result["accepted_rows"]]
    metrics = {
        "task_id": "GZP2-NOM-PLAN-EXEC-003F",
        "classification": mission.get("classification", "provisional_simulation_only"),
        "analysis_method": "ordered monotone projection of receive-order-validated Odom poses onto finite route segments, including the entry-gate connector; phase labels are normalized; no simulator state or ground truth",
        "mission": {
            "path": str(mission_path), "sha256": mission_hash,
            "waypoint_count": len(waypoints), "sequence_values": [waypoint.sequence for waypoint in waypoints],
            "phase_normalization": "row* -> row; headland* -> headland; entry_connector -> entry_connector; all other phase labels -> other",
            "phase_waypoint_counts": {phase: sum(waypoint.phase == phase for waypoint in waypoints) for phase in ("row", "headland", "entry_connector", "other")},
        },
        "bag": {
            "path": str(bag_path), "db3_files": [str(path) for path in db3_files],
            "topic_types": bag["topic_types"], "topic_counts": bag["topic_counts"],
            "events_topic": args.events_topic, "events_topic_present": bag["events_topic_present"],
            "required_topic_coverage": {topic: topic in bag["topic_types"] for topic in (args.clock_topic, args.odom_topic, args.cmd_topic, args.events_topic)},
            "clock_monotonic": bag["clock_monotonic"],
            "clock_plateau_count": bag["clock_plateau_count"],
            "odom_message_count": len(bag["odom_rows"]),
            "odom_stream_validation": odom_validation,
            "cmd_message_count": len(bag["cmd_rows"]),
            "mission_event_message_count": len(bag["event_rows"]),
            "odom_header_vs_clock_receive_offset_s": odom_validation["header_vs_clock_receive_offset_s"],
        },
        "execution_window": window,
        "start_discrepancy": {
            "reference_pose_odom": {"x_m": start_reference[0], "y_m": start_reference[1], "yaw_rad": start_reference[2]},
            "first_recorded_pose_odom": {"x_m": actual_start["x_m"], "y_m": actual_start["y_m"], "yaw_rad": actual_start["yaw_rad"]},
            "translation_delta_to_apply_to_planned_route_m": {"x_m": delta[0], "y_m": delta[1]},
            "position_error_m": math.hypot(*delta), "wrapped_yaw_error_rad": yaw_delta,
            "adjustment_definition": "translation-only subtracting the start position discrepancy; yaw is not rotated or corrected",
        },
        "planned_distance_m": raw_planned,
        "odom_travel_distance_m": actual_distance,
        "distance_difference_m": actual_distance - raw_planned["total_spatial"],
        "planned_distance_after_start_translation_m": adjusted_planned,
        "tracking_raw": raw_metrics,
        "tracking_start_offset_adjusted_translation_only": adjusted_metrics,
        "waypoint_arrivals": waypoint_result,
        "mission_complete": mission_complete,
        "waypoint_arrival_position_error_raw_m": summarize_errors(raw_arrival_errors),
        "waypoint_arrival_position_error_adjusted_m": summarize_errors(adjusted_arrival_errors),
        "row_route_station_coverage": row_coverage,
        "stop_evidence": stop_evidence,
        "mission_stop_event_names": mission_stop_events,
        "collision_contact_status": "not_measured_unless_dedicated_contact_topic_present",
        "limitations": [
            "The route projection is an ordered nearest finite-segment association, not a simulator-truth comparison; endpoint overshoot contributes to the primary tracking error.",
            "Only exact waypoint_reached events count, and accepted arrivals must match unique mission sequence order; mission_complete is reported separately and never counts as a waypoint arrival.",
            "Odom receive-order header stamps must be strictly increasing and remain within the configured absolute offset from /clock at bag receive time; otherwise analysis fails before sorting.",
            "Translation-adjusted metrics are reported separately and do not replace raw same-frame metrics; yaw is not corrected.",
            "Without mission events, execution boundaries are inferred from the first/last nonzero cmd_vel and waypoint arrival errors/times are unavailable.",
            "Route station coverage is not crop-area coverage; it requires a predeclared lateral tolerance to be computed.",
            "Collision/contact is not inferred from Odom or cmd_vel.",
        ],
    }

    trace_rows = []
    for raw, adjusted in zip(raw_trace, adjusted_trace):
        trace_rows.append({
            "sim_time_s": raw["sim_time_s"], "odom_x_m": raw["x_m"], "odom_y_m": raw["y_m"], "odom_yaw_rad": raw["yaw_rad"],
            "route_phase": raw["phase"], "row_run_index": raw["row_run"],
            "sequence_start": raw["sequence_start"], "sequence_end": raw["sequence_end"],
            "route_station_raw_m": raw["route_s_m"], "lateral_cross_track_signed_raw_m": raw["cross_track_signed_m"],
            "finite_segment_distance_raw_m": raw["finite_segment_error_m"],
            "endpoint_overshoot_before_raw_m": raw["endpoint_overshoot_before_m"],
            "endpoint_overshoot_after_raw_m": raw["endpoint_overshoot_after_m"],
            "heading_error_raw_rad": raw["heading_error_rad"],
            "route_station_adjusted_m": adjusted["route_s_m"], "lateral_cross_track_signed_adjusted_m": adjusted["cross_track_signed_m"],
            "finite_segment_distance_adjusted_m": adjusted["finite_segment_error_m"],
            "endpoint_overshoot_before_adjusted_m": adjusted["endpoint_overshoot_before_m"],
            "endpoint_overshoot_after_adjusted_m": adjusted["endpoint_overshoot_after_m"],
            "heading_error_adjusted_rad": adjusted["heading_error_rad"],
        })
    make_csv(out / "tracking_samples.csv", trace_rows)
    make_csv(out / "waypoint_arrivals.csv", waypoint_result["rows"])
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    bag_hashes = bag_file_hashes(db3_files) if not args.skip_bag_hash else {}
    manifest = {
        "task_id": "GZP2-NOM-PLAN-EXEC-003F",
        "script": str(Path(__file__).resolve()),
        "script_sha256": sha256_file(Path(__file__).resolve()),
        "exact_command": shlex.join(sys.argv),
        "mission_path": str(mission_path), "mission_sha256": mission_hash,
        "bag_path": str(bag_path), "bag_db3_sha256": bag_hashes,
        "bag_hash_skipped": bool(args.skip_bag_hash),
        "outputs": {name: sha256_file(out / name) for name in ("metrics.json", "tracking_samples.csv", "waypoint_arrivals.csv")},
        "parameters": {
            "clock_topic": args.clock_topic, "odom_topic": args.odom_topic,
            "cmd_topic": args.cmd_topic, "events_topic": args.events_topic,
            "max_speed_mps_for_monotone_projection": args.max_speed_mps,
            "coverage_bin_m": args.coverage_bin_m,
            "coverage_tolerance_m": tolerance,
            "zero_command_epsilon": ZERO_COMMAND_EPSILON,
            "stop_verify_window_s": STOP_VERIFY_WINDOW_S,
            "stop_linear_threshold_mps": STOP_LINEAR_LIMIT_MPS,
            "stop_angular_threshold_radps": STOP_ANGULAR_LIMIT_RADPS,
            "max_odom_clock_offset_s": args.max_odom_clock_offset_s,
        },
        "ground_truth_accessed": False,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    (out / "summary.md").write_text(render_summary(metrics, manifest), encoding="utf-8")
    return metrics


def render_summary(metrics: dict, manifest: dict) -> str:
    raw = metrics["tracking_raw"]
    adjusted = metrics["tracking_start_offset_adjusted_translation_only"]
    lines = [
        "# Bag-to-route analysis",
        "",
        f"- Task: `{metrics['task_id']}`",
        f"- Classification: `{metrics['classification']}`",
        f"- Mission SHA-256: `{metrics['mission']['sha256']}`",
        f"- Execution window: {metrics['execution_window']['start_time_s']:.3f}–{metrics['execution_window']['end_time_s']:.3f} s sim time ({metrics['execution_window']['source']})",
        f"- Waypoints: {metrics['mission']['waypoint_count']}; Odom samples: {metrics['bag']['odom_message_count']}; mission events present: {metrics['bag']['events_topic_present']}",
        f"- Start discrepancy: {metrics['start_discrepancy']['position_error_m']:.3f} m, yaw {metrics['start_discrepancy']['wrapped_yaw_error_rad']:.4f} rad",
        f"- Planned route distance: {metrics['planned_distance_m']['total_spatial']:.3f} m; Odom distance: {metrics['odom_travel_distance_m']:.3f} m",
        "",
        "## Cross-track error",
        "",
        "Primary error is distance to the finite route segment, so lateral deviation and along-track endpoint overshoot are both included. Lateral-only error and endpoint overshoot are also reported separately in `metrics.json`.",
        "",
        "| Phase / adjustment (finite-segment distance) | Samples | Mean absolute [m] | RMSE [m] | P95 [m] | Max [m] |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for label, source in (("Rows, raw", raw["row"]), ("Headlands, raw", raw["headland"]), ("Rows, start-translated", adjusted["row"]), ("Headlands, start-translated", adjusted["headland"])):
        value = source["cross_track_m"]
        lines.append(f"| {label} | {value['count']} | {value['mean'] if value['mean'] is not None else 'n/a'} | {value['rmse'] if value['rmse'] is not None else 'n/a'} | {value['p95'] if value['p95'] is not None else 'n/a'} | {value['max'] if value['max'] is not None else 'n/a'} |")
    lines += ["", "## Waypoint events and stop", "", f"- Exact `waypoint_reached` stream: `{metrics['waypoint_arrivals']['status']}`; accepted ordered fraction: `{metrics['waypoint_arrivals']['waypoint_event_completion_fraction']}`", f"- `mission_complete`: `{metrics['mission_complete']['status']}` ({metrics['mission_complete']['event_count']} exact event(s))", f"- Stop evidence: `{metrics['stop_evidence'].get('status', 'unavailable')}`", f"- Collision/contact: `{metrics['collision_contact_status']}`", "", "## Files", "", "- `metrics.json`", "- `tracking_samples.csv`", "- `waypoint_arrivals.csv`", "- `manifest.json`", "", "All metrics compare the planned local `odom` route with recorded Odom and command data. No simulator ground truth was accessed.", ""]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", required=True, help="normalized mission JSON with ordered local-metric waypoints")
    parser.add_argument("--bag", required=True, help="ROS 2 rosbag directory or SQLite .db3 file")
    parser.add_argument("--out", required=True, help="output directory under the assigned analysis artifact")
    parser.add_argument("--clock-topic", default=DEFAULT_CLOCK_TOPIC)
    parser.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC)
    parser.add_argument("--cmd-topic", default=DEFAULT_CMD_TOPIC)
    parser.add_argument("--events-topic", default=DEFAULT_EVENTS_TOPIC)
    parser.add_argument("--max-speed-mps", type=float, default=0.20, help="controller speed bound used only to constrain monotone path projection")
    parser.add_argument("--coverage-bin-m", type=float, default=0.10)
    parser.add_argument("--coverage-tolerance-m", type=float, default=None, help="predeclared lateral tolerance; omit to report row route-station coverage as unavailable")
    parser.add_argument("--max-odom-clock-offset-s", type=float, default=MAX_ODOM_CLOCK_OFFSET_S, help="reject Odom whose header stamp differs from the /clock time mapped at bag receive by more than this absolute offset")
    parser.add_argument("--skip-bag-hash", action="store_true", help="skip hashing DB3 files; output manifest will mark hashes absent")
    args = parser.parse_args()
    if args.max_speed_mps <= 0.0 or args.coverage_bin_m <= 0.0 or args.max_odom_clock_offset_s <= 0.0:
        parser.error("--max-speed-mps, --coverage-bin-m, and --max-odom-clock-offset-s must be positive")
    try:
        metrics = run_analysis(args)
    except (AnalysisError, OSError, ValueError, RuntimeError) as exc:
        print(json.dumps({"analysis": "FAIL", "reason": str(exc)}, indent=2))
        return 2
    print(json.dumps({
        "analysis": "COMPLETED",
        "output": str(Path(args.out).resolve()),
        "mission_sha256": metrics["mission"]["sha256"],
        "execution_window": metrics["execution_window"],
        "waypoint_event_status": metrics["waypoint_arrivals"]["status"],
        "waypoint_event_completion_fraction": metrics["waypoint_arrivals"]["waypoint_event_completion_fraction"],
        "mission_complete_status": metrics["mission_complete"]["status"],
        "stop_evidence": metrics["stop_evidence"].get("status"),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
