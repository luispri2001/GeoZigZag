"""Compare Wildboar 2 wheel, primary EKF, and ZED visual odometry streams."""

from __future__ import annotations

import argparse
import bisect
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _header_ns(header: Any) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _quat_to_yaw(q: Any) -> float:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _transform_to_matrix(tr: Any) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    q = tr.transform.rotation
    t = tr.transform.translation
    mat[:3, :3] = Rotation.from_quat([float(q.x), float(q.y), float(q.z), float(q.w)]).as_matrix()
    mat[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return mat


def _pose_to_matrix(x: float, y: float, z: float, q_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_quat(list(q_xyzw)).as_matrix()
    mat[:3, 3] = [x, y, z]
    return mat


def _matrix_to_xy_yaw(mat: np.ndarray) -> tuple[float, float, float, float]:
    rot = mat[:3, :3]
    yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return float(mat[0, 3]), float(mat[1, 3]), float(mat[2, 3]), yaw


def _interpolate_pose_at_ns(poses: list[dict[str, Any]], target_ns: int) -> tuple[float, float, float, float]:
    """Interpolate a stream's (x, y, z, yaw) at target_ns using linear XYZ and unwrapped yaw."""
    stamps = [p["timestamp_ns"] for p in poses]
    pos = bisect.bisect_left(stamps, target_ns)
    if pos <= 0:
        p0 = poses[0]
        return p0["x_m"], p0["y_m"], p0["z_m"], p0["yaw_rad"]
    if pos >= len(poses):
        pn = poses[-1]
        return pn["x_m"], pn["y_m"], pn["z_m"], pn["yaw_rad"]
    if stamps[pos] == target_ns:
        pm = poses[pos]
        return pm["x_m"], pm["y_m"], pm["z_m"], pm["yaw_rad"]
    t0, t1 = stamps[pos - 1], stamps[pos]
    if t1 == t0:
        pm = poses[pos - 1]
        return pm["x_m"], pm["y_m"], pm["z_m"], pm["yaw_rad"]
    alpha = (target_ns - t0) / (t1 - t0)
    p_prev, p_next = poses[pos - 1], poses[pos]
    yaws = np.unwrap([p["yaw_rad"] for p in poses])
    x0 = p_prev["x_m"] + alpha * (p_next["x_m"] - p_prev["x_m"])
    y0 = p_prev["y_m"] + alpha * (p_next["y_m"] - p_prev["y_m"])
    z0 = p_prev["z_m"] + alpha * (p_next["z_m"] - p_prev["z_m"])
    yaw0 = _wrap_angle(float(yaws[pos - 1] + alpha * (yaws[pos] - yaws[pos - 1])))
    return float(x0), float(y0), float(z0), yaw0


def _se2_relative_to_start(
    poses: list[dict[str, Any]],
    t0_ns: int | None = None,
) -> list[dict[str, float]]:
    if not poses:
        return []
    if t0_ns is None:
        ref_t_ns = poses[0]["timestamp_ns"]
        x0, y0, z0, yaw0 = poses[0]["x_m"], poses[0]["y_m"], poses[0]["z_m"], poses[0]["yaw_rad"]
    else:
        ref_t_ns = t0_ns
        x0, y0, z0, yaw0 = _interpolate_pose_at_ns(poses, t0_ns)
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    relative = []
    for item in poses:
        dx = item["x_m"] - x0
        dy = item["y_m"] - y0
        relative.append({
            "timestamp_ns": item["timestamp_ns"],
            "t_rel_s": (item["timestamp_ns"] - ref_t_ns) / 1e9,
            "x_m": c * dx - s * dy,
            "y_m": s * dx + c * dy,
            "z_m": item["z_m"] - z0,
            "yaw_rad": _wrap_angle(item["yaw_rad"] - yaw0),
            "vx_mps": item["vx_mps"],
            "wz_radps": item["wz_radps"],
        })
    return relative


def _quat_valid_and_normalized(q: Any) -> tuple[float, float, float, float] | None:
    try:
        vals = (float(q.x), float(q.y), float(q.z), float(q.w))
    except (AttributeError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    norm = math.sqrt(sum(v * v for v in vals))
    if not (0.5 <= norm <= 1.5):
        return None
    return (vals[0] / norm, vals[1] / norm, vals[2] / norm, vals[3] / norm)


def _summarize_stream(
    raw_poses: list[dict[str, Any]],
    aligned_poses: list[dict[str, Any]],
    frame_ids: Counter,
    child_frame_ids: Counter,
    extrinsic_note: str,
    *,
    base_conversion_valid: bool = True,
    base_conversion_reason: str | None = None,
    nonfinite_dropped_count: int = 0,
    frame_pairs: Counter | None = None,
) -> dict[str, Any]:
    if not raw_poses:
        return {
            "available": False,
            "count": 0,
            "base_conversion_valid": False,
            "base_conversion_reason": base_conversion_reason or "stream_unavailable",
            "nonfinite_dropped_count": int(nonfinite_dropped_count),
        }
    stamps = [p["timestamp_ns"] for p in raw_poses]
    dt_ms = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    monotonic = all(b > a for a, b in zip(stamps, stamps[1:]))
    duration_s = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) >= 2 else 0.0
    rate_hz = (len(stamps) - 1) / duration_s if duration_s > 0 else None
    if aligned_poses:
        xs = [p["x_m"] for p in aligned_poses]
        ys = [p["y_m"] for p in aligned_poses]
        yaws = np.unwrap([p["yaw_rad"] for p in aligned_poses])
        path_length = sum(
            math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
            for a, b in zip(aligned_poses, aligned_poses[1:])
        )
        rel_summary: dict[str, Any] = {
            "path_length_m": path_length,
            "net_displacement_m": math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]),
            "final_yaw_deg": math.degrees(float(yaws[-1] - yaws[0])),
            "total_yaw_excursion_deg": math.degrees(float(np.max(yaws) - np.min(yaws))),
            "bbox_xy_m": [min(xs), max(xs), min(ys), max(ys)],
            "max_linear_speed_mps": max(abs(p["vx_mps"]) for p in aligned_poses),
            "max_angular_speed_radps": max(abs(p["wz_radps"]) for p in aligned_poses),
        }
    else:
        rel_summary = {
            "path_length_m": 0.0,
            "net_displacement_m": 0.0,
            "final_yaw_deg": 0.0,
            "total_yaw_excursion_deg": 0.0,
            "bbox_xy_m": [],
            "max_linear_speed_mps": 0.0,
            "max_angular_speed_radps": 0.0,
        }
    return {
        "available": True,
        "count": len(raw_poses),
        "nonfinite_dropped_count": int(nonfinite_dropped_count),
        "duration_s": duration_s,
        "rate_hz": rate_hz,
        "strictly_monotonic_stamps": monotonic,
        "dt_ms": {
            "min": min(dt_ms) if dt_ms else None,
            "median": float(np.median(dt_ms)) if dt_ms else None,
            "max": max(dt_ms) if dt_ms else None,
        },
        "frame_ids": dict(frame_ids),
        "child_frame_ids": dict(child_frame_ids),
        "frame_pairs": [{"frame_id": f, "child_frame_id": c, "count": n} for (f, c), n in sorted((frame_pairs or {}).items())],
        "base_conversion": extrinsic_note,
        "base_conversion_valid": bool(base_conversion_valid),
        "base_conversion_reason": base_conversion_reason,
        "raw_start_pose": {
            "x_m": raw_poses[0]["x_m"],
            "y_m": raw_poses[0]["y_m"],
            "z_m": raw_poses[0]["z_m"],
            "yaw_rad": raw_poses[0]["yaw_rad"],
        },
        "raw_end_pose": {
            "x_m": raw_poses[-1]["x_m"],
            "y_m": raw_poses[-1]["y_m"],
            "z_m": raw_poses[-1]["z_m"],
            "yaw_rad": raw_poses[-1]["yaw_rad"],
        },
        "relative_summary": rel_summary,
    }


def _linear_error_stats(arr: np.ndarray) -> dict[str, float]:
    """Compute summary statistics for non-negative scalar error samples."""
    return {
        "rmse": float(np.sqrt(np.mean(arr ** 2))),
        "mean": float(np.mean(arr)),
        "median": float(np.median(arr)),
        "max": float(np.max(arr)),
        "final": float(arr[-1]),
    }


def _interpolate_against_reference(
    ref_poses: list[dict[str, float]],
    query_poses: list[dict[str, float]],
    max_bracket_ns: int,
) -> dict[str, Any]:
    if len(ref_poses) < 2 or not query_poses:
        return {"matched_samples": 0, "reason": "insufficient_samples"}
    ref_t = [p["timestamp_ns"] for p in ref_poses]
    ref_x = np.array([p["x_m"] for p in ref_poses], dtype=np.float64)
    ref_y = np.array([p["y_m"] for p in ref_poses], dtype=np.float64)
    ref_z = np.array([p["z_m"] for p in ref_poses], dtype=np.float64)
    ref_yaw = np.unwrap([p["yaw_rad"] for p in ref_poses])
    xy_errors = []
    z_errors = []
    yaw_errors_rad = []
    matched_t_rel = []
    matched_query_xy: list[tuple[float, float]] = []
    matched_ref_xy: list[tuple[float, float]] = []
    for item in query_poses:
        t = item["timestamp_ns"]
        pos = bisect.bisect_left(ref_t, t)
        if pos == 0:
            if abs(ref_t[0] - t) > max_bracket_ns:
                continue
            rx, ry, rz, ryaw = ref_x[0], ref_y[0], ref_z[0], ref_yaw[0]
        elif pos >= len(ref_t):
            if abs(t - ref_t[-1]) > max_bracket_ns:
                continue
            rx, ry, rz, ryaw = ref_x[-1], ref_y[-1], ref_z[-1], ref_yaw[-1]
        else:
            t0, t1 = ref_t[pos - 1], ref_t[pos]
            if (t1 - t0) > max_bracket_ns * 2 or t1 == t0:
                continue
            alpha = (t - t0) / (t1 - t0)
            rx = ref_x[pos - 1] + alpha * (ref_x[pos] - ref_x[pos - 1])
            ry = ref_y[pos - 1] + alpha * (ref_y[pos] - ref_y[pos - 1])
            rz = ref_z[pos - 1] + alpha * (ref_z[pos] - ref_z[pos - 1])
            ryaw = ref_yaw[pos - 1] + alpha * (ref_yaw[pos] - ref_yaw[pos - 1])
        xy_err = math.hypot(item["x_m"] - float(rx), item["y_m"] - float(ry))
        z_err = abs(item["z_m"] - float(rz))
        yaw_err = _wrap_angle(item["yaw_rad"] - float(ryaw))
        xy_errors.append(xy_err)
        z_errors.append(z_err)
        yaw_errors_rad.append(yaw_err)
        matched_t_rel.append(item["t_rel_s"])
        matched_query_xy.append((item["x_m"], item["y_m"]))
        matched_ref_xy.append((float(rx), float(ry)))
    if not xy_errors:
        return {"matched_samples": 0, "reason": "no_overlapping_timestamps_within_bracket"}
    xy_arr = np.array(xy_errors, dtype=np.float64)
    z_arr = np.array(z_errors, dtype=np.float64)
    yaw_deg_arr = np.degrees(np.abs(np.array(yaw_errors_rad, dtype=np.float64)))
    q_path = sum(
        math.hypot(cur_q[0] - prev_q[0], cur_q[1] - prev_q[1])
        for prev_q, cur_q in zip(matched_query_xy, matched_query_xy[1:])
    )
    ref_path = sum(
        math.hypot(cur_r[0] - prev_r[0], cur_r[1] - prev_r[1])
        for prev_r, cur_r in zip(matched_ref_xy, matched_ref_xy[1:])
    )
    path_length_ratio = float(q_path / ref_path) if ref_path > 1e-9 else None
    return {
        "matched_samples": len(xy_errors),
        "max_bracket_ms": max_bracket_ns / 1e6,
        "path_length_ratio": path_length_ratio,
        "xy_error_m": _linear_error_stats(xy_arr),
        "z_error_m": _linear_error_stats(z_arr),
        "abs_yaw_error_deg": {
            "rmse": float(np.sqrt(np.mean(yaw_deg_arr ** 2))),
            "median": float(np.median(yaw_deg_arr)),
            "max": float(np.max(yaw_deg_arr)),
            "final": float(yaw_deg_arr[-1]),
        },
        "trace": {
            "t_rel_s": matched_t_rel,
            "xy_error_m": [float(v) for v in xy_arr],
            "z_error_m": [float(v) for v in z_arr],
            "abs_yaw_error_deg": [float(v) for v in yaw_deg_arr],
        },
    }


def _db3_storage_uri(bag_path: Path) -> Path:
    resolved = bag_path.expanduser().resolve(strict=True)
    return resolved.parent if resolved.is_file() else resolved


def compare_odometry_streams(
    bag_path: Path,
    *,
    primary_topic: str = "/wildboar2/odom",
    wheel_topic: str = "/wildboar2/wheel/odometry",
    zed_topic: str = "/wildboar2/zed/odom",
    tf_topic: str = "/tf",
    tf_static_topic: str = "/tf_static",
    base_frame: str = "base_link",
    sync_tolerance_ns: int = 100_000_000,
    time_window_ns: tuple[int, int] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Read bag odometry and TF streams and compare frames, extrinsics, and trajectories."""
    import rosbag2_py
    from rclpy.duration import Duration
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer

    win_lo: int | None = None
    win_hi: int | None = None
    if time_window_ns is not None:
        win_lo, win_hi = int(time_window_ns[0]), int(time_window_ns[1])
        if win_lo >= win_hi:
            raise ValueError("time_window_ns must have start_ns < end_ns.")

    storage_uri = _db3_storage_uri(bag_path)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(storage_uri), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}

    tf_buffer = Buffer(cache_time=Duration(seconds=3600.0))
    raw_streams: dict[str, list[dict[str, Any]]] = defaultdict(list)
    frame_ids: dict[str, Counter] = defaultdict(Counter)
    child_frame_ids: dict[str, Counter] = defaultdict(Counter)
    frame_pairs: dict[str, Counter] = defaultdict(Counter)
    nonfinite_dropped: Counter = Counter()
    tf_poses: dict[tuple[str, str, int], tuple[float, float, float, float, float, float, float]] = {}
    tf_edges: Counter = Counter()
    static_tf_deferred: list[Any] = []
    dynamic_tf_edges: set[tuple[str, str]] = set()
    preferred_dynamic_edges = {
        ("zed_camera_center", "zed_left_camera_frame"),
        ("zed_camera_center", "zed_right_camera_frame"),
    }

    target_topics = {
        t for t in (primary_topic, wheel_topic, zed_topic, tf_topic, tf_static_topic)
        if t in topic_types
    }
    msg_classes = {t: get_message(topic_types[t]) for t in target_topics}
    if target_topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(target_topics)))

    while reader.has_next():
        topic, raw, _bag_ns = reader.read_next()
        if topic not in msg_classes:
            continue
        msg = deserialize_message(raw, msg_classes[topic])
        if topic == tf_static_topic:
            for tr in msg.transforms:
                static_tf_deferred.append(tr)
                tf_edges[(tr.header.frame_id, tr.child_frame_id, "static")] += 1
        elif topic == tf_topic:
            for tr in msg.transforms:
                tf_buffer.set_transform(tr, "odom_compare")
                tf_frame = str(tr.header.frame_id)
                tf_child = str(tr.child_frame_id)
                dynamic_tf_edges.add((tf_frame, tf_child))
                tf_edges[(tf_frame, tf_child, "dynamic")] += 1
                stamp = _header_ns(tr.header)
                if win_lo is not None and not (win_lo <= stamp < win_hi):
                    continue
                tf_poses[(tf_frame, tf_child, stamp)] = (
                    float(tr.transform.translation.x),
                    float(tr.transform.translation.y),
                    float(tr.transform.translation.z),
                    float(tr.transform.rotation.x),
                    float(tr.transform.rotation.y),
                    float(tr.transform.rotation.z),
                    float(tr.transform.rotation.w),
                )
        else:
            stamp = _header_ns(msg.header)
            if win_lo is not None and not (win_lo <= stamp < win_hi):
                continue
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            px, py, pz = float(p.x), float(p.y), float(p.z)
            q_normed = _quat_valid_and_normalized(q)
            if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)) or q_normed is None:
                nonfinite_dropped[topic] += 1
                continue
            f_str = str(msg.header.frame_id)
            c_str = str(msg.child_frame_id)
            frame_ids[topic][f_str] += 1
            child_frame_ids[topic][c_str] += 1
            frame_pairs[topic][(f_str, c_str)] += 1
            qx, qy, qz, qw = q_normed
            yaw_val = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            wz = float(msg.twist.twist.angular.z)
            raw_streams[topic].append({
                "timestamp_ns": stamp,
                "frame_id": f_str,
                "child_frame_id": c_str,
                "x_m": px,
                "y_m": py,
                "z_m": pz,
                "q_xyzw": q_normed,
                "yaw_rad": yaw_val,
                "vx_mps": vx if math.isfinite(vx) else 0.0,
                "vy_mps": vy if math.isfinite(vy) else 0.0,
                "wz_radps": wz if math.isfinite(wz) else 0.0,
            })

    for tr in static_tf_deferred:
        edge = (str(tr.header.frame_id), str(tr.child_frame_id))
        if edge in dynamic_tf_edges and edge in preferred_dynamic_edges:
            continue
        tf_buffer.set_transform_static(tr, "odom_compare")

    # Discover static extrinsics relative to base_link / base_footprint
    extrinsics: dict[str, Any] = {}
    for parent, child in (
        ("base_footprint", base_frame),
        (base_frame, "zed_camera_link"),
        (base_frame, "zed_left_camera_frame_optical"),
        (base_frame, "imu_link"),
        (base_frame, "zed_imu_link"),
    ):
        try:
            tr = tf_buffer.lookup_transform(parent, child, Time(seconds=0))
            t = tr.transform.translation
            q = tr.transform.rotation
            rpy = Rotation.from_quat([float(q.x), float(q.y), float(q.z), float(q.w)]).as_euler("xyz", degrees=True)
            extrinsics[f"{parent}->{child}"] = {
                "available": True,
                "translation_m": [float(t.x), float(t.y), float(t.z)],
                "rotation_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
                "rpy_deg": [float(v) for v in rpy],
            }
        except Exception as exc:
            extrinsics[f"{parent}->{child}"] = {"available": False, "reason": str(exc).splitlines()[0]}

    # Convert each stream to base-equivalent poses first, then align on common overlapping t0
    stream_topics = (
        ("primary_odom", primary_topic),
        ("wheel_odom", wheel_topic),
        ("zed_odom", zed_topic),
    )
    raw_by_label: dict[str, list[dict[str, Any]]] = {}
    base_converted: dict[str, list[dict[str, Any]]] = {}
    extrinsic_notes: dict[str, str] = {}
    base_conversion_valid: dict[str, bool] = {}
    base_conversion_reasons: dict[str, str | None] = {}
    aligned_streams: dict[str, list[dict[str, float]]] = {}
    stream_summaries: dict[str, Any] = {}
    stream_provenance: dict[str, Any] = {}

    for label, topic in stream_topics:
        raw_list = sorted(raw_streams.get(topic, []), key=lambda item: item["timestamp_ns"])
        raw_by_label[label] = raw_list
        if not raw_list:
            base_converted[label] = []
            base_conversion_valid[label] = False
            base_conversion_reasons[label] = "stream_unavailable"
            extrinsic_notes[label] = "stream unavailable"
            stream_provenance[label] = {
                "topic": topic,
                "available": False,
                "base_conversion_valid": False,
                "base_conversion_reason": "stream_unavailable",
                "frame_pair": None,
                "nonfinite_dropped_count": int(nonfinite_dropped[topic]),
            }
            continue
        unique_pairs = sorted(frame_pairs[topic].keys())
        if len(unique_pairs) > 1:
            reason = f"heterogeneous_odom_frame_pairs:{unique_pairs}"
            base_converted[label] = []
            base_conversion_valid[label] = False
            base_conversion_reasons[label] = reason
            extrinsic_notes[label] = f"rejected {topic}: {reason}"
            stream_provenance[label] = {
                "topic": topic,
                "available": True,
                "base_conversion_valid": False,
                "base_conversion_reason": reason,
                "frame_pairs": unique_pairs,
                "nonfinite_dropped_count": int(nonfinite_dropped[topic]),
            }
            continue
        single_parent, single_child = unique_pairs[0]
        converted: list[dict[str, Any]] = []
        conv_valid = False
        conv_reason: str | None = None
        if single_child in (base_frame, "base_link", "base_footprint"):
            converted = list(raw_list)
            conv_valid = True
            extrinsic_note = f"native {single_child} (planar XY identical to {base_frame})"
        elif not single_child:
            conv_valid = False
            conv_reason = "empty_child_frame_id"
            extrinsic_note = f"rejected {topic}: empty child_frame_id cannot be mapped to {base_frame}"
        else:
            try:
                tr_base_to_child = tf_buffer.lookup_transform(base_frame, single_child, Time(seconds=0))
                mat_base_to_child = _transform_to_matrix(tr_base_to_child)
                mat_child_to_base = np.linalg.inv(mat_base_to_child)
                for item in raw_list:
                    mat_odom_child = _pose_to_matrix(item["x_m"], item["y_m"], item["z_m"], item["q_xyzw"])
                    mat_odom_base = mat_odom_child @ mat_child_to_base
                    bx, by, bz, byaw = _matrix_to_xy_yaw(mat_odom_base)
                    converted.append({
                        **item,
                        "x_m": bx,
                        "y_m": by,
                        "z_m": bz,
                        "yaw_rad": byaw,
                    })
                conv_valid = True
                extrinsic_note = (
                    f"converted from {single_child} to {base_frame} using static TF "
                    f"inv(T_{base_frame}->{single_child})"
                )
            except Exception as exc:
                conv_valid = False
                conv_reason = f"missing_static_extrinsic_{base_frame}_to_{single_child}"
                extrinsic_note = (
                    f"rejected {single_child} (static TF {base_frame}->{single_child} unavailable: {exc})"
                )
        base_converted[label] = converted if conv_valid else []
        base_conversion_valid[label] = conv_valid
        base_conversion_reasons[label] = conv_reason
        extrinsic_notes[label] = extrinsic_note
        stream_provenance[label] = {
            "topic": topic,
            "available": True,
            "base_conversion_valid": conv_valid,
            "base_conversion_reason": conv_reason,
            "frame_pair": [single_parent, single_child],
            "nonfinite_dropped_count": int(nonfinite_dropped[topic]),
        }

    active = {label: poses for label, poses in base_converted.items() if poses}
    common_t0_ns: int | None = None
    synchronized_common_t0 = False
    if len(active) >= 2:
        t_start = max(s[0]["timestamp_ns"] for s in active.values())
        t_end = min(s[-1]["timestamp_ns"] for s in active.values())
        if t_start <= t_end:
            common_t0_ns = int(t_start)
            synchronized_common_t0 = True

    for label, topic in stream_topics:
        raw_list = raw_by_label[label]
        if not raw_list:
            aligned_streams[label] = []
            stream_summaries[label] = {
                "topic": topic,
                "available": False,
                "count": 0,
                "base_conversion_valid": False,
                "base_conversion_reason": base_conversion_reasons[label],
                "nonfinite_dropped_count": int(nonfinite_dropped[topic]),
            }
            continue
        aligned = _se2_relative_to_start(base_converted[label], t0_ns=common_t0_ns) if base_converted[label] else []
        aligned_streams[label] = aligned
        stream_summaries[label] = {
            "topic": topic,
            **_summarize_stream(
                raw_list,
                aligned,
                frame_ids[topic],
                child_frame_ids[topic],
                extrinsic_notes[label],
                base_conversion_valid=base_conversion_valid[label],
                base_conversion_reason=base_conversion_reasons[label],
                nonfinite_dropped_count=int(nonfinite_dropped[topic]),
                frame_pairs=frame_pairs[topic],
            ),
        }

    # Check primary odom vs TF internal consistency against the primary stream's dominant edge
    primary_raw = raw_by_label["primary_odom"]
    primary_frame_id = frame_ids[primary_topic].most_common(1)[0][0] if frame_ids.get(primary_topic) else None
    primary_child_frame_id = (
        child_frame_ids[primary_topic].most_common(1)[0][0]
        if child_frame_ids.get(primary_topic)
        else None
    )
    matched_tf_edge = (
        f"{primary_frame_id}->{primary_child_frame_id}"
        if primary_frame_id is not None and primary_child_frame_id is not None
        else None
    )
    tf_odom_poses = (
        {
            stamp: pose
            for (f_id, c_id, stamp), pose in tf_poses.items()
            if f_id == primary_frame_id and c_id == primary_child_frame_id
        }
        if primary_frame_id is not None and primary_child_frame_id is not None
        else {}
    )
    shared_tf_stamps = []
    tf_residuals = []
    for item in primary_raw:
        if item["frame_id"] != primary_frame_id or item["child_frame_id"] != primary_child_frame_id:
            continue
        tf_pose = tf_odom_poses.get(item["timestamp_ns"])
        if tf_pose is None:
            continue
        shared_tf_stamps.append(item["timestamp_ns"])
        t_tf = np.array(tf_pose[:3], dtype=np.float64)
        q_tf = np.array(tf_pose[3:], dtype=np.float64)
        t_odom = np.array([item["x_m"], item["y_m"], item["z_m"]], dtype=np.float64)
        q_odom = np.array(item["q_xyzw"], dtype=np.float64)
        pos_res = float(np.max(np.abs(t_tf - t_odom)))
        quat_res = float(min(np.max(np.abs(q_tf - q_odom)), np.max(np.abs(q_tf + q_odom))))
        tf_residuals.append(max(pos_res, quat_res))

    comparisons: dict[str, Any] = {}
    for comp_key, ref_label, query_label in (
        ("wheel_odom_vs_primary_odom", "primary_odom", "wheel_odom"),
        ("zed_odom_vs_primary_odom", "primary_odom", "zed_odom"),
        ("wheel_odom_vs_zed_odom", "zed_odom", "wheel_odom"),
    ):
        ref_aligned = aligned_streams.get(ref_label, [])
        query_aligned = aligned_streams.get(query_label, [])
        if ref_aligned and query_aligned:
            comparisons[comp_key] = _interpolate_against_reference(ref_aligned, query_aligned, sync_tolerance_ns)
        else:
            comparisons[comp_key] = {"matched_samples": 0, "reason": "stream_unavailable_or_unconverted"}

    # Strip trace arrays from JSON report (kept in series for plotting)
    comparisons_json = {}
    traces: dict[str, Any] = {}
    for key, val in comparisons.items():
        val_copy = dict(val)
        trace = val_copy.pop("trace", None)
        if trace is not None:
            traces[key] = trace
        comparisons_json[key] = val_copy

    report = {
        "source_bag": str(bag_path),
        "primary_topic": primary_topic,
        "wheel_topic": wheel_topic,
        "zed_topic": zed_topic,
        "base_frame": base_frame,
        "time_window_ns": [win_lo, win_hi] if win_lo is not None and win_hi is not None else None,
        "alignment": {
            "common_t0_ns": common_t0_ns,
            "synchronized_common_t0": synchronized_common_t0,
        },
        "streams": stream_summaries,
        "extrinsics": extrinsics,
        "primary_odom_vs_tf_consistency": {
            "matched_tf_edge": matched_tf_edge,
            "shared_stamps": len(shared_tf_stamps),
            "primary_count": len(primary_raw),
            "tf_odom_count": len(tf_odom_poses),
            "max_abs_pose_residual": max(tf_residuals) if tf_residuals else None,
        },
        "relative_base_comparisons": comparisons_json,
        "reference_notes": [
            "All three trajectories are converted to base_link-equivalent poses and aligned at t0 via SE(2) relative-to-start so origin offsets (such as ZED VIO initialization prior to bag start) do not masquerade as drift.",
            "Raw initial poses in each stream's declared odom frame are preserved separately in streams.*.raw_start_pose.",
        ],
    }
    series = {
        "aligned_streams": aligned_streams,
        "base_streams": base_converted,
        "stream_provenance": stream_provenance,
        "raw_streams": {k: sorted(v, key=lambda item: item["timestamp_ns"]) for k, v in raw_streams.items()},
        "traces": traces,
    }
    return report, series


def render_odometry_comparison_plot(report: dict[str, Any], series: dict[str, Any], out_png: Path) -> None:
    """Render a multi-panel comparison figure for primary, wheel, and ZED odometry."""
    aligned = series["aligned_streams"]
    traces = series["traces"]
    styles = {
        "primary_odom": ("#1d4ed8", "-", "Primary odom (base_footprint)"),
        "wheel_odom": ("#15803d", "--", "Wheel odometry (base_link)"),
        "zed_odom": ("#dc2626", "-.", "ZED VIO (converted to base_link)"),
    }
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), dpi=140)

    # Panel 1: Aligned XY trajectories (base_link equivalent, relative to start)
    ax_xy = axes[0, 0]
    for key, (color, ls, label) in styles.items():
        pts = aligned.get(key, [])
        if not pts:
            continue
        xs = [p["x_m"] for p in pts]
        ys = [p["y_m"] for p in pts]
        ax_xy.plot(xs, ys, color=color, linestyle=ls, linewidth=1.8, label=label)
        ax_xy.scatter([xs[0]], [ys[0]], color=color, marker="o", s=28)
        ax_xy.scatter([xs[-1]], [ys[-1]], color=color, marker="x", s=42)
    ax_xy.set_title("Trajectories in base_link frame (SE(2) start-aligned)")
    ax_xy.set_xlabel("Relative X (m)")
    ax_xy.set_ylabel("Relative Y (m)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend(loc="best", fontsize=8)

    # Panel 2: Yaw vs time
    ax_yaw = axes[0, 1]
    for key, (color, ls, label) in styles.items():
        pts = aligned.get(key, [])
        if not pts:
            continue
        ts = [p["t_rel_s"] for p in pts]
        yaws_deg = np.degrees(np.unwrap([p["yaw_rad"] for p in pts]))
        ax_yaw.plot(ts, yaws_deg, color=color, linestyle=ls, linewidth=1.5, label=label)
    ax_yaw.set_title("Relative yaw vs time")
    ax_yaw.set_xlabel("Time (s)")
    ax_yaw.set_ylabel("Yaw delta (deg)")
    ax_yaw.grid(True, alpha=0.3)
    ax_yaw.legend(loc="best", fontsize=8)

    # Panel 3: Aligned XY pairwise discrepancy
    ax_err = axes[1, 0]
    for comp_key, color, ls, label in (
        ("wheel_odom_vs_primary_odom", "#15803d", "-", "Wheel vs Primary XY error"),
        ("zed_odom_vs_primary_odom", "#dc2626", "-", "ZED (base) vs Primary XY error"),
        ("wheel_odom_vs_zed_odom", "#d97706", "--", "Wheel vs ZED (base) XY error"),
    ):
        tr = traces.get(comp_key)
        if tr:
            ax_err.plot(tr["t_rel_s"], tr["xy_error_m"], color=color, linestyle=ls, linewidth=1.5, label=label)
    ax_err.set_title("Aligned XY pairwise discrepancy")
    ax_err.set_xlabel("Time (s)")
    ax_err.set_ylabel("XY error (m)")
    ax_err.grid(True, alpha=0.3)
    err_handles, _ = ax_err.get_legend_handles_labels()
    if err_handles:
        ax_err.legend(loc="best", fontsize=8)

    # Panel 4: Linear velocity vx & summary text
    ax_vel = axes[1, 1]
    for key, (color, ls, label) in styles.items():
        pts = aligned.get(key, [])
        if not pts:
            continue
        ts = [p["t_rel_s"] for p in pts]
        vxs = [p["vx_mps"] for p in pts]
        ax_vel.plot(ts, vxs, color=color, linestyle=ls, linewidth=1.3, label=label)
    ax_vel.set_title("Linear velocity vx vs time")
    ax_vel.set_xlabel("Time (s)")
    ax_vel.set_ylabel("vx (m/s)")
    ax_vel.grid(True, alpha=0.3)
    vel_handles, _ = ax_vel.get_legend_handles_labels()
    if vel_handles:
        ax_vel.legend(loc="best", fontsize=8)

    summary_lines = []
    for key in ("primary_odom", "wheel_odom", "zed_odom"):
        s = report["streams"].get(key, {})
        if s.get("available"):
            if not s.get("base_conversion_valid", True):
                summary_lines.append(f"{key}: n={s['count']} (base conversion rejected: {s.get('base_conversion_reason')})")
                continue
            rel = s["relative_summary"]
            hz = f"{s['rate_hz']:.1f} Hz" if s.get("rate_hz") else "n/a"
            summary_lines.append(f"{key}: n={s['count']} ({hz}), L={rel['path_length_m']:.4f} m, dYaw={rel['final_yaw_deg']:.2f}°")
    for key in ("wheel_odom_vs_primary_odom", "zed_odom_vs_primary_odom"):
        c = report["relative_base_comparisons"].get(key, {})
        if c.get("matched_samples", 0) > 0:
            summary_lines.append(f"{key}: RMSE={c['xy_error_m']['rmse']:.4f} m, max={c['xy_error_m']['max']:.4f} m")
    if summary_lines:
        fig.text(
            0.5, 0.01, " | ".join(summary_lines[:3]) + ("\n" + " | ".join(summary_lines[3:]) if len(summary_lines) > 3 else ""),
            ha="center", va="bottom", fontsize=8,
            bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1"},
        )
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--primary-topic", default="/wildboar2/odom")
    parser.add_argument("--wheel-topic", default="/wildboar2/wheel/odometry")
    parser.add_argument("--zed-topic", default="/wildboar2/zed/odom")
    parser.add_argument("--tf-topic", default="/tf")
    parser.add_argument("--tf-static-topic", default="/tf_static")
    args = parser.parse_args(argv)

    out_dir = args.out.expanduser().resolve()
    json_path = out_dir / "odometry_comparison.json"
    png_path = out_dir / "odometry_comparison.png"
    if json_path.exists() or png_path.exists():
        existing = [str(p) for p in (json_path, png_path) if p.exists()]
        raise FileExistsError(f"Refusing to overwrite existing output(s): {', '.join(existing)}")
    out_dir.mkdir(parents=True, exist_ok=True)
    report, series = compare_odometry_streams(
        args.bag,
        primary_topic=args.primary_topic,
        wheel_topic=args.wheel_topic,
        zed_topic=args.zed_topic,
        tf_topic=args.tf_topic,
        tf_static_topic=args.tf_static_topic,
    )
    json_path.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    render_odometry_comparison_plot(report, series, png_path)
    print(json.dumps({"json": str(json_path), "png": str(png_path), "streams": {k: v.get("count", 0) for k, v in report["streams"].items()}}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
