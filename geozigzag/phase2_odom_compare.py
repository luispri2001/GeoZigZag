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


def _se2_relative_to_start(poses: list[dict[str, float]]) -> list[dict[str, float]]:
    if not poses:
        return []
    x0, y0, yaw0 = poses[0]["x_m"], poses[0]["y_m"], poses[0]["yaw_rad"]
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    relative = []
    for item in poses:
        dx = item["x_m"] - x0
        dy = item["y_m"] - y0
        relative.append({
            "timestamp_ns": item["timestamp_ns"],
            "t_rel_s": (item["timestamp_ns"] - poses[0]["timestamp_ns"]) / 1e9,
            "x_m": c * dx - s * dy,
            "y_m": s * dx + c * dy,
            "z_m": item["z_m"] - poses[0]["z_m"],
            "yaw_rad": _wrap_angle(item["yaw_rad"] - yaw0),
            "vx_mps": item["vx_mps"],
            "wz_radps": item["wz_radps"],
        })
    return relative


def _summarize_stream(raw_poses: list[dict[str, Any]], aligned_poses: list[dict[str, Any]],
                      frame_ids: Counter, child_frame_ids: Counter,
                      extrinsic_note: str) -> dict[str, Any]:
    if not raw_poses:
        return {"available": False, "count": 0}
    stamps = [p["timestamp_ns"] for p in raw_poses]
    dt_ms = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    monotonic = all(b > a for a, b in zip(stamps, stamps[1:]))
    xs = [p["x_m"] for p in aligned_poses]
    ys = [p["y_m"] for p in aligned_poses]
    yaws = np.unwrap([p["yaw_rad"] for p in aligned_poses])
    path_length = sum(
        math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
        for a, b in zip(aligned_poses, aligned_poses[1:])
    )
    duration_s = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) >= 2 else 0.0
    rate_hz = (len(stamps) - 1) / duration_s if duration_s > 0 else None
    return {
        "available": True,
        "count": len(raw_poses),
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
        "base_conversion": extrinsic_note,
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
        "relative_summary": {
            "path_length_m": path_length,
            "net_displacement_m": math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]),
            "final_yaw_deg": math.degrees(float(yaws[-1] - yaws[0])),
            "total_yaw_excursion_deg": math.degrees(float(np.max(yaws) - np.min(yaws))),
            "bbox_xy_m": [min(xs), max(xs), min(ys), max(ys)],
            "max_linear_speed_mps": max(abs(p["vx_mps"]) for p in aligned_poses),
            "max_angular_speed_radps": max(abs(p["wz_radps"]) for p in aligned_poses),
        },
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
    ref_yaw = np.unwrap([p["yaw_rad"] for p in ref_poses])
    xy_errors = []
    yaw_errors_rad = []
    matched_t_rel = []
    for item in query_poses:
        t = item["timestamp_ns"]
        pos = bisect.bisect_left(ref_t, t)
        if pos == 0:
            if abs(ref_t[0] - t) > max_bracket_ns:
                continue
            rx, ry, ryaw = ref_x[0], ref_y[0], ref_yaw[0]
        elif pos >= len(ref_t):
            if abs(t - ref_t[-1]) > max_bracket_ns:
                continue
            rx, ry, ryaw = ref_x[-1], ref_y[-1], ref_yaw[-1]
        else:
            t0, t1 = ref_t[pos - 1], ref_t[pos]
            if (t1 - t0) > max_bracket_ns * 2 or t1 == t0:
                continue
            alpha = (t - t0) / (t1 - t0)
            rx = ref_x[pos - 1] + alpha * (ref_x[pos] - ref_x[pos - 1])
            ry = ref_y[pos - 1] + alpha * (ref_y[pos] - ref_y[pos - 1])
            ryaw = ref_yaw[pos - 1] + alpha * (ref_yaw[pos] - ref_yaw[pos - 1])
        xy_err = math.hypot(item["x_m"] - float(rx), item["y_m"] - float(ry))
        yaw_err = _wrap_angle(item["yaw_rad"] - float(ryaw))
        xy_errors.append(xy_err)
        yaw_errors_rad.append(yaw_err)
        matched_t_rel.append(item["t_rel_s"])
    if not xy_errors:
        return {"matched_samples": 0, "reason": "no_overlapping_timestamps_within_bracket"}
    xy_arr = np.array(xy_errors, dtype=np.float64)
    yaw_deg_arr = np.degrees(np.abs(np.array(yaw_errors_rad, dtype=np.float64)))
    return {
        "matched_samples": len(xy_errors),
        "max_bracket_ms": max_bracket_ns / 1e6,
        "xy_error_m": {
            "rmse": float(np.sqrt(np.mean(xy_arr ** 2))),
            "mean": float(np.mean(xy_arr)),
            "median": float(np.median(xy_arr)),
            "max": float(np.max(xy_arr)),
            "final": float(xy_arr[-1]),
        },
        "abs_yaw_error_deg": {
            "rmse": float(np.sqrt(np.mean(yaw_deg_arr ** 2))),
            "median": float(np.median(yaw_deg_arr)),
            "max": float(np.max(yaw_deg_arr)),
            "final": float(yaw_deg_arr[-1]),
        },
        "trace": {
            "t_rel_s": matched_t_rel,
            "xy_error_m": [float(v) for v in xy_arr],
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
    sync_tolerance_ns: int = 100_000_000,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Read bag odometry and TF streams and compare frames, extrinsics, and trajectories."""
    import rosbag2_py
    from rclpy.duration import Duration
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer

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
    tf_odom_poses: dict[int, tuple[float, ...]] = {}
    tf_edges: Counter = Counter()

    target_topics = {
        t for t in (primary_topic, wheel_topic, zed_topic, tf_topic, tf_static_topic)
        if t in topic_types
    }
    msg_classes = {t: get_message(topic_types[t]) for t in target_topics}

    while reader.has_next():
        topic, raw, _bag_ns = reader.read_next()
        if topic not in msg_classes:
            continue
        msg = deserialize_message(raw, msg_classes[topic])
        if topic == tf_static_topic:
            for tr in msg.transforms:
                tf_buffer.set_transform_static(tr, "odom_compare")
                tf_edges[(tr.header.frame_id, tr.child_frame_id, "static")] += 1
        elif topic == tf_topic:
            for tr in msg.transforms:
                tf_buffer.set_transform(tr, "odom_compare")
                tf_edges[(tr.header.frame_id, tr.child_frame_id, "dynamic")] += 1
                if tr.header.frame_id == "odom" and tr.child_frame_id in ("base_footprint", "base_link"):
                    stamp = _header_ns(tr.header)
                    tf_odom_poses[stamp] = (
                        float(tr.transform.translation.x),
                        float(tr.transform.translation.y),
                        float(tr.transform.translation.z),
                        float(tr.transform.rotation.x),
                        float(tr.transform.rotation.y),
                        float(tr.transform.rotation.z),
                        float(tr.transform.rotation.w),
                    )
        else:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            frame_ids[topic][str(msg.header.frame_id)] += 1
            child_frame_ids[topic][str(msg.child_frame_id)] += 1
            raw_streams[topic].append({
                "timestamp_ns": _header_ns(msg.header),
                "frame_id": str(msg.header.frame_id),
                "child_frame_id": str(msg.child_frame_id),
                "x_m": float(p.x),
                "y_m": float(p.y),
                "z_m": float(p.z),
                "q_xyzw": (float(q.x), float(q.y), float(q.z), float(q.w)),
                "yaw_rad": _quat_to_yaw(q),
                "vx_mps": float(msg.twist.twist.linear.x),
                "vy_mps": float(msg.twist.twist.linear.y),
                "wz_radps": float(msg.twist.twist.angular.z),
            })

    # Discover static extrinsics relative to base_link / base_footprint
    extrinsics: dict[str, Any] = {}
    for parent, child in (
        ("base_footprint", "base_link"),
        ("base_link", "zed_camera_link"),
        ("base_link", "zed_left_camera_frame_optical"),
        ("base_link", "imu_link"),
        ("base_link", "zed_imu_link"),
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

    # Convert each stream to base-equivalent poses and SE(2)-start-aligned poses
    aligned_streams: dict[str, list[dict[str, float]]] = {}
    stream_summaries: dict[str, Any] = {}

    for label, topic in (("primary_odom", primary_topic), ("wheel_odom", wheel_topic), ("zed_odom", zed_topic)):
        raw_list = sorted(raw_streams.get(topic, []), key=lambda item: item["timestamp_ns"])
        if not raw_list:
            aligned_streams[label] = []
            stream_summaries[label] = {"topic": topic, "available": False, "count": 0}
            continue
        dominant_child = child_frame_ids[topic].most_common(1)[0][0]
        base_converted = []
        extrinsic_note = f"native {dominant_child} (planar XY identical to base_link)"
        if dominant_child not in ("base_link", "base_footprint", ""):
            try:
                tr_base_to_child = tf_buffer.lookup_transform("base_link", dominant_child, Time(seconds=0))
                mat_base_to_child = _transform_to_matrix(tr_base_to_child)
                mat_child_to_base = np.linalg.inv(mat_base_to_child)
                for item in raw_list:
                    mat_odom_child = _pose_to_matrix(item["x_m"], item["y_m"], item["z_m"], item["q_xyzw"])
                    mat_odom_base = mat_odom_child @ mat_child_to_base
                    bx, by, bz, byaw = _matrix_to_xy_yaw(mat_odom_base)
                    base_converted.append({
                        **item,
                        "x_m": bx,
                        "y_m": by,
                        "z_m": bz,
                        "yaw_rad": byaw,
                    })
                extrinsic_note = (
                    f"converted from {dominant_child} to base_link using static TF "
                    f"inv(T_base_link->{dominant_child})"
                )
            except Exception as exc:
                base_converted = list(raw_list)
                extrinsic_note = f"raw {dominant_child} (static TF to base_link unavailable: {exc})"
        else:
            base_converted = list(raw_list)

        aligned = _se2_relative_to_start(base_converted)
        aligned_streams[label] = aligned
        stream_summaries[label] = {
            "topic": topic,
            **_summarize_stream(raw_list, aligned, frame_ids[topic], child_frame_ids[topic], extrinsic_note),
        }

    # Check primary odom vs TF internal consistency
    primary_raw = sorted(raw_streams.get(primary_topic, []), key=lambda item: item["timestamp_ns"])
    shared_tf_stamps = [item["timestamp_ns"] for item in primary_raw if item["timestamp_ns"] in tf_odom_poses]
    tf_residuals = []
    for item in primary_raw:
        tf_pose = tf_odom_poses.get(item["timestamp_ns"])
        if tf_pose is None:
            continue
        tf_vec = np.array(tf_pose, dtype=np.float64)
        odom_vec = np.array([item["x_m"], item["y_m"], item["z_m"], *item["q_xyzw"]], dtype=np.float64)
        tf_residuals.append(float(np.max(np.abs(tf_vec - odom_vec))))

    comparisons: dict[str, Any] = {}
    ref_aligned = aligned_streams.get("primary_odom", [])
    for label in ("wheel_odom", "zed_odom"):
        if ref_aligned and aligned_streams.get(label):
            comp = _interpolate_against_reference(ref_aligned, aligned_streams[label], sync_tolerance_ns)
            comparisons[f"{label}_vs_primary_odom"] = comp
        else:
            comparisons[f"{label}_vs_primary_odom"] = {"matched_samples": 0, "reason": "stream_unavailable"}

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
        "streams": stream_summaries,
        "extrinsics": extrinsics,
        "primary_odom_vs_tf_consistency": {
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

    # Panel 3: XY drift vs primary odom
    ax_err = axes[1, 0]
    for comp_key, color, label in (
        ("wheel_odom_vs_primary_odom", "#15803d", "Wheel vs Primary XY error"),
        ("zed_odom_vs_primary_odom", "#dc2626", "ZED (base) vs Primary XY error"),
    ):
        tr = traces.get(comp_key)
        if tr:
            ax_err.plot(tr["t_rel_s"], tr["xy_error_m"], color=color, linewidth=1.5, label=label)
    ax_err.set_title("Aligned XY discrepancy vs primary odom")
    ax_err.set_xlabel("Time (s)")
    ax_err.set_ylabel("XY error (m)")
    ax_err.grid(True, alpha=0.3)
    if traces:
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

    summary_lines = []
    for key in ("primary_odom", "wheel_odom", "zed_odom"):
        s = report["streams"].get(key, {})
        if s.get("available"):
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
    out_dir.mkdir(parents=True, exist_ok=True)
    report, series = compare_odometry_streams(
        args.bag,
        primary_topic=args.primary_topic,
        wheel_topic=args.wheel_topic,
        zed_topic=args.zed_topic,
        tf_topic=args.tf_topic,
        tf_static_topic=args.tf_static_topic,
    )
    json_path = out_dir / "odometry_comparison.json"
    png_path = out_dir / "odometry_comparison.png"
    json_path.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    render_odometry_comparison_plot(report, series, png_path)
    print(json.dumps({"json": str(json_path), "png": str(png_path), "streams": {k: v.get("count", 0) for k, v in report["streams"].items()}}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
