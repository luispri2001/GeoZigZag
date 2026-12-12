"""GNSS/RTK-assisted SE(2)/ENU trajectory alignment, drift correction, and fallback logic."""

from __future__ import annotations

import bisect
import json
import math
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from .field_survey.geography import enu_to_wgs84, row_basis
from .geometry import ll_to_xy, normalize_angle
from .phase2_odom_validity import DEFAULT_PARAMS as ODOM_VALIDITY_DEFAULTS, Source, _hard_boundaries


DEFAULT_GNSS_ALIGNMENT_CONFIG: dict[str, Any] = {
    "mode": "auto",  # auto | require | disable
    "base_frame": "base_link",
    "antenna_frame": "ublox_rtk_link",
    "fallback_antenna_frames": ["ublox_rtk_link", "ublox_rtk_base_link", "gps", "gnss_link"],
    "source_selection": "evidence_based",  # evidence_based | primary_preferred | best_gnss_rmse
    "max_odom_interp_gap_ns": 250_000_000,
    "min_alignment_pairs": 5,
    "min_alignment_baseline_m": 1.5,
    "min_pair_baseline_m": 0.5,
    "min_inlier_fraction": 0.5,
    "max_alignment_yaw_uncertainty_deg": 8.0,
    "max_acceptable_rigid_rmse_rtk_m": 2.5,
    "max_acceptable_rigid_rmse_standard_m": 6.0,
    "drift_trigger_rmse_m": 0.25,
    "drift_smoothing_sigma_s": 5.0,
    "drift_knot_spacing_s": 2.0,
    "drift_max_rate_mps": 0.6,
    "outage_drift_rate_m_per_m": 0.03,
    "outage_yaw_drift_deg_per_m": 0.4,
    "max_unbridged_outage_coast_m": 1.0,
    "max_observation_pos_uncertainty_m": 0.75,
    "ransac_seed": 20261210,
}

_TIER_SIGMA_FLOOR_M = {
    "rtk_fixed": 0.02,
    "rtk_float": 0.15,
    "standard_gnss": 1.0,
}
_TIER_SCALE_WEIGHT = {
    "rtk_fixed": 1.0,
    "rtk_float": 0.5,
    "standard_gnss": 0.15,
}
_TIER_INLIER_FLOOR_M = {
    "rtk_fixed": 0.35,
    "rtk_float": 0.90,
    "standard_gnss": 2.50,
}


def _wrap_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _transform_msg_to_matrix(tr: Any) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    q = tr.transform.rotation
    t = tr.transform.translation
    mat[:3, :3] = Rotation.from_quat([float(q.x), float(q.y), float(q.z), float(q.w)]).as_matrix()
    mat[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return mat


def resolve_antenna_lever_arm_from_bag(
    bag_path: Path,
    *,
    base_frame: str = "base_link",
    gnss_frame: str = "ublox_rtk_link",
    tf_static_topic: str = "/tf_static",
    fallback_frames: tuple[str, ...] = ("ublox_rtk_link", "ublox_rtk_base_link", "gps", "gnss_link"),
    override_xyz_m: list[float] | tuple[float, float, float] | None = None,
) -> dict[str, Any]:
    """Resolve static transform `base_frame -> gnss_frame` from `/tf_static` (with explicit fallback)."""
    if override_xyz_m is not None:
        xyz = [float(override_xyz_m[0]), float(override_xyz_m[1]), float(override_xyz_m[2])]
        return {
            "resolved": True,
            "source": "config_override",
            "base_frame": base_frame,
            "gnss_frame": gnss_frame,
            "translation_xyz_m": xyz,
            "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
            "chain_edges": [],
        }

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    resolved = Path(bag_path).expanduser().resolve(strict=True)
    storage_uri = resolved.parent if resolved.is_file() else resolved
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(storage_uri), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if tf_static_topic not in types:
        return {
            "resolved": False,
            "source": "tf_static_unavailable_zero_fallback",
            "base_frame": base_frame,
            "gnss_frame": gnss_frame,
            "translation_xyz_m": [0.0, 0.0, 0.0],
            "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
            "chain_edges": [],
        }

    tf_cls = get_message(types[tf_static_topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[tf_static_topic]))
    edges: dict[tuple[str, str], np.ndarray] = {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != tf_static_topic:
            continue
        msg = deserialize_message(raw, tf_cls)
        for tr in msg.transforms:
            p = str(tr.header.frame_id).lstrip("/")
            c = str(tr.child_frame_id).lstrip("/")
            edges[(p, c)] = _transform_msg_to_matrix(tr)

    adj: dict[str, list[tuple[str, str, np.ndarray]]] = {}
    for (p, c), mat in edges.items():
        adj.setdefault(p, []).append((c, f"{p}->{c}", mat))
        adj.setdefault(c, []).append((p, f"inv({p}->{c})", np.linalg.inv(mat)))

    candidates = [gnss_frame.lstrip("/")] + [f.lstrip("/") for f in fallback_frames if f.lstrip("/") != gnss_frame.lstrip("/")]
    start = base_frame.lstrip("/")
    for target in candidates:
        if start == target:
            return {
                "resolved": True,
                "source": "identity",
                "base_frame": start,
                "gnss_frame": target,
                "translation_xyz_m": [0.0, 0.0, 0.0],
                "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
                "chain_edges": [],
            }
        queue: list[tuple[str, np.ndarray, list[str]]] = [(start, np.eye(4, dtype=np.float64), [])]
        visited = {start}
        while queue:
            cur, cur_mat, path_edges = queue.pop(0)
            if cur == target:
                rot = Rotation.from_matrix(cur_mat[:3, :3]).as_quat()
                return {
                    "resolved": True,
                    "source": "tf_static",
                    "base_frame": start,
                    "gnss_frame": target,
                    "translation_xyz_m": [float(v) for v in cur_mat[:3, 3]],
                    "rotation_xyzw": [float(v) for v in rot],
                    "chain_edges": path_edges,
                }
            for nxt, label, edge_mat in adj.get(cur, []):
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append((nxt, cur_mat @ edge_mat, path_edges + [label]))

    return {
        "resolved": False,
        "source": "tf_static_frame_not_found_zero_fallback",
        "base_frame": start,
        "gnss_frame": gnss_frame.lstrip("/"),
        "translation_xyz_m": [0.0, 0.0, 0.0],
        "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "chain_edges": [],
    }


def audit_existing_map_odom_tf(
    bag_path: Path,
    *,
    tf_topic: str = "/tf",
    tf_static_topic: str = "/tf_static",
) -> dict[str, Any]:
    """Audit existing `map -> odom` / `map -> utm` transforms without trusting them blindly."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    resolved = Path(bag_path).expanduser().resolve(strict=True)
    storage_uri = resolved.parent if resolved.is_file() else resolved
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(storage_uri), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    dynamic_map_odom: list[tuple[int, float, float, float]] = []
    static_map_edges: list[str] = []
    tf_cls = get_message(types[tf_topic]) if tf_topic in types else None
    tf_static_cls = get_message(types[tf_static_topic]) if tf_static_topic in types else None

    tf_topics = sorted(topic for topic in (tf_topic, tf_static_topic) if topic in types)
    if tf_topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=tf_topics))

    if tf_cls or tf_static_cls:
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            if topic == tf_topic and tf_cls is not None:
                msg = deserialize_message(raw, tf_cls)
                for tr in msg.transforms:
                    if str(tr.header.frame_id).lstrip("/") == "map" and str(tr.child_frame_id).lstrip("/") == "odom":
                        q = tr.transform.rotation
                        t = tr.transform.translation
                        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                        stamp = int(tr.header.stamp.sec) * 1_000_000_000 + int(tr.header.stamp.nanosec)
                        dynamic_map_odom.append((stamp, float(t.x), float(t.y), yaw))
            elif topic == tf_static_topic and tf_static_cls is not None:
                msg = deserialize_message(raw, tf_static_cls)
                for tr in msg.transforms:
                    p = str(tr.header.frame_id).lstrip("/")
                    c = str(tr.child_frame_id).lstrip("/")
                    if p == "map" or c == "map":
                        edge = f"{p}->{c}"
                        if edge not in static_map_edges:
                            static_map_edges.append(edge)

    max_step_m = 0.0
    if len(dynamic_map_odom) >= 2:
        max_step_m = max(
            math.hypot(b[1] - a[1], b[2] - a[2])
            for a, b in zip(dynamic_map_odom, dynamic_map_odom[1:])
        )
    return {
        "map_odom_present": bool(dynamic_map_odom) or ("map->odom" in static_map_edges),
        "map_odom_dynamic_count": len(dynamic_map_odom),
        "map_static_edges": static_map_edges,
        "map_odom_max_step_m": float(max_step_m),
        "trusted_automatically": False,
        "audit_note": (
            "navsat_transform_node/ekf_map outputs depend on magnetometer yaw and unvetted GPS fixes; "
            "rejected as automatic truth and superseded by quality-vetted GNSS/RTK ENU alignment."
        ),
    }


def select_enu_origin(epochs: list[dict[str, Any]]) -> list[float] | None:
    """Select deterministic WGS84 `[lat, lon]` ENU origin from highest quality accepted tier."""
    accepted = [ep for ep in epochs if ep.get("accepted")]
    if not accepted:
        return None
    for tier in ("rtk_fixed", "rtk_float", "standard_gnss"):
        subset = [ep for ep in accepted if ep.get("tier") == tier]
        if subset:
            lats = sorted(float(ep["lat_deg"]) for ep in subset)
            lons = sorted(float(ep["lon_deg"]) for ep in subset)
            mid = len(lats) // 2
            if len(lats) % 2 == 1:
                return [lats[mid], lons[mid]]
            return [0.5 * (lats[mid - 1] + lats[mid]), 0.5 * (lons[mid - 1] + lons[mid])]
    return None


def _split_continuous_odom_segments(odom_poses: list[dict[str, Any]]) -> list[list[dict[str, Any]]]:
    """Partition odometry stream at hard gaps or position jumps so localization resets are never bridged."""
    if not odom_poses:
        return []
    ordered = sorted(odom_poses, key=lambda p: int(p["timestamp_ns"]))
    src = Source(
        name="odom",
        t=np.array([p["timestamp_ns"] / 1e9 for p in ordered], dtype=np.float64),
        xy=np.array([[float(p["x_m"]), float(p["y_m"])] for p in ordered], dtype=np.float64),
        yaw=np.array([float(p["yaw_rad"]) for p in ordered], dtype=np.float64),
    )
    boundaries = _hard_boundaries(src, ODOM_VALIDITY_DEFAULTS)
    if not boundaries:
        return [ordered]
    cut_ns = sorted({int(round(b["t_s"] * 1e9)) for b in boundaries})
    segments: list[list[dict[str, Any]]] = []
    cur: list[dict[str, Any]] = []
    cut_idx = 0
    for pose in ordered:
        t_ns = int(pose["timestamp_ns"])
        while cut_idx < len(cut_ns) and t_ns >= cut_ns[cut_idx]:
            if cur:
                segments.append(cur)
                cur = []
            cut_idx += 1
        cur.append(pose)
    if cur:
        segments.append(cur)
    return [seg for seg in segments if len(seg) >= 2]


def _interp_odom_pose(
    stamps: list[int],
    poses: list[dict[str, Any]],
    unwrapped_yaw: np.ndarray,
    target_ns: int,
    max_gap_ns: int,
) -> tuple[float, float, float] | None:
    """Linearly interpolate (x, y, yaw) inside a continuous odom segment without extrapolation."""
    if not stamps or target_ns < stamps[0] or target_ns > stamps[-1]:
        return None
    idx = bisect.bisect_left(stamps, target_ns)
    if idx < len(stamps) and stamps[idx] == target_ns:
        return float(poses[idx]["x_m"]), float(poses[idx]["y_m"]), float(poses[idx]["yaw_rad"])
    if idx == 0 or idx >= len(stamps):
        return None
    t0, t1 = stamps[idx - 1], stamps[idx]
    if t1 - t0 > max_gap_ns or t1 == t0:
        return None
    alpha = (target_ns - t0) / (t1 - t0)
    p0, p1 = poses[idx - 1], poses[idx]
    x = float(p0["x_m"]) + alpha * (float(p1["x_m"]) - float(p0["x_m"]))
    y = float(p0["y_m"]) + alpha * (float(p1["y_m"]) - float(p0["y_m"]))
    yaw = _wrap_rad(float(unwrapped_yaw[idx - 1]) + alpha * float(unwrapped_yaw[idx] - unwrapped_yaw[idx - 1]))
    return x, y, yaw


def _weighted_kabsch_se2(
    src_xy: np.ndarray,
    dst_xy: np.ndarray,
    weights: np.ndarray,
    *,
    prior_yaw: float | None = None,
    prior_weight: float = 0.0,
) -> tuple[float, np.ndarray, float]:
    """Solve weighted rigid SE(2) (scale=1.0) mapping `dst ~ R(dpsi) @ src + t`, plus diagnostic scale."""
    w = np.asarray(weights, dtype=np.float64)
    w_sum = float(w.sum())
    if w_sum <= 1e-12:
        raise ValueError("Total weight must be positive.")
    a_bar = (w[:, None] * src_xy).sum(axis=0) / w_sum
    b_bar = (w[:, None] * dst_xy).sum(axis=0) / w_sum
    a_c = src_xy - a_bar
    b_c = dst_xy - b_bar
    num = float(np.sum(w * (a_c[:, 0] * b_c[:, 1] - a_c[:, 1] * b_c[:, 0])))
    den = float(np.sum(w * (a_c[:, 0] * b_c[:, 0] + a_c[:, 1] * b_c[:, 1])))
    if prior_yaw is not None and prior_weight > 0.0:
        num += prior_weight * math.sin(prior_yaw)
        den += prior_weight * math.cos(prior_yaw)
    dpsi = math.atan2(num, den)
    c, s = math.cos(dpsi), math.sin(dpsi)
    rot_a = np.column_stack([c * a_c[:, 0] - s * a_c[:, 1], s * a_c[:, 0] + c * a_c[:, 1]])
    denom_scale = float(np.sum(w * (a_c[:, 0] ** 2 + a_c[:, 1] ** 2)))
    diag_scale = float(np.sum(w * (rot_a[:, 0] * b_c[:, 0] + rot_a[:, 1] * b_c[:, 1])) / denom_scale) if denom_scale > 1e-9 else 1.0
    t = np.array([b_bar[0] - (c * a_bar[0] - s * a_bar[1]), b_bar[1] - (s * a_bar[0] + c * a_bar[1])], dtype=np.float64)
    return float(dpsi), t, float(diag_scale)


def _apply_se2(xy: np.ndarray, dpsi: float, t: np.ndarray) -> np.ndarray:
    c, s = math.cos(dpsi), math.sin(dpsi)
    return np.column_stack([c * xy[:, 0] - s * xy[:, 1] + t[0], s * xy[:, 0] + c * xy[:, 1] + t[1]])


def _pair_baseline_m(xy: np.ndarray) -> float:
    if len(xy) < 2:
        return 0.0
    diff = xy[:, None, :] - xy[None, :, :]
    dists = np.hypot(diff[:, :, 0], diff[:, :, 1])
    return float(np.max(dists))


def _lag1_vector_autocorr(residuals: np.ndarray) -> float:
    """Compute lag-1 autocorrelation of 2D residual vectors to separate smooth drift from white noise."""
    if len(residuals) < 6:
        return 0.0
    norm2 = float(np.sum(residuals ** 2))
    if norm2 <= 1e-12:
        return 0.0
    r0 = residuals[:-1]
    r1 = residuals[1:]
    dot = float(np.sum(r0 * r1))
    d0 = float(np.sum(r0 ** 2))
    d1 = float(np.sum(r1 ** 2))
    denom = math.sqrt(max(1e-12, d0 * d1))
    return float(dot / denom)


def _fit_drift_correction_knots(
    pairs: list[dict[str, Any]],
    seg_stamps: list[int],
    seg_poses: list[dict[str, Any]],
    seg_yaw_unwrapped: np.ndarray,
    global_dpsi: float,
    global_t: np.ndarray,
    lever_xy: tuple[float, float],
    cfg: dict[str, Any],
) -> dict[str, Any] | None:
    """Fit smooth time-varying SE(2) drift knots and verify smooth motion & RMSE improvement."""
    if len(pairs) < 8:
        return None
    t_pairs = np.array([p["t_s"] for p in pairs], dtype=np.float64)
    src_ant = np.array([[p["x_ant_odom"], p["y_ant_odom"]] for p in pairs], dtype=np.float64)
    dst_ant = np.array([[p["e_m"], p["n_m"]] for p in pairs], dtype=np.float64)
    base_odom_p = np.array([[p["x_base_odom"], p["y_base_odom"]] for p in pairs], dtype=np.float64)
    yaw_odom_p = np.array([p["yaw_base_odom"] for p in pairs], dtype=np.float64)
    w_p = np.array([p["weight"] for p in pairs], dtype=np.float64)

    sigma_t = float(cfg["drift_smoothing_sigma_s"])
    knot_step = max(0.5, float(cfg["drift_knot_spacing_s"]))
    t0_s = seg_stamps[0] / 1e9
    t1_s = seg_stamps[-1] / 1e9
    n_knots = max(3, min(200, int(math.ceil((t1_s - t0_s) / knot_step)) + 1))
    knot_times_s = np.linspace(t0_s, t1_s, n_knots)

    knot_dpsi: list[float] = []
    knot_drift_enu: list[list[float]] = []
    lx, ly = lever_xy

    # Solve local weighted Kabsch yaw at each GNSS-supported knot, then smooth base drift residuals
    for tk in knot_times_s:
        kw = w_p * np.exp(-0.5 * ((t_pairs - tk) / sigma_t) ** 2)
        if float(kw.sum()) <= 1e-12:
            # Outside GNSS data density: fall back smoothly to global_dpsi prior
            knot_dpsi.append(global_dpsi)
            continue
        w_sum = float(kw.sum())
        a_bar = (kw[:, None] * src_ant).sum(axis=0) / w_sum
        spread_var = float(np.sum(kw * np.sum((src_ant - a_bar) ** 2, axis=1)) / w_sum)
        # Soft Tikhonov prior toward global_dpsi when local lever baseline is short
        prior_w = w_sum * max(0.05, 1.5 - spread_var)
        dpsi_k, _, _ = _weighted_kabsch_se2(src_ant, dst_ant, kw, prior_yaw=global_dpsi, prior_weight=prior_w)
        knot_dpsi.append(dpsi_k)

    knot_dpsi_unwrapped = np.unwrap(np.array(knot_dpsi, dtype=np.float64))

    # Implied base ENU position residuals at each pair
    dpsi_at_pairs = np.interp(t_pairs, knot_times_s, knot_dpsi_unwrapped)
    c_rig, s_rig = math.cos(global_dpsi), math.sin(global_dpsi)
    rig_base = np.column_stack([
        c_rig * base_odom_p[:, 0] - s_rig * base_odom_p[:, 1] + global_t[0],
        s_rig * base_odom_p[:, 0] + c_rig * base_odom_p[:, 1] + global_t[1],
    ])
    implied_base_enu = np.empty_like(base_odom_p)
    for idx in range(len(pairs)):
        yaw_enu = yaw_odom_p[idx] + dpsi_at_pairs[idx]
        ca, sa = math.cos(yaw_enu), math.sin(yaw_enu)
        implied_base_enu[idx, 0] = dst_ant[idx, 0] - (ca * lx - sa * ly)
        implied_base_enu[idx, 1] = dst_ant[idx, 1] - (sa * lx + ca * ly)
    raw_drift_vec = implied_base_enu - rig_base

    # Fit smooth kernel-weighted base drift at each knot time (linear blend over gaps)
    for tk in knot_times_s:
        kw = w_p * np.exp(-0.5 * ((t_pairs - tk) / sigma_t) ** 2)
        if float(kw.sum()) <= 1e-12:
            knot_drift_enu.append([
                float(np.interp(tk, t_pairs, raw_drift_vec[:, 0])),
                float(np.interp(tk, t_pairs, raw_drift_vec[:, 1])),
            ])
        else:
            dv = (kw[:, None] * raw_drift_vec).sum(axis=0) / float(kw.sum())
            knot_drift_enu.append([float(dv[0]), float(dv[1])])

    drift_arr = np.array(knot_drift_enu, dtype=np.float64)
    # Verify smoothness rate of drift correction
    dt_knots = np.maximum(1e-3, np.diff(knot_times_s))
    drift_step = np.hypot(np.diff(drift_arr[:, 0]), np.diff(drift_arr[:, 1]))
    max_corr_speed = float(np.max(drift_step / dt_knots))
    if max_corr_speed > float(cfg["drift_max_rate_mps"]):
        return None

    # Evaluate post-fit RMSE on all pairs
    dx_corr = np.interp(t_pairs, knot_times_s, drift_arr[:, 0])
    dy_corr = np.interp(t_pairs, knot_times_s, drift_arr[:, 1])
    pred_ant = np.empty_like(dst_ant)
    for idx in range(len(pairs)):
        yaw_enu = yaw_odom_p[idx] + dpsi_at_pairs[idx]
        ca, sa = math.cos(yaw_enu), math.sin(yaw_enu)
        pred_ant[idx, 0] = rig_base[idx, 0] + dx_corr[idx] + (ca * lx - sa * ly)
        pred_ant[idx, 1] = rig_base[idx, 1] + dy_corr[idx] + (sa * lx + ca * ly)
    post_err = np.hypot(dst_ant[:, 0] - pred_ant[:, 0], dst_ant[:, 1] - pred_ant[:, 1])
    post_rmse = float(np.sqrt(np.mean(post_err ** 2)))

    return {
        "knot_times_s": [float(v) for v in knot_times_s],
        "knot_dpsi_rad": [float(v) for v in knot_dpsi_unwrapped],
        "knot_drift_east_m": [float(v) for v in drift_arr[:, 0]],
        "knot_drift_north_m": [float(v) for v in drift_arr[:, 1]],
        "max_correction_speed_mps": max_corr_speed,
        "post_fit_rmse_m": post_rmse,
        "post_fit_max_error_m": float(np.max(post_err)),
    }


def _evaluate_se2_at_time(
    timestamp_ns: int,
    alignment: dict[str, Any],
    base_odom_pose: tuple[float, float] | None,
) -> tuple[float, float, float]:
    """Return instantaneous rigid transform `(dpsi_rad, tx, ty)` about the local `odom` origin at `timestamp_ns`."""
    dpsi0 = float(alignment["yaw_offset_rad"])
    t0 = alignment["translation_enu_m"]
    tx0, ty0 = float(t0[0]), float(t0[1])
    drift = alignment.get("drift_model")
    if drift is None or base_odom_pose is None:
        return dpsi0, tx0, ty0

    t_s = timestamp_ns / 1e9
    kt = drift["knot_times_s"]
    dpsi_t = float(np.interp(t_s, kt, drift["knot_dpsi_rad"]))
    dx = float(np.interp(t_s, kt, drift["knot_drift_east_m"]))
    dy = float(np.interp(t_s, kt, drift["knot_drift_north_m"]))

    bx, by = float(base_odom_pose[0]), float(base_odom_pose[1])
    c0, s0 = math.cos(dpsi0), math.sin(dpsi0)
    base_enu_x = c0 * bx - s0 * by + tx0 + dx
    base_enu_y = s0 * bx + c0 * by + ty0 + dy
    ct, st = math.cos(dpsi_t), math.sin(dpsi_t)
    # Pivot rotation R(dpsi_t) at robot base_odom_pose so rotated RGB-D points remain exact around sensor
    tx_eff = base_enu_x - (ct * bx - st * by)
    ty_eff = base_enu_y - (st * bx + ct * by)
    return _wrap_rad(dpsi_t), float(tx_eff), float(ty_eff)


def _align_segment_to_gnss_enu(
    seg_id: int,
    seg_poses: list[dict[str, Any]],
    accepted_epochs: list[dict[str, Any]],
    origin_lat: float,
    origin_lon: float,
    lever_xy: tuple[float, float],
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Align one continuous odometry segment to ENU using robust SE(2) and optional smooth drift correction."""
    stamps = [int(p["timestamp_ns"]) for p in seg_poses]
    yaw_unwrapped = np.unwrap([float(p["yaw_rad"]) for p in seg_poses])
    max_gap_ns = int(cfg["max_odom_interp_gap_ns"])
    lx, ly = lever_xy
    t_seg0, t_seg1 = stamps[0], stamps[-1]

    pairs: list[dict[str, Any]] = []
    heading_samples: list[tuple[float, float]] = []
    for ep in accepted_epochs:
        ts_ns = int(ep["timestamp_ns"])
        if ts_ns < t_seg0 or ts_ns > t_seg1:
            continue
        interp = _interp_odom_pose(stamps, seg_poses, yaw_unwrapped, ts_ns, max_gap_ns)
        if interp is None:
            continue
        xb, yb, yaw_b = interp
        cb, sb = math.cos(yaw_b), math.sin(yaw_b)
        x_ant = xb + cb * lx - sb * ly
        y_ant = yb + sb * lx + cb * ly
        e_m, n_m = ll_to_xy(float(ep["lat_deg"]), float(ep["lon_deg"]), origin_lat, origin_lon)
        tier = str(ep["tier"])
        sigma_h = float(ep["h_acc_m"]) if ep.get("h_acc_m") is not None else _TIER_SIGMA_FLOOR_M[tier]
        sigma_eff = max(sigma_h, _TIER_SIGMA_FLOOR_M[tier])
        w = _TIER_SCALE_WEIGHT[tier] / (sigma_eff ** 2)
        pairs.append({
            "timestamp_ns": ts_ns,
            "t_s": ts_ns / 1e9,
            "tier": tier,
            "h_acc_m": sigma_h,
            "sigma_eff_m": sigma_eff,
            "inlier_thresh_m": max(3.0 * sigma_eff, _TIER_INLIER_FLOOR_M[tier]),
            "weight": w,
            "x_base_odom": xb,
            "y_base_odom": yb,
            "yaw_base_odom": yaw_b,
            "x_ant_odom": x_ant,
            "y_ant_odom": y_ant,
            "e_m": float(e_m),
            "n_m": float(n_m),
        })
        if ep.get("valid_vehicle_heading_deg_cw_north") is not None:
            yaw_enu = _wrap_rad(math.pi / 2.0 - math.radians(float(ep["valid_vehicle_heading_deg_cw_north"])))
            dpsi_obs = _wrap_rad(yaw_enu - yaw_b)
            h_unc = max(0.5, float(ep.get("heading_uncertainty_deg") or 2.0))
            heading_samples.append((dpsi_obs, 1.0 / (math.radians(h_unc) ** 2)))

    base_res: dict[str, Any] = {
        "segment_id": seg_id,
        "start_ns": t_seg0,
        "end_ns": t_seg1,
        "duration_s": (t_seg1 - t_seg0) / 1e9,
        "pair_count": len(pairs),
        "valid_heading_observations": len(heading_samples),
        "valid": False,
    }
    if not pairs:
        return {**base_res, "reason": "no_overlapping_accepted_gnss"}

    src = np.array([[p["x_ant_odom"], p["y_ant_odom"]] for p in pairs], dtype=np.float64)
    dst = np.array([[p["e_m"], p["n_m"]] for p in pairs], dtype=np.float64)
    weights = np.array([p["weight"] for p in pairs], dtype=np.float64)
    thresh = np.array([p["inlier_thresh_m"] for p in pairs], dtype=np.float64)
    baseline_m = _pair_baseline_m(src)
    dominant_tier = "rtk_fixed" if any(p["tier"] == "rtk_fixed" for p in pairs) else (
        "rtk_float" if any(p["tier"] == "rtk_float" for p in pairs) else "standard_gnss"
    )
    max_rigid_rmse = float(
        cfg["max_acceptable_rigid_rmse_rtk_m"]
        if dominant_tier in ("rtk_fixed", "rtk_float")
        else cfg["max_acceptable_rigid_rmse_standard_m"]
    )
    min_pairs = int(cfg["min_alignment_pairs"])
    min_baseline = float(cfg["min_alignment_baseline_m"])

    # Compute optional validated vehicle heading prior
    heading_dpsi: float | None = None
    heading_yaw_unc_deg: float | None = None
    if heading_samples:
        sw_sin = sum(w * math.sin(a) for a, w in heading_samples)
        sw_cos = sum(w * math.cos(a) for a, w in heading_samples)
        sw_tot = sum(w for _, w in heading_samples)
        heading_dpsi = math.atan2(sw_sin, sw_cos)
        heading_yaw_unc_deg = math.degrees(1.0 / math.sqrt(max(1e-9, sw_tot)))

    if len(pairs) < min_pairs or baseline_m < min_baseline:
        if heading_dpsi is not None and heading_yaw_unc_deg is not None and heading_yaw_unc_deg <= float(cfg["max_alignment_yaw_uncertainty_deg"]):
            # Pure dual-antenna/moving-baseline heading + weighted translation
            c, s = math.cos(heading_dpsi), math.sin(heading_dpsi)
            rot_src = np.column_stack([c * src[:, 0] - s * src[:, 1], s * src[:, 0] + c * src[:, 1]])
            res_vecs = dst - rot_src
            med_t = np.median(res_vecs, axis=0)
            dists = np.hypot(res_vecs[:, 0] - med_t[0], res_vecs[:, 1] - med_t[1])
            inlier_mask = dists <= np.maximum(thresh, 0.5)
            if int(inlier_mask.sum()) == 0:
                return {**base_res, "reason": "gnss_translation_outliers_no_inliers"}
            w_in = weights[inlier_mask]
            t_est = np.sum(w_in[:, None] * res_vecs[inlier_mask], axis=0) / float(w_in.sum())
            errs = np.hypot(res_vecs[inlier_mask, 0] - t_est[0], res_vecs[inlier_mask, 1] - t_est[1])
            rmse = float(np.sqrt(np.mean(errs ** 2)))
            if rmse > max_rigid_rmse:
                return {**base_res, "reason": "gnss_odom_inconsistent_high_rmse", "rigid_rmse_m": rmse}
            return {
                **base_res,
                "valid": True,
                "mode": "gnss_heading_plus_translation_enu",
                "baseline_m": baseline_m,
                "inlier_count": int(inlier_mask.sum()),
                "inlier_fraction": float(inlier_mask.mean()),
                "yaw_offset_rad": float(heading_dpsi),
                "yaw_offset_deg": math.degrees(heading_dpsi),
                "translation_enu_m": [float(t_est[0]), float(t_est[1])],
                "diagnostic_scale_ratio": 1.0,
                "yaw_uncertainty_deg": float(heading_yaw_unc_deg),
                "translation_uncertainty_m": float(1.0 / math.sqrt(max(1e-9, float(w_in.sum())))),
                "rigid_rmse_m": rmse,
                "final_rmse_m": rmse,
                "max_inlier_error_m": float(np.max(errs)),
                "drift_model": None,
                "used_vehicle_heading": True,
            }
        reason = "single_or_too_few_gnss_fixes" if len(pairs) < min_pairs else "heading_unobservable_insufficient_baseline"
        return {**base_res, "baseline_m": baseline_m, "reason": reason}

    # RANSAC 2-point hypotheses for SE(2)
    min_pair_bl = float(cfg["min_pair_baseline_m"])
    n = len(pairs)
    all_hypotheses: list[tuple[int, int]] = []
    for i in range(n):
        for j in range(i + 1, n):
            if math.hypot(src[j, 0] - src[i, 0], src[j, 1] - src[i, 1]) >= min_pair_bl:
                all_hypotheses.append((i, j))
    if not all_hypotheses:
        return {**base_res, "baseline_m": baseline_m, "reason": "heading_unobservable_insufficient_pair_baseline"}

    if len(all_hypotheses) > 400:
        rng = np.random.default_rng(int(cfg["ransac_seed"]) + seg_id)
        chosen = rng.choice(len(all_hypotheses), size=400, replace=False)
        hypotheses = [all_hypotheses[int(idx)] for idx in chosen]
    else:
        hypotheses = all_hypotheses

    def _run_ransac(thresh_arr: np.ndarray) -> tuple[float, np.ndarray, np.ndarray, np.ndarray]:
        best_score = (-1.0, -1e18)
        best_mask = np.zeros(n, dtype=bool)
        for i, j in hypotheses:
            ds_x, ds_y = src[j, 0] - src[i, 0], src[j, 1] - src[i, 1]
            dd_x, dd_y = dst[j, 0] - dst[i, 0], dst[j, 1] - dst[i, 1]
            dpsi_h = _wrap_rad(math.atan2(dd_y, dd_x) - math.atan2(ds_y, ds_x))
            c_h, s_h = math.cos(dpsi_h), math.sin(dpsi_h)
            mid_sx, mid_sy = 0.5 * (src[i, 0] + src[j, 0]), 0.5 * (src[i, 1] + src[j, 1])
            mid_dx, mid_dy = 0.5 * (dst[i, 0] + dst[j, 0]), 0.5 * (dst[i, 1] + dst[j, 1])
            t_h = np.array([mid_dx - (c_h * mid_sx - s_h * mid_sy), mid_dy - (s_h * mid_sx + c_h * mid_sy)], dtype=np.float64)
            pred = _apply_se2(src, dpsi_h, t_h)
            err = np.hypot(dst[:, 0] - pred[:, 0], dst[:, 1] - pred[:, 1])
            mask = err <= thresh_arr
            w_score = float(weights[mask].sum())
            neg_loss = -float(np.sum(weights * np.minimum(err, thresh_arr) ** 2))
            score = (w_score, neg_loss)
            if score > best_score:
                best_score = score
                best_mask = mask

        if int(best_mask.sum()) < 2:
            return 0.0, np.zeros(2), best_mask, np.full(n, 1e9)
        dpsi_cur, t_cur, _ = _weighted_kabsch_se2(src[best_mask], dst[best_mask], weights[best_mask])
        for _ in range(10):
            pred = _apply_se2(src, dpsi_cur, t_cur)
            err = np.hypot(dst[:, 0] - pred[:, 0], dst[:, 1] - pred[:, 1])
            mask = err <= thresh_arr
            if int(mask.sum()) < 2:
                break
            sigma_in = np.array([pairs[k]["sigma_eff_m"] for k in range(n)], dtype=np.float64)[mask]
            r_norm = err[mask] / np.maximum(sigma_in, 1e-3)
            huber = np.minimum(1.0, 2.5 / np.maximum(r_norm, 1e-6))
            dpsi_cur, t_cur, _ = _weighted_kabsch_se2(src[mask], dst[mask], weights[mask] * huber)
            best_mask = mask
        pred = _apply_se2(src, dpsi_cur, t_cur)
        err = np.hypot(dst[:, 0] - pred[:, 0], dst[:, 1] - pred[:, 1])
        return dpsi_cur, t_cur, best_mask, err

    dpsi_rig, t_rig, inlier_mask, all_err = _run_ransac(thresh)
    inlier_count = int(inlier_mask.sum())
    inlier_fraction = float(inlier_count / n)
    inlier_baseline = _pair_baseline_m(src[inlier_mask]) if inlier_count >= 2 else 0.0

    inlier_err = all_err[inlier_mask] if inlier_count > 0 else all_err
    inlier_rmse = float(np.sqrt(np.mean(inlier_err ** 2)))
    all_rmse = float(np.sqrt(np.mean(all_err ** 2)))
    pred_rig_in = _apply_se2(src[inlier_mask], dpsi_rig, t_rig) if inlier_count > 0 else _apply_se2(src, dpsi_rig, t_rig)
    res_vecs_in = (dst[inlier_mask] if inlier_count > 0 else dst) - pred_rig_in
    lag1_ac = _lag1_vector_autocorr(res_vecs_in)
    med_sigma = float(np.median([p["sigma_eff_m"] for p in pairs]))

    # Check if rigid RANSAC left out a substantial fraction of epochs or exceeded rigid threshold due to smooth odom drift
    drift_model: dict[str, Any] | None = None
    drift_fallback_attempted = False
    if (
        inlier_fraction < 0.85
        or inlier_rmse > max_rigid_rmse
    ) and n >= 10:
        drift_fallback_attempted = True
        dpsi_wide, t_wide, mask_wide, err_wide = _run_ransac(np.maximum(thresh, 4.5))
        wide_count = int(mask_wide.sum())
        expands_coverage = (inlier_fraction < float(cfg["min_inlier_fraction"])) or (
            wide_count >= inlier_count + max(5, int(math.ceil(0.15 * n)))
        )
        if expands_coverage and wide_count >= max(min_pairs, int(math.ceil(0.6 * n))) and _pair_baseline_m(src[mask_wide]) >= min_baseline:
            res_wide = dst[mask_wide] - _apply_se2(src[mask_wide], dpsi_wide, t_wide)
            lag1_wide = _lag1_vector_autocorr(res_wide)
            if lag1_wide > 0.45:
                inlier_pairs = [pairs[k] for k in range(n) if mask_wide[k]]
                candidate_drift = _fit_drift_correction_knots(
                    inlier_pairs, stamps, seg_poses, yaw_unwrapped, dpsi_wide, t_wide, lever_xy, cfg
                )
                if candidate_drift is not None and candidate_drift["post_fit_rmse_m"] <= max(0.35, 3.5 * med_sigma, max_rigid_rmse * 0.5):
                    dpsi_rig, t_rig, inlier_mask = dpsi_wide, t_wide, mask_wide
                    inlier_count = wide_count
                    inlier_fraction = float(inlier_count / n)
                    inlier_baseline = _pair_baseline_m(src[inlier_mask])
                    inlier_err = err_wide[inlier_mask]
                    inlier_rmse = float(np.sqrt(np.mean(inlier_err ** 2)))
                    all_err = err_wide
                    all_rmse = float(np.sqrt(np.mean(all_err ** 2)))
                    lag1_ac = lag1_wide
                    drift_model = candidate_drift

    if inlier_count < min_pairs:
        return {**base_res, "baseline_m": baseline_m, "inlier_count": inlier_count, "inlier_fraction": inlier_fraction, "reason": "insufficient_gnss_inliers"}
    if inlier_fraction < float(cfg["min_inlier_fraction"]):
        return {**base_res, "baseline_m": baseline_m, "inlier_count": inlier_count, "inlier_fraction": inlier_fraction, "reason": "low_inlier_fraction"}
    if inlier_baseline < min_baseline:
        return {**base_res, "baseline_m": baseline_m, "inlier_baseline_m": inlier_baseline, "reason": "heading_unobservable_insufficient_inlier_baseline"}

    # Check if strict rigid succeeded on inliers, yet systematic drift remains cleanly correctable
    if (
        drift_model is None
        and inlier_count >= 10
        and inlier_rmse > float(cfg["drift_trigger_rmse_m"])
        and inlier_rmse > 2.0 * med_sigma
        and lag1_ac > 0.45
    ):
        inlier_pairs = [pairs[k] for k in range(n) if inlier_mask[k]]
        candidate_drift = _fit_drift_correction_knots(
            inlier_pairs, stamps, seg_poses, yaw_unwrapped, dpsi_rig, t_rig, lever_xy, cfg
        )
        if candidate_drift is not None and candidate_drift["post_fit_rmse_m"] <= 0.70 * inlier_rmse:
            drift_model = candidate_drift

    if drift_model is None and inlier_rmse > max_rigid_rmse:
        return {
            **base_res,
            "baseline_m": baseline_m,
            "inlier_count": inlier_count,
            "inlier_fraction": inlier_fraction,
            "rigid_rmse_m": inlier_rmse,
            "reason": "gnss_odom_inconsistent_high_rmse",
        }

    # Check validated vehicle heading consistency if present
    heading_disagreement_deg: float | None = None
    if heading_dpsi is not None:
        heading_disagreement_deg = abs(math.degrees(_wrap_rad(heading_dpsi - dpsi_rig)))

    # Diagnostic scale ratio + Cramér-Rao uncertainties
    _, _, diag_scale = _weighted_kabsch_se2(src[inlier_mask], dst[inlier_mask], weights[inlier_mask])
    w_in = weights[inlier_mask]
    w_in_sum = float(w_in.sum())
    a_bar = (w_in[:, None] * src[inlier_mask]).sum(axis=0) / w_in_sum
    r2_sum = float(np.sum(w_in * (inlier_err ** 2)))
    chi2_red = max(1.0, r2_sum / max(1, 2 * inlier_count - 3))
    moment = float(np.sum(w_in * np.sum((src[inlier_mask] - a_bar) ** 2, axis=1)))
    yaw_unc_deg = math.degrees(math.sqrt(chi2_red / max(1e-9, moment)))
    trans_unc_m = math.sqrt(chi2_red / max(1e-9, w_in_sum))

    if yaw_unc_deg > float(cfg["max_alignment_yaw_uncertainty_deg"]):
        return {
            **base_res,
            "baseline_m": baseline_m,
            "inlier_count": inlier_count,
            "inlier_fraction": inlier_fraction,
            "yaw_uncertainty_deg": yaw_unc_deg,
            "reason": "heading_uncertainty_too_high",
        }

    final_rmse = float(drift_model["post_fit_rmse_m"]) if drift_model is not None else inlier_rmse
    mode = "gnss_drift_corrected_se2_enu" if drift_model is not None else "gnss_rigid_se2_enu"
    return {
        **base_res,
        "valid": True,
        "mode": mode,
        "dominant_tier": dominant_tier,
        "baseline_m": baseline_m,
        "inlier_baseline_m": inlier_baseline,
        "inlier_count": inlier_count,
        "outlier_count": n - inlier_count,
        "inlier_fraction": inlier_fraction,
        "yaw_offset_rad": float(dpsi_rig),
        "yaw_offset_deg": math.degrees(dpsi_rig),
        "translation_enu_m": [float(t_rig[0]), float(t_rig[1])],
        "diagnostic_scale_ratio": diag_scale,
        "yaw_uncertainty_deg": float(yaw_unc_deg),
        "translation_uncertainty_m": float(trans_unc_m),
        "rigid_rmse_m": inlier_rmse,
        "rigid_all_pairs_rmse_m": all_rmse,
        "final_rmse_m": final_rmse,
        "residual_lag1_autocorr": lag1_ac,
        "max_inlier_error_m": float(drift_model["post_fit_max_error_m"] if drift_model is not None else np.max(inlier_err)),
        "drift_model": drift_model,
        "drift_fallback_triggered": drift_fallback_attempted,
        "heading_sensor_disagreement_deg": heading_disagreement_deg,
        "used_vehicle_heading": False,
    }


def align_odom_stream_to_gnss_enu(
    source_name: str,
    odom_poses: list[dict[str, Any]],
    gnss_epochs: list[dict[str, Any]],
    *,
    origin_wgs84: list[float] | tuple[float, float] | None,
    lever_arm_xyz_m: list[float] | tuple[float, float, float] = (0.0, 0.0, 0.0),
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Align one odometry stream (`odom_poses` in base_link equivalent) to local ENU."""
    cfg = {**DEFAULT_GNSS_ALIGNMENT_CONFIG, **((config or {}).get("gnss") or {})}
    accepted_epochs = [ep for ep in gnss_epochs if ep.get("accepted")]
    if origin_wgs84 is None or not accepted_epochs:
        return {
            "source_key": source_name,
            "valid": False,
            "mode": "local_odom_only",
            "reason": "no_usable_gnss_fixes",
            "segments": [],
            "enu_poses": [],
        }
    if not odom_poses:
        return {
            "source_key": source_name,
            "valid": False,
            "mode": "local_odom_only",
            "reason": "empty_odometry_stream",
            "segments": [],
            "enu_poses": [],
        }

    origin_lat, origin_lon = float(origin_wgs84[0]), float(origin_wgs84[1])
    lever_xy = (float(lever_arm_xyz_m[0]), float(lever_arm_xyz_m[1]))
    raw_segments = _split_continuous_odom_segments(odom_poses)

    seg_results: list[dict[str, Any]] = []
    valid_segments: list[tuple[list[dict[str, Any]], dict[str, Any]]] = []
    for idx, seg_poses in enumerate(raw_segments):
        res = _align_segment_to_gnss_enu(
            idx, seg_poses, accepted_epochs, origin_lat, origin_lon, lever_xy, cfg
        )
        seg_results.append(res)
        if res["valid"]:
            valid_segments.append((seg_poses, res))

    if not valid_segments:
        reasons = [r.get("reason") for r in seg_results if r.get("reason")]
        return {
            "source_key": source_name,
            "valid": False,
            "mode": "local_odom_only",
            "reason": reasons[0] if reasons else "all_segments_failed_gnss_alignment",
            "localization_reset_segments_detected": len(raw_segments),
            "aligned_segments": 0,
            "segments": seg_results,
            "enu_poses": [],
        }

    # Build ENU poses across validly aligned segments with outage distance uncertainty propagation
    accepted_stamps = sorted(int(ep["timestamp_ns"]) for ep in accepted_epochs)
    max_gap_ns = int(cfg["max_odom_interp_gap_ns"])
    drift_pos_rate = float(cfg["outage_drift_rate_m_per_m"])
    drift_yaw_rate = float(cfg["outage_yaw_drift_deg_per_m"])
    outage_gap_ns = int(round(float(((config or {}).get("gnss") or {}).get("quality", {}).get("outage_gap_s", 2.0)) * 1e9))

    enu_poses: list[dict[str, Any]] = []
    peak_outage_pos_unc_m = 0.0
    peak_outage_yaw_unc_deg = 0.0
    max_unbridged_coast_m = 0.0
    total_unbridged_outage_s = 0.0

    for seg_poses, seg_align in valid_segments:
        base_pos_unc = float(seg_align.get("final_rmse_m") or seg_align["translation_uncertainty_m"])
        base_yaw_unc = float(seg_align["yaw_uncertainty_deg"])
        seg_stamps = [int(p["timestamp_ns"]) for p in seg_poses]
        cum_dists: list[float] = [0.0]
        for idx_p in range(1, len(seg_poses)):
            cum_dists.append(
                cum_dists[-1]
                + math.hypot(
                    float(seg_poses[idx_p]["x_m"]) - float(seg_poses[idx_p - 1]["x_m"]),
                    float(seg_poses[idx_p]["y_m"]) - float(seg_poses[idx_p - 1]["y_m"]),
                )
            )
        seg_gnss_stamps = [
            t for t in accepted_stamps
            if (seg_stamps[0] - max_gap_ns) <= t <= (seg_stamps[-1] + max_gap_ns)
        ]
        first_seg_gnss_ns = seg_gnss_stamps[0] if seg_gnss_stamps else None
        last_seg_gnss_ns = seg_gnss_stamps[-1] if seg_gnss_stamps else None
        cum_first_gnss = (
            float(np.interp(first_seg_gnss_ns, seg_stamps, cum_dists))
            if first_seg_gnss_ns is not None
            else 0.0
        )
        cum_last_gnss = (
            float(np.interp(last_seg_gnss_ns, seg_stamps, cum_dists))
            if last_seg_gnss_ns is not None
            else cum_dists[-1]
        )
        seg_unbridged_coast_m = 0.0
        if first_seg_gnss_ns is not None and last_seg_gnss_ns is not None:
            total_unbridged_outage_s += max(0.0, (first_seg_gnss_ns - seg_stamps[0]) / 1e9)
            total_unbridged_outage_s += max(0.0, (seg_stamps[-1] - last_seg_gnss_ns) / 1e9)
        else:
            total_unbridged_outage_s += max(0.0, (seg_stamps[-1] - seg_stamps[0]) / 1e9)

        dist_at_last_gnss_m = 0.0
        last_gnss_seen = False

        for idx_p, p in enumerate(seg_poses):
            ts_ns = int(p["timestamp_ns"])
            bx, by, byaw = float(p["x_m"]), float(p["y_m"]), float(p["yaw_rad"])
            cum_dist_m = cum_dists[idx_p]

            pos_idx = bisect.bisect_left(accepted_stamps, ts_ns)
            nearest_dt = min(
                [abs(accepted_stamps[k] - ts_ns) for k in (pos_idx - 1, pos_idx) if 0 <= k < len(accepted_stamps)],
                default=outage_gap_ns + 1,
            )
            if nearest_dt <= outage_gap_ns:
                dist_at_last_gnss_m = cum_dist_m
                last_gnss_seen = True
            unbridged = bool(
                first_seg_gnss_ns is None
                or ts_ns < first_seg_gnss_ns
                or ts_ns > last_seg_gnss_ns
            )
            if first_seg_gnss_ns is None:
                unbridged_coast_m = cum_dist_m
            elif ts_ns > last_seg_gnss_ns:
                unbridged_coast_m = max(0.0, cum_dist_m - cum_last_gnss)
            elif ts_ns < first_seg_gnss_ns:
                unbridged_coast_m = max(0.0, cum_first_gnss - cum_dist_m)
            else:
                unbridged_coast_m = 0.0
            seg_unbridged_coast_m = max(seg_unbridged_coast_m, unbridged_coast_m)
            max_unbridged_coast_m = max(max_unbridged_coast_m, unbridged_coast_m)

            dist_since_gnss = max(
                max(0.0, cum_dist_m - dist_at_last_gnss_m) if last_gnss_seen else cum_dist_m,
                unbridged_coast_m,
            )
            sigma_pos = math.hypot(base_pos_unc, dist_since_gnss * drift_pos_rate)
            sigma_yaw = math.hypot(base_yaw_unc, dist_since_gnss * drift_yaw_rate)
            peak_outage_pos_unc_m = max(peak_outage_pos_unc_m, sigma_pos)
            peak_outage_yaw_unc_deg = max(peak_outage_yaw_unc_deg, sigma_yaw)

            dpsi, tx, ty = _evaluate_se2_at_time(ts_ns, seg_align, (bx, by))
            c, s = math.cos(dpsi), math.sin(dpsi)
            e_m = c * bx - s * by + tx
            n_m = s * bx + c * by + ty
            yaw_enu = _wrap_rad(byaw + dpsi)
            lat_deg, lon_deg = enu_to_wgs84((e_m, n_m), (origin_lat, origin_lon))
            enu_poses.append({
                "timestamp_ns": ts_ns,
                "segment_id": seg_align["segment_id"],
                "x_m": float(e_m),
                "y_m": float(n_m),
                "z_m": float(p.get("z_m", 0.0)),
                "yaw_rad": float(yaw_enu),
                "lat_deg": float(lat_deg),
                "lon_deg": float(lon_deg),
                "sigma_pos_m": float(sigma_pos),
                "sigma_yaw_deg": float(sigma_yaw),
                "in_gnss_outage": nearest_dt > outage_gap_ns,
                "unbridged_outage": unbridged,
                "unbridged_coast_m": float(unbridged_coast_m),
                "dt_to_nearest_gnss_s": float(nearest_dt / 1e9),
            })
        seg_align["unbridged_outage_coast_m"] = float(seg_unbridged_coast_m)

    # Choose dominant segment (longest valid span / most inliers) for summary metrics
    primary_seg = max(valid_segments, key=lambda item: (item[1]["inlier_count"], item[1]["duration_s"]))[1]
    total_pairs = sum(int(r.get("pair_count", 0)) for _, r in valid_segments)
    total_inliers = sum(int(r.get("inlier_count", 0)) for _, r in valid_segments)
    weighted_rmse = math.sqrt(
        sum((float(r["final_rmse_m"]) ** 2) * max(1, int(r["inlier_count"])) for _, r in valid_segments)
        / max(1, total_inliers)
    )
    weighted_rigid_rmse = math.sqrt(
        sum((float(r["rigid_rmse_m"]) ** 2) * max(1, int(r["inlier_count"])) for _, r in valid_segments)
        / max(1, total_inliers)
    )
    return {
        "source_key": source_name,
        "valid": True,
        "mode": primary_seg["mode"],
        "localization_reset_segments_detected": len(raw_segments),
        "aligned_segments": len(valid_segments),
        "multi_segment_gnss_relinked": len(valid_segments) > 1,
        "primary_segment_id": primary_seg["segment_id"],
        "matched_gnss_epoch_count": int(total_pairs),
        "inlier_gnss_epoch_count": int(total_inliers),
        "gnss_epoch_coverage_fraction": float(total_pairs / max(1, len(accepted_epochs))),
        "gnss_inlier_coverage_fraction": float(total_inliers / max(1, len(accepted_epochs))),
        "yaw_offset_rad": primary_seg["yaw_offset_rad"],
        "yaw_offset_deg": primary_seg["yaw_offset_deg"],
        "translation_enu_m": primary_seg["translation_enu_m"],
        "yaw_uncertainty_deg": primary_seg["yaw_uncertainty_deg"],
        "translation_uncertainty_m": primary_seg["translation_uncertainty_m"],
        "rigid_rmse_m": float(weighted_rigid_rmse),
        "final_rmse_m": float(weighted_rmse),
        "diagnostic_scale_ratio": primary_seg["diagnostic_scale_ratio"],
        "peak_outage_position_uncertainty_m": float(peak_outage_pos_unc_m),
        "peak_outage_yaw_uncertainty_deg": float(peak_outage_yaw_unc_deg),
        "unbridged_outage_coast_m": float(max_unbridged_coast_m),
        "unbridged_outage_duration_s": float(total_unbridged_outage_s),
        "segments": [{k: v for k, v in res.items()} for res in seg_results],
        "enu_poses": enu_poses,
    }


def _find_segment_for_timestamp(
    valid_seg_entries: list[dict[str, Any]],
    ts_ns: int,
    *,
    boundary_tol_ns: int = 250_000_000,
) -> dict[str, Any] | None:
    """Match timestamp to its enclosing validly aligned odometry segment (bounded boundary tol)."""
    for seg in valid_seg_entries:
        if int(seg["start_ns"]) <= ts_ns <= int(seg["end_ns"]):
            return seg
    best: dict[str, Any] | None = None
    best_dist = int(boundary_tol_ns) + 1
    for seg in valid_seg_entries:
        dist = min(abs(ts_ns - int(seg["start_ns"])), abs(ts_ns - int(seg["end_ns"])))
        if dist < best_dist:
            best_dist = dist
            best = seg
    return best


def _finite_float(val: Any, label: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"Invalid {label}: expected numeric scalar, got {type(val).__name__}.")
    out = float(val)
    if not math.isfinite(out):
        raise ValueError(f"Invalid {label}: non-finite value {val!r}.")
    return out


def _finite_int(val: Any, label: str) -> int:
    if isinstance(val, bool) or not isinstance(val, int):
        raise ValueError(f"Invalid {label}: expected int, got {type(val).__name__}.")
    return int(val)


def _se2_close(a: tuple[float, float, float], b: tuple[float, float, float], *, yaw_tol: float = 1e-3, trans_tol: float = 1e-3) -> bool:
    return (
        abs(_wrap_rad(a[0] - b[0])) <= yaw_tol
        and math.hypot(a[1] - b[1], a[2] - b[2]) <= trans_tol
    )


def extract_native_to_observation_se2(
    frame_data: dict[str, Any],
    *,
    expected_odom_topic: str | None = None,
    expected_odom_source: str | None = None,
    expected_child_frame_id: str | None = None,
) -> tuple[float, float, float] | None:
    """Return planar SE(2) `(dpsi_rad, tx_m, ty_m)` for `T_{obs<-native}` or fail closed on invalid provenance."""
    if not isinstance(frame_data, dict):
        raise ValueError("frame_data must be a JSON object.")

    raw_prov = frame_data.get("observation_frame_provenance")
    if raw_prov is not None and not isinstance(raw_prov, dict):
        raise ValueError("observation_frame_provenance must be a dict or null.")
    prov = raw_prov or {}

    applied_count = 0
    if "transform_applied_count" in prov and prov["transform_applied_count"] is not None:
        applied_count = _finite_int(prov["transform_applied_count"], "observation_frame_provenance.transform_applied_count")
        if applied_count < 0:
            raise ValueError("observation_frame_provenance.transform_applied_count must be >= 0.")

    if (
        frame_data.get("odom_frame") == "local_enu"
        or prov.get("frame_kind") == "local_enu"
        or applied_count >= 1
    ):
        raise ValueError("frame_data is already in local_enu; refusing to apply GNSS ENU transformation twice.")

    frame_kind = prov.get("frame_kind")
    if frame_kind is not None and frame_kind not in {"native_odom", "tf_local_odom", "tf_aligned_local_odom", "local_enu"}:
        raise ValueError(f"Unsupported observation_frame_provenance.frame_kind: {frame_kind!r}.")

    frame_pairs = frame_data.get("odom_frame_pairs")
    if isinstance(frame_pairs, list) and len(frame_pairs) > 1:
        raise ValueError(f"Ambiguous heterogeneous odom_frame_pairs in frame_processing: {frame_pairs!r}.")

    for field in ("odom_topic", "odom_source", "odom_child_frame_id"):
        top_val = frame_data.get(field)
        prov_val = prov.get(field)
        if top_val is not None and prov_val is not None and top_val != prov_val:
            raise ValueError(
                f"Contradictory {field} provenance: frame_data={top_val!r} vs provenance={prov_val!r}."
            )

    for exp_name, field, exp_val in (
        ("expected_odom_topic", "odom_topic", expected_odom_topic),
        ("expected_odom_source", "odom_source", expected_odom_source),
        ("expected_child_frame_id", "odom_child_frame_id", expected_child_frame_id),
    ):
        if exp_val is None:
            continue
        actual_val = frame_data.get(field) if frame_data.get(field) is not None else prov.get(field)
        if actual_val is not None and actual_val != exp_val:
            raise ValueError(
                f"Provenance {field} mismatch ({exp_name}={exp_val!r}, got {actual_val!r})."
            )

    raw_aligned = frame_data.get("odom_origin_aligned_to_tf")
    if raw_aligned is not None and not isinstance(raw_aligned, bool):
        raise ValueError("odom_origin_aligned_to_tf must be a boolean.")
    aligned = bool(raw_aligned)

    prov_aligned = prov.get("aligned_to_tf_at_first_pose")
    if prov_aligned is not None:
        if not isinstance(prov_aligned, bool):
            raise ValueError("observation_frame_provenance.aligned_to_tf_at_first_pose must be a boolean.")
        if prov_aligned != aligned:
            raise ValueError(
                f"Contradictory alignment flags: odom_origin_aligned_to_tf={aligned!r} vs aligned_to_tf_at_first_pose={prov_aligned!r}."
            )

    if not aligned and frame_kind == "tf_aligned_local_odom":
        raise ValueError("Contradictory provenance: odom_origin_aligned_to_tf=False with frame_kind='tf_aligned_local_odom'.")
    if aligned and frame_kind in ("native_odom", "tf_local_odom"):
        raise ValueError(f"Contradictory provenance: odom_origin_aligned_to_tf=True with frame_kind={frame_kind!r}.")

    align_mode = prov.get("align_mode")
    if not aligned and align_mode not in (None, "identity"):
        raise ValueError(f"Contradictory provenance: odom_origin_aligned_to_tf=False with align_mode={align_mode!r}.")
    if aligned and align_mode not in (None, "planar_se2_z"):
        raise ValueError(f"Contradictory provenance: odom_origin_aligned_to_tf=True with align_mode={align_mode!r}.")

    # Validate EVERY alignment representation present so a valid record cannot mask a corrupt one.
    parsed_se2: list[tuple[str, tuple[float, float, float]]] = []
    tz_values: list[tuple[str, float]] = []

    se2_entry = frame_data.get("native_to_observation_se2")
    if se2_entry is not None:
        if not isinstance(se2_entry, dict) or not {"dpsi_rad", "tx_m", "ty_m"}.issubset(se2_entry.keys()):
            raise ValueError("Invalid native_to_observation_se2 structure.")
        dpsi_e = _wrap_rad(_finite_float(se2_entry["dpsi_rad"], "native_to_observation_se2.dpsi_rad"))
        tx_e = _finite_float(se2_entry["tx_m"], "native_to_observation_se2.tx_m")
        ty_e = _finite_float(se2_entry["ty_m"], "native_to_observation_se2.ty_m")
        if "tz_m" in se2_entry and se2_entry["tz_m"] is not None:
            tz_values.append(("native_to_observation_se2.tz_m", _finite_float(se2_entry["tz_m"], "native_to_observation_se2.tz_m")))
        parsed_se2.append(("native_to_observation_se2", (dpsi_e, tx_e, ty_e)))

    yaw_rad_raw = frame_data.get("odom_align_yaw_rad")
    tr_raw = frame_data.get("odom_align_translation_m")
    if yaw_rad_raw is not None:
        yaw_rad_val = _wrap_rad(_finite_float(yaw_rad_raw, "odom_align_yaw_rad"))
        if tr_raw is None:
            raise ValueError("odom_align_yaw_rad present without odom_align_translation_m.")
    else:
        yaw_rad_val = None

    tr_vals: tuple[float, float, float | None] | None = None
    if tr_raw is not None:
        if not isinstance(tr_raw, (list, tuple)) or len(tr_raw) < 2 or len(tr_raw) > 3:
            raise ValueError("odom_align_translation_m must be a 2- or 3-element numeric vector.")
        tx_v = _finite_float(tr_raw[0], "odom_align_translation_m[0]")
        ty_v = _finite_float(tr_raw[1], "odom_align_translation_m[1]")
        tz_v = _finite_float(tr_raw[2], "odom_align_translation_m[2]") if len(tr_raw) == 3 else None
        tr_vals = (tx_v, ty_v, tz_v)
        if tz_v is not None:
            tz_values.append(("odom_align_translation_m[2]", tz_v))
    if yaw_rad_val is not None and tr_vals is not None:
        parsed_se2.append(("odom_align_yaw_translation", (yaw_rad_val, tr_vals[0], tr_vals[1])))

    yaw_deg_raw = frame_data.get("odom_align_yaw_deg")
    yaw_deg_val = _finite_float(yaw_deg_raw, "odom_align_yaw_deg") if yaw_deg_raw is not None else None

    mat = frame_data.get("odom_align_matrix_4x4")
    if mat is not None:
        if not isinstance(mat, (list, tuple)) or len(mat) != 4 or any(not isinstance(r, (list, tuple)) or len(r) != 4 for r in mat):
            raise ValueError("odom_align_matrix_4x4 must be a 4x4 matrix.")
        mat_arr = np.array(
            [[_finite_float(mat[i][j], f"odom_align_matrix_4x4[{i}][{j}]") for j in range(4)] for i in range(4)],
            dtype=np.float64,
        )
        if float(np.max(np.abs(mat_arr[3, :] - np.array([0.0, 0.0, 0.0, 1.0])))) > 1e-6:
            raise ValueError("odom_align_matrix_4x4 bottom row must equal [0, 0, 0, 1].")
        rot = mat_arr[:3, :3]
        tilt_leak = float(
            max(
                abs(rot[0, 2]),
                abs(rot[1, 2]),
                abs(rot[2, 0]),
                abs(rot[2, 1]),
                abs(rot[2, 2] - 1.0),
            )
        )
        if tilt_leak > 1e-3:
            raise ValueError(
                f"frame_data has non-planar 3D odom_align_matrix_4x4 (max_tilt={tilt_leak:.4g}); planar SE(2)+Z alignment is required."
            )
        ortho_err = float(np.max(np.abs(rot.T @ rot - np.eye(3))))
        det_err = abs(float(np.linalg.det(rot)) - 1.0)
        if ortho_err > 1e-3 or det_err > 1e-3:
            raise ValueError(
                f"frame_data has invalid/singular odom_align_matrix_4x4 rotation (ortho_err={ortho_err:.4g}, det_err={det_err:.4g})."
            )
        dpsi_m = _wrap_rad(math.atan2(float(rot[1, 0]), float(rot[0, 0])))
        parsed_se2.append(("odom_align_matrix_4x4", (dpsi_m, float(mat_arr[0, 3]), float(mat_arr[1, 3]))))
        tz_values.append(("odom_align_matrix_4x4[2][3]", float(mat_arr[2, 3])))

    if not aligned:
        for name, se2 in parsed_se2:
            if not _se2_close(se2, (0.0, 0.0, 0.0), yaw_tol=1e-6, trans_tol=1e-6):
                raise ValueError(f"Contradictory provenance: odom_origin_aligned_to_tf=False with non-identity {name}={se2}.")
        if tr_vals is not None and math.hypot(tr_vals[0], tr_vals[1]) > 1e-6:
            raise ValueError("Contradictory provenance: odom_origin_aligned_to_tf=False with non-zero odom_align_translation_m.")
        if yaw_deg_val is not None and abs(_wrap_rad(math.radians(yaw_deg_val))) > 1e-5:
            raise ValueError("Contradictory provenance: odom_origin_aligned_to_tf=False with non-zero odom_align_yaw_deg.")
        return None

    if not parsed_se2:
        raise ValueError(
            "frame_data has odom_origin_aligned_to_tf=True without SE(2) alignment provenance; regenerate frame_processing.json."
        )

    canonical_name, canonical_se2 = parsed_se2[0]
    for other_name, other_se2 in parsed_se2[1:]:
        if not _se2_close(canonical_se2, other_se2, yaw_tol=1e-3, trans_tol=1e-3):
            raise ValueError(
                f"Contradictory alignment metadata between {canonical_name}={canonical_se2} and {other_name}={other_se2}."
            )
    if len(tz_values) >= 2:
        tz0_name, tz0 = tz_values[0]
        for other_tz_name, other_tz in tz_values[1:]:
            if abs(tz0 - other_tz) > 1e-3:
                raise ValueError(
                    f"Contradictory Z alignment translation between {tz0_name}={tz0:.6f} and {other_tz_name}={other_tz:.6f}."
                )
    if yaw_deg_val is not None and abs(_wrap_rad(math.radians(yaw_deg_val) - canonical_se2[0])) > math.radians(0.1):
        raise ValueError(
            f"Contradictory odom_align_yaw_deg={yaw_deg_val} vs SE(2) yaw {math.degrees(canonical_se2[0]):.4f} deg."
        )
    return canonical_se2


def compose_observation_to_enu_se2(
    native_to_enu_se2: tuple[float, float, float],
    native_to_obs_se2: tuple[float, float, float] | None,
) -> tuple[float, float, float]:
    """Compose `T_{ENU<-obs} = T_{ENU<-native} o inv(T_{obs<-native})` so alignment is applied once."""
    dpsi_enu = float(native_to_enu_se2[0])
    tx_enu = float(native_to_enu_se2[1])
    ty_enu = float(native_to_enu_se2[2])
    if native_to_obs_se2 is None:
        return _wrap_rad(dpsi_enu), tx_enu, ty_enu
    alpha = float(native_to_obs_se2[0])
    ax = float(native_to_obs_se2[1])
    ay = float(native_to_obs_se2[2])
    net_dpsi = _wrap_rad(dpsi_enu - alpha)
    ca, sa = math.cos(net_dpsi), math.sin(net_dpsi)
    net_tx = tx_enu - (ca * ax - sa * ay)
    net_ty = ty_enu - (sa * ax + ca * ay)
    return net_dpsi, float(net_tx), float(net_ty)


def transform_frame_data_and_observations_to_enu(
    frame_data: dict[str, Any],
    *,
    observations_jsonl: Path | None,
    odom_poses: list[dict[str, Any]],
    alignment_result: dict[str, Any],
    out_dir: Path,
    config: dict[str, Any] | None = None,
    expected_odom_topic: str | None = None,
    expected_odom_source: str | None = None,
    expected_child_frame_id: str | None = None,
) -> tuple[dict[str, Any], Path, list[dict[str, Any]], dict[str, int]]:
    """Transform local `odom` frame_processing + observations.jsonl into validated `local_enu` frame."""
    if not alignment_result.get("valid"):
        raise ValueError("Cannot transform observations to local_enu without a valid GNSS alignment.")
    native_to_obs_se2 = extract_native_to_observation_se2(
        frame_data,
        expected_odom_topic=expected_odom_topic,
        expected_odom_source=expected_odom_source,
        expected_child_frame_id=expected_child_frame_id,
    )

    cfg = {**DEFAULT_GNSS_ALIGNMENT_CONFIG, **((config or {}).get("gnss") or {})}
    max_gap_ns = int(cfg["max_odom_interp_gap_ns"])
    boundary_tol_ns = min(250_000_000, max_gap_ns)
    max_unbridged_coast_m = float(cfg.get("max_unbridged_outage_coast_m", 1.0))
    max_obs_pos_unc_m = float(cfg.get("max_observation_pos_uncertainty_m", 0.75))

    valid_segs = [seg for seg in alignment_result.get("segments", []) if seg.get("valid")]
    ordered_odom = sorted(odom_poses, key=lambda p: int(p["timestamp_ns"]))
    odom_stamps = [int(p["timestamp_ns"]) for p in ordered_odom]
    odom_yaw_unwrapped = np.unwrap([float(p["yaw_rad"]) for p in ordered_odom]) if ordered_odom else np.array([])

    enu_pose_list = sorted(alignment_result.get("enu_poses") or [], key=lambda p: int(p["timestamp_ns"]))
    enu_pose_stamps = [int(p["timestamp_ns"]) for p in enu_pose_list]
    enu_support_max_dt_ns = max(500_000_000, max_gap_ns)

    def _base_xy_at(ts_ns: int) -> tuple[float, float] | None:
        if not ordered_odom:
            return None
        if ts_ns < odom_stamps[0] - boundary_tol_ns or ts_ns > odom_stamps[-1] + boundary_tol_ns:
            return None
        if ts_ns <= odom_stamps[0]:
            return float(ordered_odom[0]["x_m"]), float(ordered_odom[0]["y_m"])
        if ts_ns >= odom_stamps[-1]:
            return float(ordered_odom[-1]["x_m"]), float(ordered_odom[-1]["y_m"])
        interp = _interp_odom_pose(odom_stamps, ordered_odom, odom_yaw_unwrapped, ts_ns, max_gap_ns)
        return (interp[0], interp[1]) if interp is not None else None

    def _enu_support_at(ts_ns: int, seg_id: int) -> dict[str, Any] | None:
        if not enu_pose_list:
            return None
        pos = bisect.bisect_left(enu_pose_stamps, ts_ns)
        best_pose: dict[str, Any] | None = None
        best_dt = enu_support_max_dt_ns + 1
        for k in (pos - 1, pos, pos + 1):
            if 0 <= k < len(enu_pose_list):
                cand = enu_pose_list[k]
                if cand.get("segment_id") != seg_id:
                    continue
                dt = abs(int(cand["timestamp_ns"]) - ts_ns)
                if dt < best_dt:
                    best_dt = dt
                    best_pose = cand
        return best_pose

    def _resolve_enu_transform(ts_ns: int) -> tuple[tuple[float, float, float] | None, str | None, int | None, dict[str, Any] | None]:
        seg = _find_segment_for_timestamp(valid_segs, ts_ns, boundary_tol_ns=boundary_tol_ns)
        if seg is None:
            return None, "dropped_unaligned_segment", None, None
        seg_id = int(seg["segment_id"])
        support = _enu_support_at(ts_ns, seg_id)
        if support is not None:
            if support.get("unbridged_outage") and float(support.get("unbridged_coast_m", 0.0)) > max_unbridged_coast_m:
                return None, "dropped_unsupported_gnss_outage", seg_id, support
            if float(support.get("sigma_pos_m", 0.0)) > max_obs_pos_unc_m:
                return None, "dropped_high_localization_uncertainty", seg_id, support
        base_xy: tuple[float, float] | None = None
        if seg.get("drift_model") is not None:
            base_xy = _base_xy_at(ts_ns)
            if base_xy is None:
                return None, "dropped_unanchored_drift_odom_gap", seg_id, support
        obs_to_enu = compose_observation_to_enu_se2(
            _evaluate_se2_at_time(ts_ns, seg, base_xy),
            native_to_obs_se2,
        )
        return obs_to_enu, None, seg_id, support

    out_dir.mkdir(parents=True, exist_ok=True)
    obs_points_by_id: dict[str, list[list[float]]] = {}
    kept_obs_rows: list[str] = []
    drop_counts = {
        "dropped_unaligned_segment": 0,
        "dropped_unsupported_gnss_outage": 0,
        "dropped_high_localization_uncertainty": 0,
        "dropped_unanchored_drift_odom_gap": 0,
    }

    if observations_jsonl is not None and observations_jsonl.is_file():
        for raw_line in observations_jsonl.read_text(encoding="utf-8").splitlines():
            if not raw_line.strip():
                continue
            row = json.loads(raw_line)
            ts_ns = int(row["timestamp_ns"])
            obs_to_enu, drop_reason, _seg_id, _sup = _resolve_enu_transform(ts_ns)
            if obs_to_enu is None:
                drop_counts[drop_reason or "dropped_unaligned_segment"] += 1
                continue
            dpsi, tx, ty = obs_to_enu
            c, s = math.cos(dpsi), math.sin(dpsi)

            new_pts = []
            for p in row.get("points_odom_xyz_m", []):
                px, py, pz = float(p[0]), float(p[1]), float(p[2])
                new_pts.append([c * px - s * py + tx, s * px + c * py + ty, pz])

            new_ec = []
            for p in row.get("endpoint_candidates_odom_xy_m", []):
                px, py = float(p[0]), float(p[1])
                new_ec.append([c * px - s * py + tx, s * px + c * py + ty])

            new_ev = []
            for ev in row.get("endpoint_evidence", []):
                ev_copy = dict(ev)
                pt3 = ev_copy.get("point_enu_m")
                if isinstance(pt3, (list, tuple)) and len(pt3) >= 2:
                    px, py = float(pt3[0]), float(pt3[1])
                    pz = float(pt3[2]) if len(pt3) > 2 else 0.0
                    ev_copy["point_enu_m"] = [c * px - s * py + tx, s * px + c * py + ty, pz]
                new_ev.append(ev_copy)

            row_copy = {
                **row,
                "coordinate_frame": "local_enu",
                "xy_frame": "local_enu",
                "z_datum": "local_observation_height",
                "points_odom_xyz_m": new_pts,
                "endpoint_candidates_odom_xy_m": new_ec,
                "endpoint_evidence": new_ev,
            }
            obs_points_by_id[str(row["observation_id"])] = new_pts
            kept_obs_rows.append(json.dumps(row_copy, allow_nan=False))

    enu_obs_path = out_dir / "observations.jsonl"
    enu_obs_path.write_text("\n".join(kept_obs_rows) + ("\n" if kept_obs_rows else ""), encoding="utf-8")

    # Transform observation_records and enforce strict coordinate ownership on frame_records
    new_obs_records: list[dict[str, Any]] = []
    rec_drop_counts = {k: 0 for k in drop_counts}
    for rec in frame_data.get("observation_records", []):
        ts_ns = int(rec["timestamp_ns"])
        obs_to_enu, drop_reason, _seg_id, _sup = _resolve_enu_transform(ts_ns)
        if obs_to_enu is None:
            rec_drop_counts[drop_reason or "dropped_unaligned_segment"] += 1
            continue
        dpsi, tx, ty = obs_to_enu
        c, s = math.cos(dpsi), math.sin(dpsi)

        rec_copy = dict(rec)
        rec_copy["coordinate_frame"] = "local_enu"
        rec_copy["xy_frame"] = "local_enu"
        rec_copy["z_datum"] = "local_observation_height"
        # Signed bearing rule: CCW SE(2) rotation dpsi subtracts from CW-from-North direction_deg
        new_dir = (float(rec["direction_deg_local_odom"]) - math.degrees(dpsi)) % 180.0
        rec_copy["direction_deg_local_odom"] = new_dir

        ext_list = []
        for ext in rec.get("endpoint_extrema", []):
            ext_c = dict(ext)
            pt = ext_c.get("point_odom_xy")
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                px, py = float(pt[0]), float(pt[1])
                ext_c["point_odom_xy"] = [c * px - s * py + tx, s * px + c * py + ty]
            ext_list.append(ext_c)
        rec_copy["endpoint_extrema"] = ext_list

        pts = obs_points_by_id.get(str(rec["observation_id"])) or [
            [float(e["point_odom_xy"][0]), float(e["point_odom_xy"][1]), 0.0]
            for e in ext_list
            if isinstance(e.get("point_odom_xy"), (list, tuple))
        ]
        if pts:
            _, normal = row_basis(new_dir)
            rec_copy["normal_offset_local_odom_m"] = float(
                np.median([p[0] * normal[0] + p[1] * normal[1] for p in pts])
            )
        new_obs_records.append(rec_copy)

    new_frame_records: list[dict[str, Any]] = []
    aligned_frames_count = 0
    unaligned_frames_count = 0
    for f_rec in frame_data.get("frame_records", []):
        fc = dict(f_rec)
        tr = fc.get("transform_translation_odom")
        if isinstance(tr, (list, tuple)) and len(tr) >= 2 and "stamp_ns" in fc:
            ts_ns = int(fc["stamp_ns"])
            obs_to_enu, drop_reason, seg_id, sup = _resolve_enu_transform(ts_ns)
            if obs_to_enu is not None:
                dpsi, tx, ty = obs_to_enu
                c, s = math.cos(dpsi), math.sin(dpsi)
                px, py = float(tr[0]), float(tr[1])
                pz = float(tr[2]) if len(tr) > 2 else 0.0
                fc["transform_translation_odom"] = [c * px - s * py + tx, s * px + c * py + ty, pz]
                fc["coordinate_frame"] = "local_enu"
                fc["xy_frame"] = "local_enu"
                fc["z_datum"] = "local_observation_height"
                fc["alignment_valid"] = True
                fc["segment_id"] = seg_id
                if sup is not None:
                    fc["in_gnss_outage"] = bool(sup.get("in_gnss_outage", False))
                    fc["unbridged_outage"] = bool(sup.get("unbridged_outage", False))
                    fc["unbridged_coast_m"] = float(sup.get("unbridged_coast_m", 0.0))
                    fc["outage_sigma_pos_m"] = float(sup.get("sigma_pos_m", 0.0))
                aligned_frames_count += 1
            else:
                fc["unaligned_transform_translation_local_odom"] = [float(v) for v in tr]
                fc["transform_translation_odom"] = None
                fc["coordinate_frame"] = "unaligned"
                fc["alignment_valid"] = False
                fc["segment_id"] = seg_id
                fc["alignment_drop_reason"] = drop_reason
                unaligned_frames_count += 1
        new_frame_records.append(fc)

    source_prov = dict(frame_data.get("observation_frame_provenance") or {})
    prior_count = int(source_prov.get("transform_applied_count", 0))
    effective_drops = {
        k: (drop_counts[k] if observations_jsonl is not None and observations_jsonl.is_file() else rec_drop_counts[k])
        for k in drop_counts
    }
    total_dropped = sum(effective_drops.values())
    new_counts = dict(frame_data.get("counts", {}))
    new_counts["observations"] = len(new_obs_records)
    new_counts["enu_aligned_frames"] = aligned_frames_count
    new_counts["enu_unaligned_or_outage_dropped_frames"] = unaligned_frames_count
    new_counts["dropped_unaligned_segment_observations"] = effective_drops["dropped_unaligned_segment"]
    new_counts["dropped_unsupported_gnss_outage_observations"] = effective_drops["dropped_unsupported_gnss_outage"]
    new_counts["dropped_high_localization_uncertainty_observations"] = effective_drops["dropped_high_localization_uncertainty"]
    new_counts["dropped_unanchored_drift_odom_gap_observations"] = effective_drops["dropped_unanchored_drift_odom_gap"]
    enu_frame_data = {
        **frame_data,
        "odom_frame": "local_enu",
        "xy_frame": "local_enu",
        "z_datum": "local_observation_height",
        "source_local_odom_frame": frame_data.get("odom_frame", "odom"),
        "observation_frame_provenance": {
            "frame_kind": "local_enu",
            "xy_frame": "local_enu",
            "z_datum": "local_observation_height",
            "source_frame_kind": source_prov.get(
                "frame_kind",
                "tf_aligned_local_odom" if frame_data.get("odom_origin_aligned_to_tf") else "native_odom",
            ),
            "odom_source": frame_data.get("odom_source") or source_prov.get("odom_source"),
            "odom_topic": frame_data.get("odom_topic") or source_prov.get("odom_topic"),
            "odom_child_frame_id": frame_data.get("odom_child_frame_id") or source_prov.get("odom_child_frame_id"),
            "source_odom_source": frame_data.get("odom_source"),
            "source_aligned_to_tf": bool(frame_data.get("odom_origin_aligned_to_tf")),
            "undid_native_to_observation_se2": (
                {
                    "dpsi_rad": float(native_to_obs_se2[0]),
                    "tx_m": float(native_to_obs_se2[1]),
                    "ty_m": float(native_to_obs_se2[2]),
                }
                if native_to_obs_se2 is not None
                else None
            ),
            "transform_applied_count": prior_count + 1,
            "gnss_selected_odom_source": alignment_result.get("source_key"),
            "outage_gating": {
                "max_unbridged_outage_coast_m": max_unbridged_coast_m,
                "max_observation_pos_uncertainty_m": max_obs_pos_unc_m,
                "max_odom_interp_gap_ns": max_gap_ns,
            },
        },
        "counts": new_counts,
        "frame_records": new_frame_records,
        "observation_records": new_obs_records,
    }
    enu_fp_path = out_dir / "frame_processing.json"
    enu_fp_path.write_text(json.dumps(enu_frame_data, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    return enu_frame_data, enu_obs_path, list(alignment_result["enu_poses"]), {
        "kept_observations": len(new_obs_records),
        "dropped_unaligned_segment_observations": total_dropped,
        **effective_drops,
        "aligned_frames": aligned_frames_count,
        "unaligned_or_outage_dropped_frames": unaligned_frames_count,
    }


def _strip_poses(res: dict[str, Any]) -> dict[str, Any]:
    out = dict(res)
    out.pop("enu_poses", None)
    return out


def build_geographic_reference(
    *,
    selected_odom_source: str,
    alignment_info: dict[str, Any],
    origin_wgs84: list[float] | tuple[float, float],
    gnss_quality_report: dict[str, Any],
    lever_arm: dict[str, Any],
) -> dict[str, Any]:
    """Construct canonical `geographic_reference` dict for a selected aligned odometry source."""
    lever_xyz = lever_arm.get("translation_xyz_m", [0.0, 0.0, 0.0])
    return {
        "valid": True,
        "datum": "WGS84",
        "local_frame": "local_enu",
        "origin_wgs84": [float(origin_wgs84[0]), float(origin_wgs84[1])],
        "selected_odom_source": selected_odom_source,
        "localization_strategy": str(alignment_info["mode"]),
        "dominant_gnss_tier": gnss_quality_report.get("dominant_usable_tier"),
        "yaw_offset_deg": float(alignment_info["yaw_offset_deg"]),
        "yaw_uncertainty_deg": float(alignment_info["yaw_uncertainty_deg"]),
        "translation_uncertainty_m": float(alignment_info["translation_uncertainty_m"]),
        "alignment_rmse_m": float(alignment_info["final_rmse_m"]),
        "peak_outage_position_uncertainty_m": float(alignment_info["peak_outage_position_uncertainty_m"]),
        "peak_outage_yaw_uncertainty_deg": float(alignment_info["peak_outage_yaw_uncertainty_deg"]),
        "unbridged_outage_coast_m": float(alignment_info.get("unbridged_outage_coast_m", 0.0)),
        "gnss_epoch_coverage_fraction": float(alignment_info.get("gnss_epoch_coverage_fraction", 1.0)),
        "lever_arm_applied_xyz_m": [float(v) for v in lever_xyz],
        "lever_arm_source": lever_arm.get("source"),
    }


def evaluate_gnss_assisted_localization(
    *,
    gnss_quality_report: dict[str, Any],
    gnss_epochs: list[dict[str, Any]],
    odom_streams_base: dict[str, list[dict[str, Any]]],
    lever_arm: dict[str, Any],
    map_odom_audit: dict[str, Any] | None = None,
    config: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], dict[str, list[dict[str, Any]]]]:
    """Evaluate GNSS/RTK alignment across available odometries and pick active localization strategy."""
    from .phase2_source_selection import select_localization_source_by_evidence

    gnss_cfg = dict((config or {}).get("gnss") or {})
    mode_req = str(gnss_cfg.get("mode", "auto")).strip().lower()
    if mode_req not in ("auto", "require", "disable"):
        raise ValueError(f"Unsupported gnss.mode: {mode_req!r} (expected auto | require | disable).")
    selection_policy = str(gnss_cfg.get("source_selection", "evidence_based")).strip().lower()

    if mode_req == "disable":
        return {
            "requested_mode": mode_req,
            "gnss_used": False,
            "selected_strategy": "local_odom_only",
            "selected_odom_source": None,
            "fallback_reason": "gnss_disabled_by_config",
            "lever_arm": lever_arm,
            "map_odom_audit": map_odom_audit,
            "geographic_reference": {"valid": False, "datum": "WGS84", "reason": "gnss_disabled_by_config"},
            "per_source_alignments": {},
        }, {}

    origin_wgs84 = select_enu_origin(gnss_epochs)
    if origin_wgs84 is None:
        if mode_req == "require":
            raise RuntimeError("gnss.mode='require' was set, but no accepted GNSS/RTK fixes are available.")
        return {
            "requested_mode": mode_req,
            "gnss_used": False,
            "selected_strategy": "local_odom_only",
            "selected_odom_source": None,
            "fallback_reason": "no_usable_gnss_fixes",
            "lever_arm": lever_arm,
            "map_odom_audit": map_odom_audit,
            "geographic_reference": {"valid": False, "datum": "WGS84", "reason": "no_usable_gnss_fixes"},
            "per_source_alignments": {},
        }, {}

    lever_xyz = lever_arm.get("translation_xyz_m", [0.0, 0.0, 0.0])
    per_source_full: dict[str, dict[str, Any]] = {}
    enu_poses_by_source: dict[str, list[dict[str, Any]]] = {}
    for src_key in ("primary_odom", "wheel_odom", "zed_odom"):
        poses = odom_streams_base.get(src_key) or []
        if not poses:
            per_source_full[src_key] = {"source_key": src_key, "valid": False, "mode": "stream_unavailable"}
            continue
        res = align_odom_stream_to_gnss_enu(
            src_key,
            poses,
            gnss_epochs,
            origin_wgs84=origin_wgs84,
            lever_arm_xyz_m=lever_xyz,
            config=config,
        )
        enu_poses_by_source[src_key] = res.pop("enu_poses", [])
        per_source_full[src_key] = res

    valid_sources = [k for k in ("primary_odom", "wheel_odom", "zed_odom") if per_source_full[k].get("valid")]
    if not valid_sources:
        reasons = {k: per_source_full[k].get("reason") for k in ("primary_odom", "wheel_odom", "zed_odom") if per_source_full.get(k)}
        if mode_req == "require":
            raise RuntimeError(f"gnss.mode='require' was set, but GNSS/odom alignment failed for all sources: {reasons}")
        return {
            "requested_mode": mode_req,
            "gnss_used": False,
            "selected_strategy": "local_odom_only",
            "selected_odom_source": None,
            "fallback_reason": f"gnss_alignment_rejected:{reasons.get('primary_odom') or 'all_sources_rejected'}",
            "lever_arm": lever_arm,
            "map_odom_audit": map_odom_audit,
            "geographic_reference": {"valid": False, "datum": "WGS84", "reason": f"alignment_rejected:{reasons}"},
            "per_source_alignments": per_source_full,
        }, {}

    prelim_report = {
        "requested_mode": mode_req,
        "source_selection_policy": selection_policy,
        "origin_wgs84": [float(origin_wgs84[0]), float(origin_wgs84[1])],
        "per_source_alignments": per_source_full,
    }
    prelim_arb = select_localization_source_by_evidence(
        gnss_localization=prelim_report,
        gnss_quality_report=gnss_quality_report,
        config=config,
    )
    selected_src = prelim_arb["selected_odom_source"]
    if selected_src is None:
        return {
            "requested_mode": mode_req,
            "source_selection_policy": selection_policy,
            "origin_wgs84": [float(origin_wgs84[0]), float(origin_wgs84[1])],
            "gnss_used": False,
            "selected_strategy": "abstained_no_credible_source",
            "selected_odom_source": None,
            "fallback_reason": prelim_arb["selection_reason"],
            "lever_arm": lever_arm,
            "map_odom_audit": map_odom_audit,
            "geographic_reference": {"valid": False, "datum": "WGS84", "reason": prelim_arb["selection_reason"]},
            "per_source_alignments": per_source_full,
            "source_arbitration": prelim_arb,
        }, enu_poses_by_source

    sel_info = per_source_full[selected_src]
    strategy = str(sel_info["mode"])
    geo_ref = build_geographic_reference(
        selected_odom_source=selected_src,
        alignment_info=sel_info,
        origin_wgs84=origin_wgs84,
        gnss_quality_report=gnss_quality_report,
        lever_arm=lever_arm,
    )

    report = {
        "requested_mode": mode_req,
        "source_selection_policy": selection_policy,
        "origin_wgs84": [float(origin_wgs84[0]), float(origin_wgs84[1])],
        "gnss_used": True,
        "selected_strategy": strategy,
        "selected_odom_source": selected_src,
        "fallback_reason": None,
        "lever_arm": lever_arm,
        "map_odom_audit": map_odom_audit,
        "geographic_reference": geo_ref,
        "per_source_alignments": per_source_full,
        "source_arbitration": prelim_arb,
    }
    return report, enu_poses_by_source


def render_gnss_trajectory_plot(
    *,
    out_png: Path,
    gnss_quality_report: dict[str, Any],
    gnss_epochs: list[dict[str, Any]],
    gnss_localization: dict[str, Any],
    enu_poses_by_source: dict[str, list[dict[str, Any]]],
) -> str | None:
    """Render ENU GNSS fixes by quality tier alongside aligned odom trajectories and outages."""
    geo_ref = gnss_localization.get("geographic_reference") or {}
    if not gnss_epochs and not any(enu_poses_by_source.values()):
        return None
    origin = geo_ref.get("origin_wgs84") or select_enu_origin(gnss_epochs)
    if origin is None:
        return None
    origin_lat, origin_lon = float(origin[0]), float(origin[1])

    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig, (ax_xy, ax_t) = plt.subplots(1, 2, figsize=(13.5, 6.0), dpi=150)

    tier_styles = (
        ("rtk_fixed", "#15803d", "o", "RTK fixed"),
        ("rtk_float", "#d97706", "^", "RTK float"),
        ("standard_gnss", "#2563eb", "s", "Standard GNSS"),
        ("invalid", "#dc2626", "x", "Rejected/Invalid"),
        ("unknown", "#64748b", "+", "Unknown quality"),
    )
    plotted_times_s: list[float] = []
    t0_ns: int | None = gnss_epochs[0]["timestamp_ns"] if gnss_epochs else None
    for tier, color, marker, label in tier_styles:
        pts_en = []
        ts_vals = []
        acc_vals = []
        for ep in gnss_epochs:
            if ep.get("tier") != tier:
                continue
            lat, lon = float(ep["lat_deg"]), float(ep["lon_deg"])
            if not (-85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0):
                continue
            e_m, n_m = ll_to_xy(lat, lon, origin_lat, origin_lon)
            if abs(e_m) > 5000.0 or abs(n_m) > 5000.0:
                continue
            pts_en.append((e_m, n_m))
            ts_vals.append((ep["timestamp_ns"] - (t0_ns or ep["timestamp_ns"])) / 1e9)
            acc_vals.append(float(ep["h_acc_m"]) if ep.get("h_acc_m") is not None else 0.0)
        if pts_en:
            ax_xy.scatter([p[0] for p in pts_en], [p[1] for p in pts_en], c=color, marker=marker, s=18, alpha=0.75, label=f"{label} ({len(pts_en)})")
            ax_t.scatter(ts_vals, acc_vals, c=color, marker=marker, s=16, alpha=0.8, label=label)
            plotted_times_s.extend(ts_vals)

    src_styles = (
        ("primary_odom", "#1e3a8a", "-", 2.0, "EKF aligned"),
        ("wheel_odom", "#059669", "--", 1.5, "Wheel aligned"),
        ("zed_odom", "#9333ea", ":", 1.6, "ZED aligned"),
    )
    for key, color, ls, lw, label in src_styles:
        poses = enu_poses_by_source.get(key) or []
        if poses:
            ax_xy.plot([p["x_m"] for p in poses], [p["y_m"] for p in poses], color=color, linestyle=ls, linewidth=lw, label=label)

    for out_idx, outage in enumerate(gnss_quality_report.get("outages", [])):
        if t0_ns is not None:
            o0 = (outage["start_ns"] - t0_ns) / 1e9
            o1 = (outage["end_ns"] - t0_ns) / 1e9
            ax_t.axvspan(o0, o1, color="#fee2e2", alpha=0.65, label="Outage" if out_idx == 0 else None)

    ax_xy.set_title(f"GNSS/RTK ENU Alignment ({gnss_localization.get('selected_strategy')})", fontsize=10.5, fontweight="bold")
    ax_xy.set_xlabel("East (m)")
    ax_xy.set_ylabel("North (m)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.3)
    if ax_xy.get_legend_handles_labels()[0]:
        ax_xy.legend(loc="best", fontsize=7.5)

    ax_t.set_title("GNSS Quality & Horizontal Accuracy Over Time", fontsize=10.5, fontweight="bold")
    ax_t.set_xlabel("Elapsed survey time (s)")
    ax_t.set_ylabel("Horizontal accuracy estimate hAcc (m)")
    ax_t.grid(True, alpha=0.3)
    if ax_t.get_legend_handles_labels()[0]:
        ax_t.legend(loc="best", fontsize=7.5)

    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return str(out_png)
