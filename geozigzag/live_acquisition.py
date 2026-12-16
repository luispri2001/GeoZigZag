"""Incremental live guided field acquisition engine for GeoZigZag Studio.

Supports two input modes behind a single pose-source-independent core:
1. Real-time ROS 2 bag replay (sqlite3 `.db3`, raw and compressed RGB transport).
2. Live read-only ROS 2 topic subscription (`rclpy`, zero publishers/commands)
   with optional operator-controlled `ros2 bag record` session capture.

All queues and histories are strictly bounded. No missions are authorized, no
recordings are stopped automatically, and no motion commands are published.
"""

from __future__ import annotations

import bisect
from collections import Counter, deque
from dataclasses import asdict
import importlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any
import uuid

import numpy as np

from .field_survey.geography import enu_to_wgs84, wgs84_to_enu
from .live_diagnostics import LiveDiagnosticsTracker
from .live_guidance import OrientationGuidanceState, evaluate_live_guidance
from .live_pose_interface import (
    OdomTopicPoseProvider,
    Phase28WheelImuBridge,
    PlanarPoseStreamProvider,
    PoseProvider,
    StaticExtrinsicCache,
    TfPoseProvider,
    quat_valid_and_normalized,
)
from .phase2_contracts import sha256_file
from .phase2_field_planner import estimate_field_geometry
from .phase2_recordings import DEFAULT_PHASE2_BAG_ROOT, resolve_recording, validate_recording
from .survey_images import raw_rgb, select_rgb

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SURVEY_CONFIG_PATH = REPO_ROOT / "configs" / "phase2_wildboar2_survey.json"
DEFAULT_LIVE_SESSIONS_DIR = Path.home() / ".local/share/geozigzag/phase2/live_sessions"
_SAFE_SESSION_ID = re.compile(r"^live_[0-9a-f]{24}$")
_SAFE_BAG_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")


def _now_iso() -> str:
    from datetime import datetime, timezone

    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _header_ns(header: Any) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _import_recon() -> Any:
    """Import reconstruct_rgbd_bag lazily so Studio web tests work without ROS 2."""
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    scripts_dir = str(REPO_ROOT / "scripts" / "phase2")
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    if str(REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(REPO_ROOT))
    import cv2

    cv2.setNumThreads(1)
    return importlib.import_module("reconstruct_rgbd_bag")


def _configure_recon_from_dict(recon_mod: Any, config: dict[str, Any]) -> None:
    recon_cfg = config.get("reconstruction") or {}
    seg = recon_cfg.get("segmentation") or {}
    recon_mod.SEGMENTATION_MODE = str(seg.get("mode", "height_band")).strip().lower()
    recon_mod.HEIGHT_BAND_Z_MIN_M = float(seg.get("height_z_min_m", 0.15))
    recon_mod.HEIGHT_BAND_Z_MAX_M = float(seg.get("height_z_max_m", 1.80))
    recon_mod.DEPTH_RANGE_MIN_M = float(seg.get("depth_min_m", 0.25))
    recon_mod.DEPTH_RANGE_MAX_M = float(seg.get("depth_max_m", 6.0))
    recon_mod.MAX_SEGMENTATION_POINTS = int(seg.get("max_points_per_frame", 4000))
    recon_mod.RGBD_SYNC_TOLERANCE_NS = int(recon_cfg.get("rgbd_sync_tolerance_ns", 0))
    recon_mod.MAX_ATTITUDE_TILT_DEG = float(recon_cfg.get("max_attitude_tilt_deg", 35.0))
    if seg.get("hsv_h_low") is not None:
        recon_mod.HSV_H_LOW = int(seg["hsv_h_low"])
    if seg.get("hsv_h_high") is not None:
        recon_mod.HSV_H_HIGH = int(seg["hsv_h_high"])
    if seg.get("hsv_s_min") is not None:
        recon_mod.HSV_S_MIN = int(seg["hsv_s_min"])
    if seg.get("hsv_v_min") is not None:
        recon_mod.HSV_V_MIN = int(seg["hsv_v_min"])


def resolve_live_topic_profile(
    available_types: dict[str, str],
    base_config: dict[str, Any],
) -> dict[str, Any]:
    """Detect whether the stream/bag uses Wildboar 2 or Gazebo simulation topics."""
    sim_depth = "/wildboar_sim/camera/depth/depth_registered"
    is_sim = sim_depth in available_types or any(t.startswith("/wildboar_sim/") for t in available_types)
    if is_sim:
        rgb_cfg = "/wildboar_sim/camera/rgb/image_rect_color"
        rgb_topic = select_rgb(available_types, rgb_cfg)
        topics = {
            "rgb": rgb_topic,
            "rgb_is_compressed": available_types.get(rgb_topic) == "sensor_msgs/msg/CompressedImage"
            or rgb_topic.endswith("/compressed"),
            "depth": "/wildboar_sim/camera/depth/depth_registered",
            "rgb_info": "/wildboar_sim/camera/rgb/camera_info",
            "depth_info": "/wildboar_sim/camera/depth/camera_info",
            "odom": "/wildboar_sim/odom",
            "wheel_odom": "/wildboar_sim/odom",
            "zed_odom": "/wildboar_sim/odom",
            "imu": "/wildboar_sim/imu/data",
            "tf": "/tf",
            "tf_static": "/tf_static",
            "gnss_fix": None,
            "gnss_navpvt": None,
            "gnss_navstatus": None,
            "body_frame": "base_link",
            "footprint_frame": "base_link",
            "imu_frame": "imu_link",
            "is_simulation": True,
        }
        return topics

    cfg_topics = dict(base_config.get("topics") or {})
    rgb_cfg = str(cfg_topics.get("rgb", "/wildboar2/zed/rgb/color/rect/image"))
    rgb_topic = select_rgb(available_types, rgb_cfg)
    return {
        "rgb": rgb_topic,
        "rgb_is_compressed": available_types.get(rgb_topic) == "sensor_msgs/msg/CompressedImage"
        or rgb_topic.endswith("/compressed"),
        "depth": str(cfg_topics.get("depth", "/wildboar2/zed/depth/depth_registered")),
        "rgb_info": str(cfg_topics.get("rgb_info", "/wildboar2/zed/rgb/color/rect/camera_info")),
        "depth_info": str(cfg_topics.get("depth_info", "/wildboar2/zed/depth/camera_info")),
        "odom": str(cfg_topics.get("odom", "/wildboar2/odom")),
        "wheel_odom": str(cfg_topics.get("wheel_odom", "/wildboar2/wheel/odometry")),
        "zed_odom": str(cfg_topics.get("zed_odom", "/wildboar2/zed/odom")),
        "imu": str(cfg_topics.get("imu", "/wildboar2/imu")),
        "tf": str(cfg_topics.get("tf", "/tf")),
        "tf_static": str(cfg_topics.get("tf_static", "/tf_static")),
        "gnss_fix": str(cfg_topics.get("gnss_fix", "/wildboar2/fix")),
        "gnss_navpvt": str(cfg_topics.get("gnss_navpvt", "/wildboar2/navpvt")),
        "gnss_navstatus": str(cfg_topics.get("gnss_navstatus", "/wildboar2/navstatus")),
        "body_frame": str((base_config.get("gnss") or {}).get("base_frame", "base_link")),
        "footprint_frame": "base_footprint",
        "imu_frame": "imu_link",
        "is_simulation": False,
    }


def _sparse_preview_candidates(
    records: list[dict[str, Any]],
    obs_points_map: dict[str, list[tuple[float, float, float]]],
    orientation_tol_deg: float = 5.0,
) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
    """Lightweight pre-convergence candidate wall extractor for progressive visualization."""
    if len(records) < 3:
        return None, []
    obs_list: list[tuple[dict[str, Any], np.ndarray]] = []
    for r in records:
        pts = obs_points_map.get(str(r.get("observation_id", "")))
        if pts and len(pts) >= 2:
            obs_list.append((r, np.asarray(pts, dtype=np.float64)[:, :2]))
    if len(obs_list) < 3:
        return None, []

    angles = np.array([float(r["direction_deg_local_odom"]) for r, _ in obs_list], dtype=np.float64)
    lengths = np.array([min(float(r.get("span_m", 0.5)), 3.0) for r, _ in obs_list], dtype=np.float64)
    best = None
    for angle in range(180):
        match = np.abs((angles - angle + 90.0) % 180.0 - 90.0) <= orientation_tol_deg
        score = float(lengths[match].sum())
        if best is None or score > best[0]:
            best = (score, angle, match)
    if best is None or not best[2].any():
        return None, []
    _, angle, match = best
    delta = (angles[match] - angle + 90.0) % 180.0 - 90.0
    refined_deg = float((angle + np.median(delta)) % 180.0)
    a = math.radians(refined_deg)
    axis = np.array([math.sin(a), math.cos(a)], dtype=np.float64)
    normal = np.array([math.cos(a), -math.sin(a)], dtype=np.float64)

    entries = []
    for keep, (r, pts) in zip(match, obs_list):
        if keep:
            entries.append((float(np.median(pts @ normal)), pts @ axis, int(r["timestamp_ns"])))
    if not entries:
        return None, []
    entries.sort(key=lambda e: e[0])
    groups: list[list[tuple[float, np.ndarray, int]]] = []
    for item in entries:
        if not groups or item[0] - groups[-1][0][0] > 0.28:
            groups.append([item])
        else:
            groups[-1].append(item)

    candidates: list[dict[str, Any]] = []
    for idx, grp in enumerate(groups):
        if len(grp) < 2:
            continue
        longitudinal = np.concatenate([g[1] for g in grp])
        s0, s1 = float(np.quantile(longitudinal, 0.05)), float(np.quantile(longitudinal, 0.95))
        if s1 - s0 < 0.35:
            continue
        off = float(np.median([g[0] for g in grp]))
        p0 = (axis * s0 + normal * off).tolist()
        p1 = (axis * s1 + normal * off).tolist()
        candidates.append({
            "wall_index": idx,
            "offset_m": round(off, 4),
            "length_m": round(s1 - s0, 4),
            "observation_count": len(grp),
            "unique_frame_count": len({g[2] for g in grp}),
            "s_interval_m": [s0, s1],
            "endpoints_xy_odom_m": [p0, p1],
            "endpoint_status": ["inferred", "inferred"],
            "provenance": "sparse_preview_candidate",
        })
    if not candidates:
        return None, []
    spacing_m = None
    if len(candidates) >= 2:
        offs = [c["offset_m"] for c in candidates]
        gaps = [b - a for a, b in zip(offs, offs[1:]) if b - a >= 0.45]
        if gaps:
            spacing_m = float(np.median(gaps))
    diag = {
        "status": "DIAGNOSTIC_PREVIEW",
        "direction_deg": round(refined_deg, 2),
        "spacing_m": round(spacing_m, 3) if spacing_m is not None else None,
        "wall_count": len(candidates),
    }
    return diag, candidates


def _fit_live_enu_alignment(
    gnss_samples: list[tuple[int, float, float, float]],
    poses: list[dict[str, float]],
    *,
    is_simulation: bool,
) -> dict[str, Any]:
    """Compute conservative live rigid SE(2) preview alignment to WGS84 only with real RTK evidence."""
    if is_simulation:
        return {"valid": False, "reason": "simulated_gnss_quarantined"}
    if len(gnss_samples) < 5 or len(poses) < 2:
        return {"valid": False, "reason": "insufficient_gnss_or_pose_samples"}
    pose_stamps = [int(p["timestamp_ns"]) for p in poses]
    origin_lat, origin_lon = gnss_samples[0][1], gnss_samples[0][2]
    src_pts: list[tuple[float, float]] = []
    dst_pts: list[tuple[float, float]] = []
    for t_ns, lat, lon, alt in gnss_samples:
        idx = bisect.bisect_right(pose_stamps, t_ns) - 1
        if idx < 0:
            continue
        p = poses[idx]
        if abs(t_ns - int(p["timestamp_ns"])) > 250_000_000:
            continue
        e, n = wgs84_to_enu((lat, lon), (origin_lat, origin_lon))
        src_pts.append((float(p["x_m"]), float(p["y_m"])))
        dst_pts.append((float(e), float(n)))
    if len(src_pts) < 5:
        return {"valid": False, "reason": "insufficient_synced_gnss_pairs"}
    src = np.asarray(src_pts, dtype=np.float64)
    dst = np.asarray(dst_pts, dtype=np.float64)
    span = float(np.max(np.hypot(src[:, 0] - src[0, 0], src[:, 1] - src[0, 1])))
    if span < 2.0:
        return {"valid": False, "reason": f"baseline_too_short_{span:.2f}m"}
    src_c = src - src.mean(axis=0)
    dst_c = dst - dst.mean(axis=0)
    cov = src_c.T @ dst_c
    u, _, vt = np.linalg.svd(cov)
    rot = vt.T @ u.T
    if np.linalg.det(rot) < 0:
        vt[-1, :] *= -1.0
        rot = vt.T @ u.T
    pred = (src @ rot.T) + (dst.mean(axis=0) - rot @ src.mean(axis=0))
    t_vec = dst.mean(axis=0) - rot @ src.mean(axis=0)
    rmse = float(np.sqrt(np.mean(np.sum((dst - pred) ** 2, axis=1))))
    if not math.isfinite(rmse) or rmse > 0.50:
        return {"valid": False, "reason": f"alignment_rmse_too_high_{rmse:.3f}m"}
    dpsi = math.atan2(rot[1, 0], rot[0, 0])
    return {
        "valid": True,
        "origin_wgs84": [float(origin_lat), float(origin_lon)],
        "dpsi_rad": float(dpsi),
        "t_enu_m": [float(t_vec[0]), float(t_vec[1])],
        "rmse_m": round(rmse, 4),
        "inlier_pairs": len(src_pts),
    }


def _transform_xy_to_wgs84(xy: tuple[float, float] | list[float], align: dict[str, Any]) -> list[float]:
    c = math.cos(align["dpsi_rad"])
    s = math.sin(align["dpsi_rad"])
    tx, ty = align["t_enu_m"]
    e = c * float(xy[0]) - s * float(xy[1]) + tx
    n = s * float(xy[0]) + c * float(xy[1]) + ty
    lat, lon = enu_to_wgs84((e, n), align["origin_wgs84"])
    return [float(lat), float(lon)]


class LiveAcquisitionEngine:
    """Core incremental perception + geometry + Phase 2.9 guidance engine.

    Enforces bounded memory queues (`deque(maxlen=...)`), causal pose lookup,
    orientation-change fast re-evaluation, and periodic 1–2 s snapshots.
    """

    def __init__(
        self,
        *,
        session_id: str,
        session_dir: Path,
        config: dict[str, Any],
        topic_profile: dict[str, Any],
        pose_source: str = "auto",
        update_interval_s: float = 1.5,
        min_frame_interval_s: float = 0.25,
        orientation_recheck_deg: float = 10.0,
        max_retained_frames: int = 300,
        max_retained_obs: int = 2400,
        pose_provider: PoseProvider | None = None,
    ) -> None:
        self.session_id = session_id
        self.session_dir = session_dir
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.config = config
        self.topics = topic_profile
        self.pose_source = pose_source
        self.update_interval_s = max(0.5, min(5.0, float(update_interval_s)))
        self.min_frame_interval_s = max(0.0, float(min_frame_interval_s))
        self.orientation_recheck_deg = float(orientation_recheck_deg)
        self.sync_tolerance_ns = int((config.get("reconstruction") or {}).get("rgbd_sync_tolerance_ns", 0))
        self.camera_info_tolerance_ns = int((config.get("reconstruction") or {}).get("camera_info_tolerance_ns", 0))
        self.max_tilt_deg = float((config.get("reconstruction") or {}).get("max_attitude_tilt_deg", 35.0))
        self.odom_max_gap_ns = int((config.get("odometry_comparison") or {}).get("odom_interp_max_gap_ns", 150_000_000))

        self.recon = _import_recon()
        _configure_recon_from_dict(self.recon, config)

        self.extrinsics = StaticExtrinsicCache()
        self._phase28_bridge: Phase28WheelImuBridge | None = None
        if pose_provider is not None:
            self.pose_provider: PoseProvider = pose_provider
        else:
            self.pose_provider = self._build_pose_provider(pose_source)

        self.diagnostics = LiveDiagnosticsTracker(
            has_gnss=bool(topic_profile.get("gnss_fix")),
            has_imu=bool(topic_profile.get("imu")),
        )
        self.orientation_state = OrientationGuidanceState()

        # Ingestion & calibration caches (bounded!)
        self._ingest_lock = threading.Lock()
        self._rgb_pending: dict[int, tuple[Any, float, int]] = {}
        self._depth_pending: dict[int, tuple[Any, float, int]] = {}
        self._rgb_info_stamps: deque[int] = deque(maxlen=64)
        self._rgb_info_map: dict[int, dict[str, Any]] = {}
        self._depth_info_stamps: deque[int] = deque(maxlen=64)
        self._depth_info_map: dict[int, dict[str, Any]] = {}
        self._imu_ring: deque[tuple[int, float]] = deque(maxlen=600)
        self._imu_stamps: deque[int] = deque(maxlen=600)
        self._gnss_samples: deque[tuple[int, float, float, float]] = deque(maxlen=600)

        # Pair queue: bounded newest-wins queue
        self._pair_queue: deque[tuple[int, Any, Any, int, float]] = deque(maxlen=4)
        self._pair_cond = threading.Condition()

        # Perception & retained observation state (bounded!)
        self._state_lock = threading.RLock()
        self._frame_seq = 0
        self._last_processed_wall_s = 0.0
        self._last_processed_yaw_rad: float | None = None
        self._last_exposure_ns: int | None = None
        self._obs_records: deque[dict[str, Any]] = deque(maxlen=max_retained_obs)
        self._obs_points_map: dict[str, list[tuple[float, float, float]]] = {}
        self._trajectory_ring: deque[tuple[int, float, float, float]] = deque(maxlen=max_retained_frames)
        self._obs_preview_points: deque[tuple[float, float]] = deque(maxlen=800)

        # Guidance & snapshot outputs
        self._metadata: dict[str, Any] = {
            "field_name": "",
            "operator": "",
            "crop": "",
            "notes": "",
        }
        self._recheck_event = threading.Event()
        self._stop_event = threading.Event()
        self._last_recheck_flag = False
        self._snapshot: dict[str, Any] | None = None
        self._trace_lock = threading.Lock()
        self._trace_path = self.session_dir / "telemetry_trace.jsonl"
        self._perception_thread = threading.Thread(target=self._perception_loop, name=f"perc-{session_id}", daemon=True)
        self._geometry_thread = threading.Thread(target=self._geometry_loop, name=f"geom-{session_id}", daemon=True)

    def _build_pose_provider(self, source: str) -> PoseProvider:
        norm = str(source or "auto").strip().lower()
        bf = self.topics["body_frame"]
        ff = self.topics["footprint_frame"]
        imuf = self.topics["imu_frame"]
        if norm in ("wheel_imu", "phase28_wheel_imu", "ekf_heading", "phase28_ekf_heading"):
            mode = "ekf_heading" if "ekf" in norm else "wheel_imu"
            self._phase28_bridge = Phase28WheelImuBridge(
                self.extrinsics, mode=mode, body_frame=bf, footprint_frame=ff, imu_frame=imuf
            )
            return self._phase28_bridge.provider
        if norm in ("zed", "zed_odom"):
            return OdomTopicPoseProvider("zed_odom", self.extrinsics, body_frame=bf, footprint_frame=ff)
        if norm in ("wheel", "wheel_odom"):
            return OdomTopicPoseProvider("wheel_odom", self.extrinsics, body_frame=bf, footprint_frame=ff)
        if norm == "odom_topic":
            return OdomTopicPoseProvider("odom_topic", self.extrinsics, body_frame=bf, footprint_frame=ff)
        # "auto" or "tf": Wildboar 2 prefers dynamic /tf when present; sim also publishes /tf odom->base_link
        if norm == "tf":
            return TfPoseProvider(self.extrinsics, body_frame=bf, footprint_frame=ff)
        if self.topics.get("is_simulation"):
            if self.topics.get("imu"):
                bridge = Phase28WheelImuBridge(
                    self.extrinsics,
                    mode="wheel_imu",
                    body_frame=bf,
                    footprint_frame=ff,
                    imu_frame=imuf,
                )
                if bridge.available:
                    self._phase28_bridge = bridge
                    return bridge.provider
            return OdomTopicPoseProvider("sim_odom", self.extrinsics, body_frame=bf, footprint_frame=ff)
        return TfPoseProvider(self.extrinsics, body_frame=bf, footprint_frame=ff)

    def start(self) -> None:
        self._perception_thread.start()
        self._geometry_thread.start()
        # Produce an immediate initial snapshot so UI renders right away
        self._refresh_snapshot(recheck=False)

    def stop(self) -> None:
        self.diagnostics.set_ended()
        self._stop_event.set()
        with self._pair_cond:
            self._pair_cond.notify_all()
        self._recheck_event.set()
        if self._perception_thread.is_alive():
            self._perception_thread.join(timeout=3.0)
        if self._geometry_thread.is_alive():
            self._geometry_thread.join(timeout=3.0)
        self._refresh_snapshot(recheck=False, final=True)

    def update_metadata(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._state_lock:
            for key in ("field_name", "operator", "crop", "notes"):
                if key in payload and payload[key] is not None:
                    self._metadata[key] = str(payload[key])[:500]
            meta = dict(self._metadata)
        (self.session_dir / "session_metadata.json").write_text(
            json.dumps(meta, indent=2), encoding="utf-8"
        )
        self._refresh_snapshot(recheck=False)
        return meta

    def get_snapshot(self) -> dict[str, Any]:
        with self._state_lock:
            if self._snapshot is not None:
                return dict(self._snapshot)
        return self._refresh_snapshot(recheck=False)

    def ingest_tf(self, msg: Any, *, is_static: bool, receive_ns: int, wall_s: float | None = None) -> None:
        self.extrinsics.add_tf_message(msg, is_static=is_static, receive_ns=receive_ns)
        if isinstance(self.pose_provider, TfPoseProvider) and not is_static:
            accepted = self.pose_provider.push_tf_message(msg, receive_ns, wall_s=wall_s)
            if accepted > 0:
                tfs = getattr(msg, "transforms", [])
                hdr = _header_ns(tfs[0].header) if tfs else None
                self.diagnostics.note_rx("pose", hdr, wall_s=wall_s)

    def ingest_odometry(self, topic_role: str, msg: Any, *, receive_ns: int, wall_s: float | None = None) -> None:
        norm = str(self.pose_source or "auto").strip().lower()
        if isinstance(self.pose_provider, OdomTopicPoseProvider):
            want = "odom"
            if norm in ("zed", "zed_odom"):
                want = "zed_odom"
            elif norm in ("wheel", "wheel_odom"):
                want = "wheel_odom"
            if topic_role == want and self.pose_provider.push_odometry(msg, receive_ns, wall_s=wall_s):
                self.diagnostics.note_rx("pose", _header_ns(msg.header), wall_s=wall_s)
        elif self._phase28_bridge is not None:
            want = "odom" if self.topics.get("is_simulation") else "wheel_odom"
            if topic_role == want and self._phase28_bridge.push_wheel_odom(msg, receive_ns, wall_s=wall_s):
                self.diagnostics.note_rx("pose", _header_ns(msg.header), wall_s=wall_s)

    def ingest_imu(self, msg: Any, *, receive_ns: int, wall_s: float | None = None) -> None:
        now_s = time.monotonic() if wall_s is None else float(wall_s)
        hdr = _header_ns(msg.header)
        self.diagnostics.note_rx("imu", hdr, wall_s=now_s)
        if self._phase28_bridge is not None:
            self._phase28_bridge.push_imu(msg, receive_ns)
        cov0 = float(msg.orientation_covariance[0]) if len(getattr(msg, "orientation_covariance", [])) > 0 else 0.0
        if cov0 == -1.0:
            return
        q = quat_valid_and_normalized((msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w))
        if q is None:
            return
        from scipy.spatial.transform import Rotation

        rot = Rotation.from_quat(list(q)).as_matrix()
        mount_mat = self.extrinsics.lookup(self.topics["body_frame"], self.topics["imu_frame"])
        r_body = rot @ mount_mat[:3, :3].T if mount_mat is not None else rot
        tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, float(r_body[2, 2]))))))
        with self._ingest_lock:
            if not self._imu_stamps or hdr > self._imu_stamps[-1]:
                self._imu_ring.append((hdr, tilt_deg))
                self._imu_stamps.append(hdr)

    def ingest_camera_info(self, role: str, msg: Any, *, wall_s: float | None = None) -> None:
        now_s = time.monotonic() if wall_s is None else float(wall_s)
        rec = self.recon.camera_info_record(msg)
        vals = rec["K"] + rec["P"] + rec["D"] + rec["R"]
        if not all(math.isfinite(v) for v in vals) or rec["K"][0] <= 0 or rec["K"][4] <= 0:
            return
        stamp_ns = int(rec["header_ns"])
        self.diagnostics.note_rx(role, stamp_ns, wall_s=now_s)
        with self._ingest_lock:
            stamps = self._rgb_info_stamps if role == "rgb_info" else self._depth_info_stamps
            mapping = self._rgb_info_map if role == "rgb_info" else self._depth_info_map
            if stamp_ns in mapping:
                mapping[stamp_ns] = rec
                return
            if len(stamps) == stamps.maxlen:
                evicted = stamps.popleft()
                mapping.pop(evicted, None)
            stamps.append(stamp_ns)
            mapping[stamp_ns] = rec

    def ingest_gnss(self, kind: str, msg: Any, *, receive_ns: int, wall_s: float | None = None) -> None:
        self.diagnostics.note_gnss_msg(kind, msg, receive_ns, wall_s=wall_s)
        if kind == "fix" and int(msg.status.status) >= 0:
            lat, lon, alt = float(msg.latitude), float(msg.longitude), float(msg.altitude)
            if math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt):
                t_ns = _header_ns(msg.header)
                with self._ingest_lock:
                    self._gnss_samples.append((t_ns, lat, lon, alt))

    def ingest_image(self, role: str, msg: Any, *, receive_ns: int, wall_s: float | None = None) -> None:
        now_s = time.monotonic() if wall_s is None else float(wall_s)
        stamp_ns = _header_ns(msg.header)
        self.diagnostics.note_rx(role, stamp_ns, wall_s=now_s)

        matched_pair = None
        with self._ingest_lock:
            if role == "rgb":
                target_dict, peer_dict = self._rgb_pending, self._depth_pending
            else:
                target_dict, peer_dict = self._depth_pending, self._rgb_pending

            # Exact or bounded tolerance match
            peer_key = None
            if stamp_ns in peer_dict:
                peer_key = stamp_ns
            elif self.sync_tolerance_ns > 0 and peer_dict:
                best = min(((abs(k - stamp_ns), k) for k in peer_dict), key=lambda x: x[0])
                if best[0] <= self.sync_tolerance_ns:
                    peer_key = best[1]

            if peer_key is not None:
                peer_msg, peer_wall_s, peer_rx_ns = peer_dict.pop(peer_key)
                if role == "rgb":
                    matched_pair = (stamp_ns, msg, peer_msg, max(int(receive_ns), peer_rx_ns), max(now_s, peer_wall_s))
                else:
                    matched_pair = (peer_key, peer_msg, msg, max(int(receive_ns), peer_rx_ns), max(now_s, peer_wall_s))
            else:
                target_dict[stamp_ns] = (msg, now_s, int(receive_ns))
                while len(target_dict) > 16:
                    oldest = min(target_dict)
                    target_dict.pop(oldest)
                    self.diagnostics.note_unpaired(
                        rgb_dropped=1 if role == "rgb" else 0,
                        depth_dropped=1 if role == "depth" else 0,
                    )

        if matched_pair is not None:
            t_pair, rgb_msg, depth_msg, rx_cutoff_ns, enq_wall_s = matched_pair
            self.diagnostics.note_sync_pair(
                _header_ns(rgb_msg.header),
                _header_ns(depth_msg.header),
            )
            with self._pair_cond:
                if len(self._pair_queue) == self._pair_queue.maxlen:
                    self._pair_queue.popleft()
                    self.diagnostics.note_drop_reason("backpressure")
                self._pair_queue.append((t_pair, rgb_msg, depth_msg, rx_cutoff_ns, enq_wall_s))
                self.diagnostics.note_queue_state(len(self._pair_queue), int(self._pair_queue.maxlen or 4))
                self._pair_cond.notify()

    def _lookup_calibrations(self, rgb_ns: int, depth_ns: int) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
        with self._ingest_lock:
            rgb_rec = self._rgb_info_map.get(rgb_ns)
            depth_rec = self._depth_info_map.get(depth_ns)
            if rgb_rec is None and self._rgb_info_stamps:
                # Most recent prior calibration within tolerance
                pos = bisect.bisect_right(list(self._rgb_info_stamps), rgb_ns) - 1
                if pos >= 0:
                    st = list(self._rgb_info_stamps)[pos]
                    if self.camera_info_tolerance_ns == 0 or (rgb_ns - st) <= self.camera_info_tolerance_ns:
                        rgb_rec = self._rgb_info_map.get(st)
            if depth_rec is None and self._depth_info_stamps:
                pos = bisect.bisect_right(list(self._depth_info_stamps), depth_ns) - 1
                if pos >= 0:
                    st = list(self._depth_info_stamps)[pos]
                    if self.camera_info_tolerance_ns == 0 or (depth_ns - st) <= self.camera_info_tolerance_ns:
                        depth_rec = self._depth_info_map.get(st)
            return rgb_rec, depth_rec

    def _imu_tilt_at(self, stamp_ns: int) -> float | None:
        with self._ingest_lock:
            if not self._imu_stamps:
                return None
            stamps = list(self._imu_stamps)
            pos = bisect.bisect_left(stamps, stamp_ns)
            best = None
            for idx in (pos - 1, pos):
                if 0 <= idx < len(stamps):
                    item = self._imu_ring[idx]
                    gap = abs(item[0] - stamp_ns)
                    if gap <= 100_000_000 and (best is None or gap < best[0]):
                        best = (gap, item[1])
            return best[1] if best is not None else None

    def _perception_loop(self) -> None:
        from scipy.spatial.transform import Rotation

        recon = self.recon
        while not self._stop_event.is_set():
            with self._pair_cond:
                while not self._pair_queue and not self._stop_event.is_set():
                    self._pair_cond.wait(timeout=0.2)
                if self._stop_event.is_set() and not self._pair_queue:
                    break
                pair = self._pair_queue.popleft()
                self.diagnostics.note_queue_state(len(self._pair_queue), int(self._pair_queue.maxlen or 4))

            t_pair, rgb_msg_raw, depth_msg, rx_cutoff_ns, enq_wall_s = pair
            proc_t0 = time.perf_counter()

            try:
                rgb_msg = raw_rgb(rgb_msg_raw)
            except Exception:
                self.diagnostics.note_drop_reason("camera_info_mismatch")
                continue

            rgb_ns = _header_ns(rgb_msg.header)
            depth_ns = _header_ns(depth_msg.header)
            rgb_cal, depth_cal = self._lookup_calibrations(rgb_ns, depth_ns)
            if rgb_cal is None or depth_cal is None:
                self.diagnostics.note_drop_reason("camera_info_mismatch")
                continue
            try:
                delta = recon.camera_info_pair_difference(rgb_cal, depth_cal)
            except Exception:
                self.diagnostics.note_drop_reason("camera_info_mismatch")
                continue
            if delta is not None:
                self.diagnostics.note_drop_reason("camera_info_mismatch")
                continue

            tf_res = self.pose_provider.lookup_optical_transform(
                rgb_ns, rx_cutoff_ns, str(rgb_msg.header.frame_id), max_age_ns=max(self.odom_max_gap_ns, 150_000_000)
            )
            if tf_res[0] is None:
                self.diagnostics.note_drop_reason("pose_unavailable")
                continue
            transform, pose_sample = tf_res

            # Rate-limit static cadence while always admitting orientation turns immediately
            now_s = time.monotonic()
            yaw_delta_deg = 0.0
            if self._last_processed_yaw_rad is not None:
                yaw_delta_deg = abs(math.degrees(math.remainder(pose_sample.yaw_rad - self._last_processed_yaw_rad, math.tau)))
            if (
                self._last_processed_wall_s > 0.0
                and (now_s - self._last_processed_wall_s) < self.min_frame_interval_s
                and yaw_delta_deg < 8.0
            ):
                continue

            # Attitude tilt check
            tq = transform.transform.rotation
            r_odom_opt = Rotation.from_quat([float(tq.x), float(tq.y), float(tq.z), float(tq.w)]).as_matrix()
            ext = self.extrinsics.lookup(self.topics["body_frame"], str(rgb_msg.header.frame_id).lstrip("/"))
            if ext is not None:
                r_body = r_odom_opt @ ext[:3, :3].T
                cam_tilt = float(math.degrees(math.acos(max(-1.0, min(1.0, float(r_body[2, 2]))))))
            else:
                cam_tilt = 0.0
            imu_tilt = self._imu_tilt_at(rgb_ns)
            if self.max_tilt_deg > 0.0 and (cam_tilt > self.max_tilt_deg or (imu_tilt is not None and imu_tilt > self.max_tilt_deg)):
                self.diagnostics.note_drop_reason("tilt_rejected")
                continue

            try:
                frame_res = recon.process_pair(self._frame_seq, rgb_msg, depth_msg, transform, rgb_cal)
            except Exception:
                self.diagnostics.note_drop_reason("camera_info_mismatch")
                continue

            self._frame_seq += 1
            frame_idx = self._frame_seq
            self._last_processed_wall_s = now_s
            self._last_processed_yaw_rad = pose_sample.yaw_rad
            self._last_exposure_ns = t_pair

            new_records: list[dict[str, Any]] = []
            new_points: dict[str, list[tuple[float, float, float]]] = {}
            new_preview_pts: list[tuple[float, float]] = []

            for rank, cluster in enumerate(frame_res["clusters"]):
                pts = recon.representative_points(cluster["points"])
                if len(pts) < 5:
                    continue
                oid = f"live_{frame_idx:05d}_{rank:02d}"
                _, endpoint_records = recon.classify_cluster_endpoints(
                    cluster, frame_res, transform, rgb_cal, oid, t_pair, int(rgb_cal["header_ns"])
                )
                new_records.append({
                    "observation_id": oid,
                    "frame_index": frame_idx,
                    "timestamp_ns": t_pair,
                    "source": self.pose_provider.source_id,
                    "coordinate_frame": "odom",
                    "point_count_full": int(cluster["point_count_full"]),
                    "point_count_serialized": len(pts),
                    "direction_deg_local_odom": cluster["direction_deg"],
                    "normal_offset_local_odom_m": cluster["normal_offset_local"],
                    "span_m": cluster["span_m"],
                    "rmse_m_preliminary": cluster["rmse_m"],
                    "endpoint_extrema": cluster["endpoint_observations"],
                    "endpoint_classifications": endpoint_records,
                })
                new_points[oid] = [tuple(float(v) for v in p) for p in pts]
                for p in pts[::3]:
                    new_preview_pts.append((float(p[0]), float(p[1])))

            with self._state_lock:
                for rec in new_records:
                    if len(self._obs_records) == self._obs_records.maxlen:
                        evicted = self._obs_records.popleft()
                        self._obs_points_map.pop(str(evicted.get("observation_id", "")), None)
                    self._obs_records.append(rec)
                self._obs_points_map.update(new_points)
                self._trajectory_ring.append((t_pair, pose_sample.x_m, pose_sample.y_m, pose_sample.yaw_rad))
                for xy in new_preview_pts:
                    self._obs_preview_points.append(xy)

            done_wall_s = time.monotonic()
            pose_age_ms = (rgb_ns - pose_sample.stamp_ns) / 1e6
            self.diagnostics.note_processed_frame(
                pair_enqueued_wall_s=enq_wall_s,
                frame_done_wall_s=done_wall_s,
                frame_proc_s=time.perf_counter() - proc_t0,
                pose_age_ms=pose_age_ms,
            )

            # Check whether orientation change should trigger immediate geometry re-evaluation
            if self.orientation_state.observe_yaw(
                pose_sample.yaw_rad, threshold_deg=self.orientation_recheck_deg, frame_processed=True
            ):
                self._last_recheck_flag = True
                self._recheck_event.set()
            elif (
                self.orientation_state.viewpoint_change_detected
                and not self.orientation_state.recheck_after_orientation_change
                and self.orientation_state.fresh_frames_since_turn >= 2
            ):
                self._last_recheck_flag = True
                self._recheck_event.set()

    def _geometry_loop(self) -> None:
        while not self._stop_event.is_set():
            triggered = self._recheck_event.wait(timeout=self.update_interval_s)
            if self._stop_event.is_set():
                break
            self._recheck_event.clear()
            recheck = triggered or self._last_recheck_flag
            self._last_recheck_flag = False
            self._refresh_snapshot(recheck=recheck)

    def _refresh_snapshot(self, *, recheck: bool = False, final: bool = False) -> dict[str, Any]:
        fit_t0 = time.perf_counter()
        with self._state_lock:
            records = list(self._obs_records)
            obs_points_map = dict(self._obs_points_map)
            traj_ring = list(self._trajectory_ring)
            obs_preview = list(self._obs_preview_points)
            last_exposure_ns = self._last_exposure_ns
            meta = dict(self._metadata)

        poses = self.pose_provider.snapshot_poses(limit=1000)
        if not poses and traj_ring:
            poses = [{"timestamp_ns": float(t), "x_m": x, "y_m": y, "yaw_rad": yaw} for t, x, y, yaw in traj_ring]

        pose_quality = self.pose_provider.quality(time.monotonic())
        diag_snap = self.diagnostics.snapshot(
            pose_quality=pose_quality,
            travel_m=self.pose_provider.total_travel_m(),
            update_interval_s=self.update_interval_s,
        )
        valid_pairs = int(diag_snap["sync"]["processed_frames"])
        total_pairs = int(diag_snap["sync"]["paired_frames"])

        if valid_pairs == 0:
            geom_res: dict[str, Any] = {
                "status": "NO_MATCHED_FRAMES",
                "reason": "Waiting for paired RGB-D frames with causal pose.",
                "diagnostics": {"total_line_observations": 0},
            }
        else:
            geom_res = estimate_field_geometry(
                {"observation_records": records, "odom_frame": "odom"},
                config=self.config,
                observations_points=obs_points_map,
                odom_poses=poses,
            )

        self.diagnostics.note_geometry_fit(time.perf_counter() - fit_t0)
        diag_snap = self.diagnostics.snapshot(
            pose_quality=pose_quality,
            travel_m=self.pose_provider.total_travel_m(),
            update_interval_s=self.update_interval_s,
        )

        # Keep orientation guidance state synchronized
        current_yaw = poses[-1]["yaw_rad"] if poses else None
        if str(geom_res.get("status")) == "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT":
            self.orientation_state.reset_for_deficit(current_yaw)
        elif str(geom_res.get("status")) == "GEOMETRY_READY":
            self.orientation_state.clear_deficit()

        sparse_diag, sparse_walls = _sparse_preview_candidates(records, obs_points_map)

        guidance_bundle = evaluate_live_guidance(
            geometry_result=geom_res,
            valid_pairs=valid_pairs,
            total_pairs=total_pairs,
            last_exposure_ns=last_exposure_ns,
            config=self.config,
            diagnostics=diag_snap,
            orientation_state=self.orientation_state,
            sparse_diagnostic=sparse_diag,
            recheck_triggered=recheck,
        )

        # Determine progressive display walls (accepted -> partial -> sparse preview)
        gm = geom_res.get("geometry_model")
        partial_walls = ((geom_res.get("partial_estimates") or {}).get("wall_candidates")) or []
        if gm and isinstance(gm.get("walls"), list) and gm["walls"]:
            display_walls = gm["walls"]
            walls_source = "accepted_geometry_model"
        elif partial_walls:
            display_walls = partial_walls
            walls_source = "partial_wall_candidates"
        else:
            display_walls = sparse_walls
            walls_source = "sparse_preview_candidates" if sparse_walls else "none"

        # Optional conservative RTK ENU preview (never simulated, requires >= 2m baseline)
        with self._ingest_lock:
            gnss_pts = list(self._gnss_samples)
        geo_align = _fit_live_enu_alignment(gnss_pts, poses, is_simulation=bool(self.topics.get("is_simulation")))

        traj_xy = [[round(float(p["x_m"]), 4), round(float(p["y_m"]), 4)] for p in poses[-600:]]
        obs_xy = [[round(float(x), 4), round(float(y), 4)] for x, y in obs_preview]
        robot_pose_odom = (
            {
                "x_m": round(float(poses[-1]["x_m"]), 4),
                "y_m": round(float(poses[-1]["y_m"]), 4),
                "yaw_rad": round(float(poses[-1]["yaw_rad"]), 4),
                "yaw_deg": round(math.degrees(float(poses[-1]["yaw_rad"])), 2),
            }
            if poses
            else None
        )

        geo_overlay: dict[str, Any] = {"valid": False, "reason": geo_align.get("reason")}
        if geo_align.get("valid"):
            geo_walls = []
            for w in display_walls:
                ends = w.get("endpoints_xy_odom_m") or []
                if len(ends) == 2:
                    geo_walls.append({
                        "wall_index": w.get("wall_index"),
                        "start_wgs84": _transform_xy_to_wgs84(ends[0], geo_align),
                        "end_wgs84": _transform_xy_to_wgs84(ends[1], geo_align),
                    })
            geo_overlay = {
                "valid": True,
                "origin_wgs84": geo_align["origin_wgs84"],
                "alignment_rmse_m": geo_align["rmse_m"],
                "trajectory_wgs84": [_transform_xy_to_wgs84(pt, geo_align) for pt in traj_xy[::2]],
                "robot_pose_wgs84": _transform_xy_to_wgs84([robot_pose_odom["x_m"], robot_pose_odom["y_m"]], geo_align)
                if robot_pose_odom
                else None,
                "walls_wgs84": geo_walls,
            }

        snap = {
            "session_id": self.session_id,
            "updated_at": _now_iso(),
            "final": bool(final),
            "coordinate_frame": "odom",
            "units": {"position": "m", "orientation": "deg"},
            "experimental": True,
            "shadow": True,
            "mission_approved": False,
            "execution_authorized": False,
            "auto_stop": False,
            "commands_robot": False,
            "metadata": meta,
            "pose_source": self.pose_provider.source_id,
            "robot_pose_odom": robot_pose_odom,
            "trajectory_xy": traj_xy,
            "observation_points_xy": obs_xy,
            "geometry_status": str(geom_res.get("status")),
            "geometry_reason": geom_res.get("reason"),
            "geometry_model": gm,
            "partial_estimates": geom_res.get("partial_estimates"),
            "sparse_diagnostic": sparse_diag,
            "display_walls": display_walls,
            "display_walls_source": walls_source,
            "retained_observations": len(records),
            "geographic_preview": geo_overlay,
            "guidance": guidance_bundle["phase29"],
            "operator_recommendation": guidance_bundle["operator_recommendation"],
            "diagnostics": diag_snap,
        }
        with self._state_lock:
            self._snapshot = snap
        self._append_trace(snap)
        if final:
            (self.session_dir / "final_snapshot.json").write_text(json.dumps(snap, indent=2), encoding="utf-8")
        return snap

    def _append_trace(self, snap: dict[str, Any]) -> None:
        gm = snap.get("geometry_model") or {}
        ext = gm.get("common_longitudinal_extent_m")
        obs_span = None
        if isinstance(ext, (list, tuple)) and len(ext) == 2:
            obs_span = float(ext[1]) - float(ext[0])
        elif snap["operator_recommendation"]["deficits"].get("common_span_m") is not None:
            obs_span = float(snap["operator_recommendation"]["deficits"]["common_span_m"])
        compact = {
            "updated_at": snap["updated_at"],
            "session_elapsed_s": snap["diagnostics"]["session_elapsed_s"],
            "geometry_status": snap["geometry_status"],
            "guidance_status": snap["guidance"]["status"],
            "priority_step": snap["operator_recommendation"]["priority_step"],
            "viewpoint_first_active": bool(snap["operator_recommendation"].get("viewpoint_first_active")),
            "recheck_after_orientation_change": bool(
                snap["operator_recommendation"].get("recheck_after_orientation_change")
            ),
            "walls_displayed": len(snap.get("display_walls") or []),
            "walls_model": gm.get("wall_count"),
            "travel_m": snap["diagnostics"]["localization"]["travel_m"],
            "processed_frames": snap["diagnostics"]["sync"]["processed_frames"],
            "common_span_m": snap["operator_recommendation"]["deficits"].get("common_span_m"),
            "observed_span_m": round(obs_span, 3) if obs_span is not None else None,
            "deficit_m": snap["operator_recommendation"]["deficits"].get("common_span_deficit_m"),
            "e2e_p50_ms": snap["diagnostics"]["processing"]["end_to_end_latency_ms"].get("p50"),
            "e2e_p95_ms": snap["diagnostics"]["processing"]["end_to_end_latency_ms"].get("p95"),
            "fit_latest_ms": snap["diagnostics"]["processing"]["geometry_fit_ms"].get("latest"),
            "rss_mb": snap["diagnostics"]["processing"].get("rss_mb"),
            "mission_approved": bool(snap["mission_approved"]),
            "auto_stop": bool(snap["auto_stop"]),
            "commands_robot": bool(snap["commands_robot"]),
        }
        try:
            with self._trace_lock, self._trace_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(compact) + "\n")
        except OSError:
            pass


class RosbagRealtimeReplaySource:
    """Real-time chronological SQLite3 rosbag replay with pause/resume/speed controls."""

    def __init__(
        self,
        *,
        bag_path: Path,
        engine: LiveAcquisitionEngine,
        playback_rate: float = 1.0,
    ) -> None:
        self.bag_path = Path(bag_path).expanduser().resolve(strict=True)
        self.engine = engine
        self.playback_rate = max(0.1, min(10.0, float(playback_rate)))
        self._paused = False
        self._pause_cond = threading.Condition()
        self._stop_event = threading.Event()
        self._completed = False
        self._error: str | None = None
        self._thread = threading.Thread(target=self._run, name=f"bag-{engine.session_id}", daemon=True)

    @property
    def completed(self) -> bool:
        return self._completed

    @property
    def error(self) -> str | None:
        return self._error

    def start(self) -> None:
        self._thread.start()

    def pause(self) -> None:
        with self._pause_cond:
            self._paused = True
            self.engine.diagnostics.set_paused(True)
            self._pause_cond.notify_all()

    def resume(self) -> None:
        with self._pause_cond:
            self._paused = False
            self.engine.diagnostics.set_paused(False)
            self._pause_cond.notify_all()

    def stop(self) -> None:
        self._stop_event.set()
        with self._pause_cond:
            self._paused = False
            self._pause_cond.notify_all()
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)

    def _run(self) -> None:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        try:
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(uri=str(self.bag_path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
            )
            topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
            tcfg = self.engine.topics
            wanted_map: dict[str, tuple[str, Any]] = {}
            role_topics = [
                ("rgb", tcfg["rgb"]),
                ("depth", tcfg["depth"]),
                ("rgb_info", tcfg["rgb_info"]),
                ("depth_info", tcfg["depth_info"]),
                ("tf", tcfg["tf"]),
                ("tf_static", tcfg["tf_static"]),
                ("imu", tcfg["imu"]),
                ("odom", tcfg["odom"]),
            ]
            if tcfg.get("wheel_odom") and tcfg["wheel_odom"] != tcfg["odom"]:
                role_topics.append(("wheel_odom", tcfg["wheel_odom"]))
            if tcfg.get("zed_odom") and tcfg["zed_odom"] not in (tcfg["odom"], tcfg.get("wheel_odom")):
                role_topics.append(("zed_odom", tcfg["zed_odom"]))
            for gk in ("fix", "navpvt", "navstatus"):
                tname = tcfg.get(f"gnss_{gk}")
                if tname:
                    role_topics.append((f"gnss_{gk}", tname))

            for role, tname in role_topics:
                if tname in topic_types:
                    try:
                        wanted_map[tname] = (role, get_message(topic_types[tname]))
                    except Exception:
                        continue
            if wanted_map:
                reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted_map)))

            bag_anchor_ns: int | None = None
            wall_anchor_s = time.monotonic()
            was_paused = False
            while reader.has_next() and not self._stop_event.is_set():
                with self._pause_cond:
                    while self._paused and not self._stop_event.is_set():
                        was_paused = True
                        self._pause_cond.wait(timeout=0.1)
                if self._stop_event.is_set():
                    break
                topic, raw, bag_rx_ns = reader.read_next()
                bag_rx_ns = int(bag_rx_ns)
                if bag_anchor_ns is None or was_paused:
                    bag_anchor_ns = bag_rx_ns
                    wall_anchor_s = time.monotonic()
                    was_paused = False
                target_wall_s = wall_anchor_s + (bag_rx_ns - bag_anchor_ns) / (1e9 * self.playback_rate)
                while not self._stop_event.is_set():
                    rem = target_wall_s - time.monotonic()
                    if rem <= 0.001:
                        break
                    time.sleep(min(0.05, rem))
                if self._stop_event.is_set():
                    break
                entry = wanted_map.get(topic)
                if entry is None:
                    continue
                role, cls = entry
                msg = deserialize_message(raw, cls)
                rx_wall = time.monotonic()
                if role in ("rgb", "depth"):
                    self.engine.ingest_image(role, msg, receive_ns=bag_rx_ns, wall_s=rx_wall)
                elif role in ("rgb_info", "depth_info"):
                    self.engine.ingest_camera_info(role, msg, wall_s=rx_wall)
                elif role == "tf":
                    self.engine.ingest_tf(msg, is_static=False, receive_ns=bag_rx_ns, wall_s=rx_wall)
                elif role == "tf_static":
                    self.engine.ingest_tf(msg, is_static=True, receive_ns=bag_rx_ns, wall_s=rx_wall)
                elif role == "imu":
                    self.engine.ingest_imu(msg, receive_ns=bag_rx_ns, wall_s=rx_wall)
                elif role in ("odom", "wheel_odom", "zed_odom"):
                    self.engine.ingest_odometry(role, msg, receive_ns=bag_rx_ns, wall_s=rx_wall)
                elif role.startswith("gnss_"):
                    self.engine.ingest_gnss(role.removeprefix("gnss_"), msg, receive_ns=bag_rx_ns, wall_s=rx_wall)

            if not self._stop_event.is_set():
                drain_deadline = time.monotonic() + 0.3
                while time.monotonic() < drain_deadline:
                    with self.engine._pair_cond:
                        if not self.engine._pair_queue:
                            break
                    time.sleep(0.02)
                self.engine.stop()
                self._completed = True
        except Exception as exc:
            self._error = f"{type(exc).__name__}: {exc}"
        finally:
            self.engine.diagnostics.set_ended()


class LiveRos2SensorSource:
    """Strictly read-only ROS 2 subscriber source + optional manual ros2 bag capture."""

    def __init__(
        self,
        *,
        engine: LiveAcquisitionEngine,
        record_bag: bool = False,
        record_out_dir: Path | None = None,
    ) -> None:
        self.engine = engine
        self.record_bag_enabled = bool(record_bag)
        self.record_out_dir = record_out_dir
        self._stop_event = threading.Event()
        self._record_proc: subprocess.Popen | None = None
        self._record_log_fh: Any | None = None
        self._recording_info: dict[str, Any] = {
            "active": False,
            "bag_name": None,
            "path": None,
            "validated": False,
            "validation": None,
        }
        self._error: str | None = None
        self._thread = threading.Thread(target=self._run, name=f"ros2-{engine.session_id}", daemon=True)

    @property
    def error(self) -> str | None:
        return self._error

    def recording_status(self) -> dict[str, Any]:
        info = dict(self._recording_info)
        if self._record_proc is not None:
            info["active"] = self._record_proc.poll() is None
        return info

    def start(self) -> None:
        self._thread.start()

    def stop_recording(self) -> dict[str, Any]:
        proc = self._record_proc
        try:
            if proc is not None and proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                    proc.wait(timeout=8.0)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if proc.poll() is None:
                        proc.terminate()
                        proc.wait(timeout=3.0)
        finally:
            if self._record_log_fh is not None:
                try:
                    self._record_log_fh.close()
                except Exception:
                    pass
                self._record_log_fh = None
        self._recording_info["active"] = False
        if self.record_out_dir and self.record_out_dir.is_dir():
            try:
                self._recording_info["validation"] = validate_recording(self.record_out_dir)
                self._recording_info["validated"] = bool(
                    (self._recording_info["validation"] or {}).get("valid", False)
                )
            except Exception as exc:
                self._recording_info["validation"] = {"valid": False, "errors": [str(exc)]}
                self._recording_info["validated"] = False
        return dict(self._recording_info)

    def stop(self) -> None:
        self._stop_event.set()
        self.stop_recording()
        if self._thread.is_alive():
            self._thread.join(timeout=4.0)

    def _run(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message

        context = None
        node = None
        executor = None
        try:
            context = rclpy.Context()
            context.init()
            node = Node(f"geozigzag_live_acq_{uuid.uuid4().hex[:8]}", context=context)

            # Give DDS discovery a brief window to see active publishers
            deadline = time.monotonic() + 2.5
            avail: dict[str, str] = {}
            while time.monotonic() < deadline and not self._stop_event.is_set():
                avail = {name: types[0] for name, types in node.get_topic_names_and_types() if types}
                if any(t in avail for t in (self.engine.topics["depth"], "/tf", "/wildboar_sim/odom", "/wildboar2/odom")):
                    break
                time.sleep(0.1)

            def _qos_for(topic_name: str, default_reliable: bool = False) -> QoSProfile:
                if topic_name == "/tf_static":
                    return QoSProfile(
                        depth=10,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        history=HistoryPolicy.KEEP_LAST,
                    )
                try:
                    pubs = node.get_publishers_info_by_topic(topic_name)
                    if pubs:
                        pub_qos = pubs[0].qos_profile
                        return QoSProfile(
                            depth=20,
                            reliability=pub_qos.reliability,
                            durability=pub_qos.durability,
                            history=HistoryPolicy.KEEP_LAST,
                        )
                except Exception:
                    pass
                return QoSProfile(
                    depth=20,
                    reliability=ReliabilityPolicy.RELIABLE if default_reliable else ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                )

            tcfg = self.engine.topics
            subs = []
            sub_specs: list[tuple[str, str, bool]] = [
                ("rgb", tcfg["rgb"], False),
                ("depth", tcfg["depth"], False),
                ("rgb_info", tcfg["rgb_info"], False),
                ("depth_info", tcfg["depth_info"], False),
                ("tf", tcfg["tf"], True),
                ("tf_static", tcfg["tf_static"], True),
                ("imu", tcfg["imu"], False),
                ("odom", tcfg["odom"], True),
            ]
            if tcfg.get("wheel_odom") and tcfg["wheel_odom"] != tcfg["odom"]:
                sub_specs.append(("wheel_odom", tcfg["wheel_odom"], True))
            if tcfg.get("zed_odom") and tcfg["zed_odom"] not in (tcfg["odom"], tcfg.get("wheel_odom")):
                sub_specs.append(("zed_odom", tcfg["zed_odom"], True))
            for gk in ("fix", "navpvt", "navstatus"):
                tname = tcfg.get(f"gnss_{gk}")
                if tname:
                    sub_specs.append((f"gnss_{gk}", tname, False))

            record_topics: list[str] = []
            for role, tname, def_rel in sub_specs:
                mtype = avail.get(tname)
                if mtype is None:
                    # Fallback type mapping even before publisher appears
                    fallback = {
                        "rgb": "sensor_msgs/msg/CompressedImage" if tcfg.get("rgb_is_compressed") else "sensor_msgs/msg/Image",
                        "depth": "sensor_msgs/msg/Image",
                        "rgb_info": "sensor_msgs/msg/CameraInfo",
                        "depth_info": "sensor_msgs/msg/CameraInfo",
                        "tf": "tf2_msgs/msg/TFMessage",
                        "tf_static": "tf2_msgs/msg/TFMessage",
                        "imu": "sensor_msgs/msg/Imu",
                        "odom": "nav_msgs/msg/Odometry",
                        "wheel_odom": "nav_msgs/msg/Odometry",
                        "zed_odom": "nav_msgs/msg/Odometry",
                        "gnss_fix": "sensor_msgs/msg/NavSatFix",
                        "gnss_navpvt": "ublox_msgs/msg/NavPVT",
                        "gnss_navstatus": "ublox_msgs/msg/NavSTATUS",
                    }.get(role)
                    mtype = fallback
                if not mtype:
                    continue
                try:
                    cls = get_message(mtype)
                except Exception:
                    continue

                def _make_cb(r_role: str):
                    def _cb(msg: Any) -> None:
                        rx_wall = time.monotonic()
                        rx_ns = int(rx_wall * 1_000_000_000)
                        if r_role in ("rgb", "depth"):
                            self.engine.ingest_image(r_role, msg, receive_ns=rx_ns, wall_s=rx_wall)
                        elif r_role in ("rgb_info", "depth_info"):
                            self.engine.ingest_camera_info(r_role, msg, wall_s=rx_wall)
                        elif r_role == "tf":
                            self.engine.ingest_tf(msg, is_static=False, receive_ns=rx_ns, wall_s=rx_wall)
                        elif r_role == "tf_static":
                            self.engine.ingest_tf(msg, is_static=True, receive_ns=rx_ns, wall_s=rx_wall)
                        elif r_role == "imu":
                            self.engine.ingest_imu(msg, receive_ns=rx_ns, wall_s=rx_wall)
                        elif r_role in ("odom", "wheel_odom", "zed_odom"):
                            self.engine.ingest_odometry(r_role, msg, receive_ns=rx_ns, wall_s=rx_wall)
                        elif r_role.startswith("gnss_"):
                            self.engine.ingest_gnss(r_role.removeprefix("gnss_"), msg, receive_ns=rx_ns, wall_s=rx_wall)
                    return _cb

                subs.append(node.create_subscription(cls, tname, _make_cb(role), _qos_for(tname, def_rel)))
                record_topics.append(tname)

            if self.record_bag_enabled and self.record_out_dir is not None and record_topics:
                free_bytes = shutil.disk_usage(self.record_out_dir.parent).free
                if free_bytes < 2 * 1024**3:
                    self._recording_info["error"] = "Need >= 2 GiB free disk space to record."
                elif not self.record_out_dir.exists():
                    rec_cmd = ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(self.record_out_dir), *sorted(set(record_topics))]
                    log_path = self.record_out_dir.parent / f"{self.record_out_dir.name}.record.log"
                    self._record_log_fh = open(log_path, "ab")
                    self._record_proc = subprocess.Popen(
                        rec_cmd,
                        stdout=subprocess.DEVNULL,
                        stderr=self._record_log_fh,
                        shell=False,
                        start_new_session=True,
                    )
                    self._recording_info.update(
                        active=True,
                        bag_name=self.record_out_dir.name,
                        path=str(self.record_out_dir),
                        validated=False,
                    )

            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            while not self._stop_event.is_set() and rclpy.ok(context=context):
                executor.spin_once(timeout_sec=0.05)
        except Exception as exc:
            self._error = f"{type(exc).__name__}: {exc}"
        finally:
            if executor is not None and node is not None:
                try:
                    executor.remove_node(node)
                except Exception:
                    pass
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
            if context is not None:
                try:
                    context.shutdown()
                except Exception:
                    pass


class LiveAcquisitionManager:
    """Server-owned manager for live ROS 2 acquisition and real-time rosbag replay sessions."""

    def __init__(
        self,
        *,
        recording_roots: list[Path] | None = None,
        sessions_root: Path | None = None,
        config_path: Path | None = None,
    ) -> None:
        self.recording_roots = list(recording_roots or [DEFAULT_PHASE2_BAG_ROOT])
        self.sessions_root = Path(sessions_root or DEFAULT_LIVE_SESSIONS_DIR).expanduser().resolve()
        self.sessions_root.mkdir(parents=True, exist_ok=True)
        self.config_path = Path(config_path or DEFAULT_SURVEY_CONFIG_PATH).expanduser().resolve(strict=True)
        self.config = json.loads(self.config_path.read_text(encoding="utf-8"))
        self._lock = threading.RLock()
        self._sessions: dict[str, dict[str, Any]] = {}
        self._active_id: str | None = None

    def capabilities(self) -> dict[str, Any]:
        ros_ok = False
        phase28_ok = False
        phase29_ok = False
        try:
            import rclpy  # noqa: F401
            ros_ok = True
        except Exception:
            pass
        phase28_ok = (REPO_ROOT / "experiments" / "phase28" / "localize.py").is_file()
        phase29_ok = (REPO_ROOT / "experiments" / "phase29" / "guidance.py").is_file()
        return {
            "enabled": True,
            "experimental": True,
            "shadow": True,
            "mission_approved": False,
            "ros2_available": ros_ok,
            "phase28_bridge_available": phase28_ok,
            "phase29_guidance_available": phase29_ok,
            "default_update_interval_s": 1.5,
            "pose_sources": [
                {"id": "auto", "label": "Auto (TF / primary odom)"},
                {"id": "tf", "label": "TF (odom -> base)"},
                {"id": "odom_topic", "label": "Odometry topic"},
                {"id": "zed_odom", "label": "ZED visual odometry"},
                {"id": "wheel_odom", "label": "Wheel odometry"},
                *(
                    [
                        {"id": "wheel_imu", "label": "Phase 2.8 Wheel + IMU"},
                        {"id": "ekf_heading", "label": "Phase 2.8 Planar EKF"},
                    ]
                    if phase28_ok
                    else []
                ),
            ],
        }

    def list_sessions(self) -> list[dict[str, Any]]:
        with self._lock:
            return [self._session_summary(rec) for rec in sorted(self._sessions.values(), key=lambda x: x["started_at"], reverse=True)]

    def start_session(self, body: dict[str, Any]) -> dict[str, Any]:
        mode = str(body.get("mode", "rosbag_replay")).strip().lower()
        if mode not in ("rosbag_replay", "ros2_live"):
            raise ValueError("mode must be 'rosbag_replay' or 'ros2_live'.")
        pose_source = str(body.get("pose_source", "auto")).strip().lower()
        update_interval_s = float(body.get("update_interval_s", 1.5))
        playback_rate = float(body.get("playback_rate", 1.0))
        record_bag = bool(body.get("record_bag", False))
        metadata = body.get("metadata") if isinstance(body.get("metadata"), dict) else {}

        with self._lock:
            if self._active_id and self._active_id in self._sessions:
                active = self._sessions[self._active_id]
                if active["status"] in ("RUNNING", "PAUSED"):
                    raise RuntimeError("A live session is already active. Stop it before starting another.")

            session_id = f"live_{uuid.uuid4().hex[:24]}"
            session_dir = self.sessions_root / session_id
            session_dir.mkdir(parents=True, exist_ok=True)

            if mode == "rosbag_replay":
                recording_id = body.get("recording_id")
                if not recording_id:
                    raise ValueError("recording_id is required for rosbag_replay.")
                bag_path = resolve_recording(self.recording_roots, str(recording_id))
                import rosbag2_py

                rdr = rosbag2_py.SequentialReader()
                rdr.open(
                    rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
                    rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
                )
                topic_types = {item.name: item.type for item in rdr.get_all_topics_and_types()}
                t_profile = resolve_live_topic_profile(topic_types, self.config)
                engine = LiveAcquisitionEngine(
                    session_id=session_id,
                    session_dir=session_dir,
                    config=self.config,
                    topic_profile=t_profile,
                    pose_source=pose_source,
                    update_interval_s=update_interval_s,
                )
                if metadata:
                    engine.update_metadata(metadata)
                source = RosbagRealtimeReplaySource(bag_path=bag_path, engine=engine, playback_rate=playback_rate)
            else:
                import rclpy
                from rclpy.node import Node

                ctx = rclpy.Context()
                ctx.init()
                probe = Node(f"gzz_probe_{uuid.uuid4().hex[:6]}", context=ctx)
                try:
                    t0 = time.monotonic()
                    avail: dict[str, str] = {}
                    while time.monotonic() - t0 < 1.5:
                        avail = {n: ts[0] for n, ts in probe.get_topic_names_and_types() if ts}
                        if any(k in avail for k in ("/tf", "/wildboar_sim/odom", "/wildboar2/odom")):
                            break
                        time.sleep(0.1)
                finally:
                    probe.destroy_node()
                    ctx.shutdown()

                t_profile = resolve_live_topic_profile(avail, self.config)
                engine = LiveAcquisitionEngine(
                    session_id=session_id,
                    session_dir=session_dir,
                    config=self.config,
                    topic_profile=t_profile,
                    pose_source=pose_source,
                    update_interval_s=update_interval_s,
                )
                if metadata:
                    engine.update_metadata(metadata)
                rec_dir = None
                if record_bag:
                    raw_name = str(body.get("record_name") or f"live_capture_{time.strftime('%Y%m%d_%H%M%S')}")
                    if not _SAFE_BAG_NAME.fullmatch(raw_name):
                        raise ValueError("Invalid record_name.")
                    rec_dir = session_dir / "recorded_bags" / raw_name
                    rec_dir.parent.mkdir(parents=True, exist_ok=True)
                source = LiveRos2SensorSource(engine=engine, record_bag=record_bag, record_out_dir=rec_dir)

            record = {
                "session_id": session_id,
                "mode": mode,
                "pose_source": engine.pose_provider.source_id,
                "recording_id": body.get("recording_id"),
                "playback_rate": playback_rate,
                "started_at": _now_iso(),
                "status": "RUNNING",
                "engine": engine,
                "source": source,
            }
            self._sessions[session_id] = record
            self._active_id = session_id

        engine.start()
        source.start()
        return self.get_session(session_id)

    def get_session(self, session_id: str) -> dict[str, Any]:
        if not isinstance(session_id, str) or not _SAFE_SESSION_ID.fullmatch(session_id):
            raise ValueError("Invalid session_id.")
        with self._lock:
            rec = self._sessions.get(session_id)
            if rec is None:
                raise KeyError("Unknown live session.")
            source = rec["source"]
            if rec["status"] in ("RUNNING", "PAUSED"):
                if getattr(source, "error", None):
                    rec["status"] = "ERROR"
                    if self._active_id == session_id:
                        self._active_id = None
                elif getattr(source, "completed", False):
                    rec["status"] = "COMPLETED"
                    if self._active_id == session_id:
                        self._active_id = None
            snap = rec["engine"].get_snapshot()
            out = {
                **self._session_summary(rec),
                "snapshot": snap,
                "source_error": getattr(source, "error", None),
                "recording": source.recording_status() if hasattr(source, "recording_status") else None,
            }
            return out

    def control_session(self, session_id: str, action: str) -> dict[str, Any]:
        if not isinstance(session_id, str) or not _SAFE_SESSION_ID.fullmatch(session_id):
            raise ValueError("Invalid session_id.")
        act = str(action or "").strip().lower()
        if act not in ("pause", "resume", "stop", "stop_recording"):
            raise ValueError("Unsupported control action.")
        with self._lock:
            rec = self._sessions.get(session_id)
            if rec is None:
                raise KeyError("Unknown live session.")
            source = rec["source"]
            engine = rec["engine"]
            if act == "pause" and hasattr(source, "pause"):
                source.pause()
                rec["status"] = "PAUSED"
            elif act == "resume" and hasattr(source, "resume"):
                source.resume()
                rec["status"] = "RUNNING"
            elif act == "stop_recording" and hasattr(source, "stop_recording"):
                source.stop_recording()
            elif act == "stop":
                source.stop()
                engine.stop()
                rec["status"] = "STOPPED"
                if self._active_id == session_id:
                    self._active_id = None
        return self.get_session(session_id)

    def update_session_metadata(self, session_id: str, metadata: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(session_id, str) or not _SAFE_SESSION_ID.fullmatch(session_id):
            raise ValueError("Invalid session_id.")
        with self._lock:
            rec = self._sessions.get(session_id)
            if rec is None:
                raise KeyError("Unknown live session.")
            updated = rec["engine"].update_metadata(metadata)
        return {"session_id": session_id, "metadata": updated}

    def shutdown_all(self) -> None:
        with self._lock:
            items = list(self._sessions.values())
        for rec in items:
            try:
                rec["source"].stop()
            except Exception:
                pass
            try:
                rec["engine"].stop()
            except Exception:
                pass

    @staticmethod
    def _session_summary(rec: dict[str, Any]) -> dict[str, Any]:
        source = rec["source"]
        if rec["status"] in ("RUNNING", "PAUSED") and getattr(source, "completed", False):
            rec["status"] = "COMPLETED"
        return {
            "session_id": rec["session_id"],
            "mode": rec["mode"],
            "pose_source": rec["pose_source"],
            "recording_id": rec.get("recording_id"),
            "playback_rate": rec.get("playback_rate"),
            "started_at": rec["started_at"],
            "status": rec["status"],
        }
