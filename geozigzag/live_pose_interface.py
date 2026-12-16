"""Pose-source-independent causal localization interfaces for live acquisition.

Decouples incremental RGB-D perception from any specific ROS 2 localization
topic or experimental localizer (e.g. Phase 2.8 wheel+IMU integration).
No ROS publishers, motion commands, or future-sample lookahead are permitted.
"""

from __future__ import annotations

from bisect import bisect_right
from collections import defaultdict, deque
from dataclasses import dataclass
import importlib
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any, Protocol

import numpy as np
from scipy.spatial.transform import Rotation

# Mirror the documented ZED static/dynamic conflict policy in reconstruct_rgbd_bag.py.
TF_DYNAMIC_PREFERRED_EDGES = frozenset({
    ("zed_camera_center", "zed_left_camera_frame"),
    ("zed_camera_center", "zed_right_camera_frame"),
})

_DEFAULT_RING_MAXLEN = 600
_DEFAULT_JUMP_STEP_M = 0.75
_PHASE28_IMPORT_LOCK = threading.Lock()


def quat_valid_and_normalized(q: tuple[float, float, float, float]) -> tuple[float, float, float, float] | None:
    """Validate finite non-degenerate quaternion and normalize it."""
    try:
        vals = [float(v) for v in q]
    except (TypeError, ValueError):
        return None
    if len(vals) != 4 or not all(math.isfinite(v) for v in vals):
        return None
    norm = math.sqrt(sum(v * v for v in vals))
    if norm < 1e-9 or not math.isfinite(norm):
        return None
    return (vals[0] / norm, vals[1] / norm, vals[2] / norm, vals[3] / norm)


def _quat_to_yaw_rad(q: tuple[float, float, float, float]) -> float:
    qx, qy, qz, qw = q
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _matrix_to_transform_ns(mat: np.ndarray, parent_frame: str, child_frame: str, stamp_ns: int) -> SimpleNamespace:
    rot = mat[:3, :3]
    quat = Rotation.from_matrix(rot).as_quat()
    return SimpleNamespace(
        header=SimpleNamespace(
            frame_id=parent_frame,
            stamp=SimpleNamespace(
                sec=int(stamp_ns // 1_000_000_000),
                nanosec=int(stamp_ns % 1_000_000_000),
            ),
        ),
        child_frame_id=child_frame,
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=float(mat[0, 3]), y=float(mat[1, 3]), z=float(mat[2, 3])),
            rotation=SimpleNamespace(x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])),
        ),
    )


def _tf_msg_to_matrix(translation_xyz: tuple[float, float, float], quat_xyzw: tuple[float, float, float, float]) -> np.ndarray | None:
    q = quat_valid_and_normalized(quat_xyzw)
    if q is None:
        return None
    try:
        tx, ty, tz = float(translation_xyz[0]), float(translation_xyz[1]), float(translation_xyz[2])
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(tx) and math.isfinite(ty) and math.isfinite(tz)):
        return None
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_quat(list(q)).as_matrix()
    mat[:3, 3] = [tx, ty, tz]
    return mat


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


@dataclass(frozen=True)
class LivePoseSample:
    """Canonical base_link pose sample in local odom coordinates."""

    stamp_ns: int
    receive_ns: int
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    qx: float
    qy: float
    qz: float
    qw: float
    source_id: str
    quality_ok: bool = True
    uncertainty_m: float | None = None
    yaw_uncertainty_rad: float | None = None


@dataclass(frozen=True)
class PoseQualitySnapshot:
    """Thread-safe health summary for a pose provider."""

    source_id: str
    available: bool
    sample_count: int
    rate_hz: float
    last_stamp_ns: int | None
    last_receive_ns: int | None
    last_age_s: float | None
    jump_count: int
    dropped_invalid_count: int
    reason: str | None = None


class PoseProvider(Protocol):
    """Pose-source-independent interface for incremental live RGB-D projection."""

    source_id: str

    def lookup_optical_transform(
        self,
        exposure_ns: int,
        receive_cutoff_ns: int,
        optical_frame: str,
        *,
        max_age_ns: int = 150_000_000,
    ) -> tuple[Any, LivePoseSample] | tuple[None, str]: ...

    def snapshot_poses(self, limit: int = 1000) -> list[dict[str, float]]: ...

    def quality(self, now_monotonic_s: float) -> PoseQualitySnapshot: ...

    def recent_jump_count(self) -> int: ...

    def total_travel_m(self) -> float: ...


class StaticExtrinsicCache:
    """Thread-safe static URDF extrinsic graph supporting inverse/multi-hop lookups."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._static_edges: dict[tuple[str, str], np.ndarray] = {}
        self._dynamic_override_edges: dict[tuple[str, str], deque[tuple[int, int, np.ndarray]]] = defaultdict(
            lambda: deque(maxlen=128)
        )
        self._conflicts_logged: set[tuple[str, str]] = set()
        self._adj: dict[str, list[tuple[str, bool, tuple[str, str]]]] = defaultdict(list)

    def add_static_transform(
        self,
        parent_frame: str,
        child_frame: str,
        translation_xyz: tuple[float, float, float],
        quat_xyzw: tuple[float, float, float, float],
    ) -> bool:
        mat = _tf_msg_to_matrix(translation_xyz, quat_xyzw)
        if mat is None or not parent_frame or not child_frame:
            return False
        edge = (str(parent_frame), str(child_frame))
        with self._lock:
            is_new = edge not in self._static_edges
            self._static_edges[edge] = mat
            if is_new:
                self._adj[edge[0]].append((edge[1], False, edge))
                self._adj[edge[1]].append((edge[0], True, edge))
        return True

    def add_dynamic_override_edge(
        self,
        parent_frame: str,
        child_frame: str,
        stamp_ns: int,
        receive_ns: int,
        translation_xyz: tuple[float, float, float],
        quat_xyzw: tuple[float, float, float, float],
    ) -> None:
        edge = (str(parent_frame), str(child_frame))
        if edge not in TF_DYNAMIC_PREFERRED_EDGES:
            return
        mat = _tf_msg_to_matrix(translation_xyz, quat_xyzw)
        if mat is None:
            return
        with self._lock:
            self._conflicts_logged.add(edge)
            q = self._dynamic_override_edges[edge]
            if not q or q[-1][0] <= int(stamp_ns):
                q.append((int(stamp_ns), int(receive_ns), mat))

    def add_tf_message(self, tf_msg: Any, *, is_static: bool, receive_ns: int) -> None:
        for tf in getattr(tf_msg, "transforms", []):
            p_frame = str(tf.header.frame_id).lstrip("/")
            c_frame = str(tf.child_frame_id).lstrip("/")
            t = tf.transform.translation
            r = tf.transform.rotation
            stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
            if is_static:
                self.add_static_transform(p_frame, c_frame, (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
            elif (p_frame, c_frame) in TF_DYNAMIC_PREFERRED_EDGES:
                self.add_dynamic_override_edge(p_frame, c_frame, stamp_ns, receive_ns, (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def edge_count(self) -> int:
        with self._lock:
            return len(self._static_edges)

    def dynamic_conflicts(self) -> list[str]:
        with self._lock:
            return [f"{p}->{c}" for p, c in sorted(self._conflicts_logged)]

    def lookup(
        self,
        source_frame: str,
        target_frame: str,
        *,
        stamp_ns: int | None = None,
        receive_cutoff_ns: int | None = None,
        max_age_ns: int = 250_000_000,
    ) -> np.ndarray | None:
        """Resolve rigid SE(3) matrix T_source_target from static/preferred edges."""
        src = str(source_frame).lstrip("/")
        dst = str(target_frame).lstrip("/")
        if not src or not dst:
            return None
        if src == dst:
            return np.eye(4, dtype=np.float64)

        with self._lock:
            queue = deque([(src, np.eye(4, dtype=np.float64))])
            visited = {src}
            while queue:
                cur, mat_cur = queue.popleft()
                for nxt, invert, edge in self._adj.get(cur, ()):
                    if nxt in visited:
                        continue
                    edge_mat = self._edge_matrix_locked(edge, stamp_ns, receive_cutoff_ns, max_age_ns)
                    if edge_mat is None:
                        continue
                    step = _invert_se3(edge_mat) if invert else edge_mat
                    nxt_mat = mat_cur @ step
                    if nxt == dst:
                        return nxt_mat
                    visited.add(nxt)
                    queue.append((nxt, nxt_mat))
            return None

    def _edge_matrix_locked(
        self,
        edge: tuple[str, str],
        stamp_ns: int | None,
        receive_cutoff_ns: int | None,
        max_age_ns: int,
    ) -> np.ndarray | None:
        if edge in TF_DYNAMIC_PREFERRED_EDGES and stamp_ns is not None and receive_cutoff_ns is not None:
            dyn_q = self._dynamic_override_edges.get(edge)
            if dyn_q:
                for ts, rx, mat in reversed(dyn_q):
                    if rx <= receive_cutoff_ns and ts <= stamp_ns and (stamp_ns - ts) <= max_age_ns:
                        return mat
        return self._static_edges.get(edge)

    def resolve_body_datum_z(self, root_frame: str = "base_footprint", body_frame: str = "base_link") -> float:
        mat = self.lookup(root_frame, body_frame)
        if mat is not None:
            return float(mat[2, 3])
        return 0.0


class _CausalPoseBufferBase:
    """Thread-safe causal ring buffer of normalized base_link LivePoseSamples."""

    def __init__(
        self,
        source_id: str,
        extrinsics: StaticExtrinsicCache,
        *,
        maxlen: int = _DEFAULT_RING_MAXLEN,
        jump_step_m: float = _DEFAULT_JUMP_STEP_M,
        body_frame: str = "base_link",
        footprint_frame: str = "base_footprint",
    ) -> None:
        self.source_id = source_id
        self.extrinsics = extrinsics
        self.body_frame = body_frame
        self.footprint_frame = footprint_frame
        self._jump_step_m = float(jump_step_m)
        self._lock = threading.RLock()
        self._samples: deque[LivePoseSample] = deque(maxlen=maxlen)
        self._stamps: deque[int] = deque(maxlen=maxlen)
        self._trajectory_summary: deque[dict[str, float]] = deque(maxlen=1000)
        self._last_summary_sample: LivePoseSample | None = None
        self._wall_rx: deque[float] = deque(maxlen=128)
        self._jump_count = 0
        self._dropped_invalid = 0
        self._travel_m = 0.0
        self._last_pose_xy: tuple[float, float] | None = None
        self._last_stamp_ns: int | None = None
        self._last_receive_ns: int | None = None
        self._last_wall_s: float | None = None

    def record_invalid(self) -> None:
        with self._lock:
            self._dropped_invalid += 1

    def _append_sample(self, sample: LivePoseSample, wall_s: float | None = None) -> bool:
        now_s = time.monotonic() if wall_s is None else float(wall_s)
        with self._lock:
            if self._samples and sample.stamp_ns <= self._samples[-1].stamp_ns:
                self._dropped_invalid += 1
                return False
            if self._last_pose_xy is not None:
                ds = math.hypot(sample.x_m - self._last_pose_xy[0], sample.y_m - self._last_pose_xy[1])
                if ds > self._jump_step_m:
                    self._jump_count += 1
                else:
                    self._travel_m += ds
            self._last_pose_xy = (sample.x_m, sample.y_m)
            self._samples.append(sample)
            self._stamps.append(sample.stamp_ns)
            self._wall_rx.append(now_s)
            self._last_stamp_ns = sample.stamp_ns
            self._last_receive_ns = sample.receive_ns
            self._last_wall_s = now_s
            prev_sum = self._last_summary_sample
            append_summary = prev_sum is None
            if prev_sum is not None:
                dt_sum_s = (sample.stamp_ns - prev_sum.stamp_ns) / 1e9
                ds_sum = math.hypot(sample.x_m - prev_sum.x_m, sample.y_m - prev_sum.y_m)
                dyaw_sum = abs(math.remainder(sample.yaw_rad - prev_sum.yaw_rad, math.tau))
                append_summary = ds_sum >= 0.05 or dyaw_sum >= math.radians(5.0) or dt_sum_s >= 1.0
            if append_summary:
                self._trajectory_summary.append(
                    {
                        "timestamp_ns": float(sample.stamp_ns),
                        "x_m": sample.x_m,
                        "y_m": sample.y_m,
                        "z_m": sample.z_m,
                        "yaw_rad": sample.yaw_rad,
                    }
                )
                self._last_summary_sample = sample
            return True

    def latest_causal(
        self,
        exposure_ns: int,
        receive_cutoff_ns: int,
        *,
        max_age_ns: int = 150_000_000,
    ) -> LivePoseSample | None:
        with self._lock:
            if not self._samples:
                return None
            idx = bisect_right(self._stamps, exposure_ns) - 1
            while idx >= 0:
                item = self._samples[idx]
                if exposure_ns - item.stamp_ns > max_age_ns:
                    return None
                if item.receive_ns <= receive_cutoff_ns and item.quality_ok:
                    return item
                idx -= 1
            return None

    def lookup_optical_transform(
        self,
        exposure_ns: int,
        receive_cutoff_ns: int,
        optical_frame: str,
        *,
        max_age_ns: int = 150_000_000,
    ) -> tuple[Any, LivePoseSample] | tuple[None, str]:
        sample = self.latest_causal(exposure_ns, receive_cutoff_ns, max_age_ns=max_age_ns)
        if sample is None:
            return None, f"{self.source_id}:no_causal_pose_within_{int(max_age_ns // 1_000_000)}ms"
        ext = self.extrinsics.lookup(
            self.body_frame,
            optical_frame,
            stamp_ns=exposure_ns,
            receive_cutoff_ns=receive_cutoff_ns,
            max_age_ns=max(max_age_ns, 250_000_000),
        )
        if ext is None:
            return None, f"{self.source_id}:missing_extrinsic_{self.body_frame}_to_{optical_frame}"

        t_odom_base = np.eye(4, dtype=np.float64)
        t_odom_base[:3, :3] = Rotation.from_quat([sample.qx, sample.qy, sample.qz, sample.qw]).as_matrix()
        t_odom_base[:3, 3] = [sample.x_m, sample.y_m, sample.z_m]
        t_odom_opt = t_odom_base @ ext
        tf_ns = _matrix_to_transform_ns(t_odom_opt, "odom", optical_frame.lstrip("/"), sample.stamp_ns)
        return tf_ns, sample

    def snapshot_poses(self, limit: int = 1000) -> list[dict[str, float]]:
        with self._lock:
            items = list(self._trajectory_summary)
        if limit > 0 and len(items) > limit:
            stride = max(1, len(items) // limit)
            sampled = items[::stride]
            if sampled[-1] is not items[-1]:
                sampled.append(items[-1])
            return sampled
        return items

    def recent_jump_count(self) -> int:
        with self._lock:
            return self._jump_count

    def total_travel_m(self) -> float:
        with self._lock:
            return self._travel_m

    def quality(self, now_monotonic_s: float) -> PoseQualitySnapshot:
        with self._lock:
            cnt = len(self._samples)
            last_age = (now_monotonic_s - self._last_wall_s) if self._last_wall_s is not None else None
            recent = [t for t in self._wall_rx if now_monotonic_s - t <= 3.0]
            rate = float(len(recent) / 3.0) if len(recent) >= 2 else 0.0
            avail = cnt > 0 and (last_age is None or last_age <= 2.0)
            reason = None if cnt > 0 else "waiting_for_pose"
            if last_age is not None and last_age > 4.0:
                reason = f"pose_stream_lost_{last_age:.1f}s"
            elif last_age is not None and last_age > 1.5:
                reason = f"pose_stream_stale_{last_age:.1f}s"
            return PoseQualitySnapshot(
                source_id=self.source_id,
                available=avail,
                sample_count=cnt,
                rate_hz=rate,
                last_stamp_ns=self._last_stamp_ns,
                last_receive_ns=self._last_receive_ns,
                last_age_s=last_age,
                jump_count=self._jump_count,
                dropped_invalid_count=self._dropped_invalid,
                reason=reason,
            )


class TfPoseProvider(_CausalPoseBufferBase):
    """Causal /tf dynamic provider normalized to base_link via StaticExtrinsicCache."""

    def __init__(
        self,
        extrinsics: StaticExtrinsicCache,
        *,
        source_id: str = "tf_odom_base",
        parent_frame: str = "odom",
        body_frame: str = "base_link",
        footprint_frame: str = "base_footprint",
        maxlen: int = _DEFAULT_RING_MAXLEN,
    ) -> None:
        super().__init__(source_id, extrinsics, maxlen=maxlen, body_frame=body_frame, footprint_frame=footprint_frame)
        self.parent_frame = parent_frame

    def push_tf_message(self, tf_msg: Any, receive_ns: int, wall_s: float | None = None) -> int:
        accepted = 0
        for tf in getattr(tf_msg, "transforms", []):
            p_frame = str(tf.header.frame_id).lstrip("/")
            c_frame = str(tf.child_frame_id).lstrip("/")
            if p_frame != self.parent_frame or c_frame not in (self.body_frame, self.footprint_frame):
                continue
            tr = tf.transform.translation
            rot = tf.transform.rotation
            mat = _tf_msg_to_matrix((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))
            if mat is None:
                self.record_invalid()
                continue
            if c_frame != self.body_frame:
                ext = self.extrinsics.lookup(c_frame, self.body_frame)
                if ext is None:
                    self.record_invalid()
                    continue
                mat = mat @ ext
            q_xyzw = tuple(float(v) for v in Rotation.from_matrix(mat[:3, :3]).as_quat())
            q_normed = quat_valid_and_normalized(q_xyzw)
            if q_normed is None:
                self.record_invalid()
                continue
            stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
            sample = LivePoseSample(
                stamp_ns=stamp_ns,
                receive_ns=int(receive_ns),
                x_m=float(mat[0, 3]),
                y_m=float(mat[1, 3]),
                z_m=float(mat[2, 3]),
                yaw_rad=_quat_to_yaw_rad(q_normed),
                qx=q_normed[0],
                qy=q_normed[1],
                qz=q_normed[2],
                qw=q_normed[3],
                source_id=self.source_id,
            )
            if self._append_sample(sample, wall_s=wall_s):
                accepted += 1
        return accepted


class OdomTopicPoseProvider(_CausalPoseBufferBase):
    """Causal nav_msgs/Odometry provider normalized to base_link."""

    def __init__(
        self,
        source_id: str,
        extrinsics: StaticExtrinsicCache,
        *,
        body_frame: str = "base_link",
        footprint_frame: str = "base_footprint",
        maxlen: int = _DEFAULT_RING_MAXLEN,
    ) -> None:
        super().__init__(source_id, extrinsics, maxlen=maxlen, body_frame=body_frame, footprint_frame=footprint_frame)
        self._z_datum_offset: float | None = None

    def push_odometry(self, msg: Any, receive_ns: int, wall_s: float | None = None) -> bool:
        p = msg.pose.pose.position
        r = msg.pose.pose.orientation
        mat = _tf_msg_to_matrix((p.x, p.y, p.z), (r.x, r.y, r.z, r.w))
        if mat is None:
            self.record_invalid()
            return False
        c_frame = str(getattr(msg, "child_frame_id", "") or "").lstrip("/")
        if c_frame and c_frame != self.body_frame:
            ext = self.extrinsics.lookup(c_frame, self.body_frame)
            if ext is None:
                # Try inverse static lookup (e.g., T_base_zedCameraCenter -> T_zedCameraCenter_base)
                inv_ext = self.extrinsics.lookup(self.body_frame, c_frame)
                if inv_ext is None:
                    self.record_invalid()
                    return False
                ext = _invert_se3(inv_ext)
            mat = mat @ ext
        q_xyzw = tuple(float(v) for v in Rotation.from_matrix(mat[:3, :3]).as_quat())
        q_normed = quat_valid_and_normalized(q_xyzw)
        if q_normed is None:
            self.record_invalid()
            return False
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        raw_cov = getattr(msg.pose, "covariance", None)
        cov = [] if raw_cov is None else [float(v) for v in raw_cov]
        unc_m = None
        if len(cov) >= 8 and math.isfinite(cov[0]) and math.isfinite(cov[7]):
            if cov[0] >= 0.0 and cov[7] >= 0.0:
                unc_m = math.sqrt(max(cov[0], cov[7]))
        z_val = float(mat[2, 3])
        if self._z_datum_offset is None:
            z_target = self.extrinsics.resolve_body_datum_z(self.footprint_frame, self.body_frame)
            self._z_datum_offset = (z_val - z_target) if abs(z_val - z_target) > 0.25 else 0.0
        z_val -= self._z_datum_offset

        sample = LivePoseSample(
            stamp_ns=stamp_ns,
            receive_ns=int(receive_ns),
            x_m=float(mat[0, 3]),
            y_m=float(mat[1, 3]),
            z_m=z_val,
            yaw_rad=_quat_to_yaw_rad(q_normed),
            qx=q_normed[0],
            qy=q_normed[1],
            qz=q_normed[2],
            qw=q_normed[3],
            source_id=self.source_id,
            uncertainty_m=unc_m,
        )
        return self._append_sample(sample, wall_s=wall_s)


class PlanarPoseStreamProvider(_CausalPoseBufferBase):
    """Pose-source-independent adapter for causal planar (x, y, yaw) estimators."""

    def __init__(
        self,
        source_id: str,
        extrinsics: StaticExtrinsicCache,
        *,
        body_frame: str = "base_link",
        footprint_frame: str = "base_footprint",
        maxlen: int = _DEFAULT_RING_MAXLEN,
    ) -> None:
        super().__init__(source_id, extrinsics, maxlen=maxlen, body_frame=body_frame, footprint_frame=footprint_frame)

    def push_planar_pose(
        self,
        stamp_ns: int,
        receive_ns: int,
        x_m: float,
        y_m: float,
        yaw_rad: float,
        *,
        wall_s: float | None = None,
        uncertainty_m: float | None = None,
    ) -> bool:
        if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(yaw_rad)):
            self.record_invalid()
            return False
        z_datum = self.extrinsics.resolve_body_datum_z(self.footprint_frame, self.body_frame)
        quat = Rotation.from_euler("z", float(yaw_rad)).as_quat()
        q_normed = quat_valid_and_normalized((float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])))
        if q_normed is None:
            self.record_invalid()
            return False
        sample = LivePoseSample(
            stamp_ns=int(stamp_ns),
            receive_ns=int(receive_ns),
            x_m=float(x_m),
            y_m=float(y_m),
            z_m=float(z_datum),
            yaw_rad=float(yaw_rad),
            qx=q_normed[0],
            qy=q_normed[1],
            qz=q_normed[2],
            qw=q_normed[3],
            source_id=self.source_id,
            uncertainty_m=uncertainty_m,
        )
        return self._append_sample(sample, wall_s=wall_s)


class Phase28WheelImuBridge:
    """Optional read-only bridge feeding Astra's Phase 2.8 localizer into PlanarPoseStreamProvider.

    Strictly read-only with respect to experiments/phase28/*; handles environments
    where experiments/ is omitted gracefully.
    """

    def __init__(
        self,
        extrinsics: StaticExtrinsicCache,
        *,
        mode: str = "wheel_imu",
        body_frame: str = "base_link",
        footprint_frame: str = "base_footprint",
        imu_frame: str = "imu_link",
    ) -> None:
        if mode not in ("wheel_imu", "ekf_heading"):
            raise ValueError(f"Unsupported Phase 2.8 bridge mode: {mode}")
        self.mode = mode
        self.body_frame = body_frame
        self.imu_frame = imu_frame
        self.extrinsics = extrinsics
        self.provider = PlanarPoseStreamProvider(
            f"phase28_{mode}",
            extrinsics,
            body_frame=body_frame,
            footprint_frame=footprint_frame,
        )
        self._imu_ring: deque[tuple[int, int, np.ndarray, tuple[float, float, float]]] = deque(maxlen=600)
        self._imu_stamps: deque[int] = deque(maxlen=600)
        self._last_wheel_stamp_ns: int | None = None
        self._last_imu_stamp_ns: int | None = None
        self._yaw_offset: float | None = None
        self._x = 0.0
        self._y = 0.0
        self._prev_yaw = 0.0
        self._ekf: Any | None = None
        self._broken = False
        self._lock = threading.RLock()
        self._mod = self._try_load_phase28()
        self.available = self._mod is not None
        self.unavailable_reason: str | None = None if self.available else "experiments.phase28.localize unavailable"

    @staticmethod
    def _try_load_phase28() -> Any | None:
        import os

        repo_root = Path(__file__).resolve().parents[1]
        with _PHASE28_IMPORT_LOCK:
            prev_cwd = Path.cwd()
            try:
                # experiments/phase23_minimum_acquisition/run.py reads a relative config path at import time.
                if (repo_root / "experiments" / "phase28" / "localize.py").is_file():
                    os.chdir(repo_root)
                    return importlib.import_module("experiments.phase28.localize")
                return None
            except Exception:
                return None
            finally:
                try:
                    os.chdir(prev_cwd)
                except OSError:
                    pass

    def push_imu(self, imu_msg: Any, receive_ns: int) -> None:
        cov0 = float(imu_msg.orientation_covariance[0]) if len(getattr(imu_msg, "orientation_covariance", [])) > 0 else 0.0
        if cov0 == -1.0:
            return
        q = quat_valid_and_normalized(
            (imu_msg.orientation.x, imu_msg.orientation.y, imu_msg.orientation.z, imu_msg.orientation.w)
        )
        if q is None:
            return
        gyro = imu_msg.angular_velocity
        if not (math.isfinite(gyro.x) and math.isfinite(gyro.y) and math.isfinite(gyro.z)):
            return
        stamp_ns = int(imu_msg.header.stamp.sec) * 1_000_000_000 + int(imu_msg.header.stamp.nanosec)
        rot = Rotation.from_quat(list(q)).as_matrix()
        with self._lock:
            if self._imu_stamps and stamp_ns <= self._imu_stamps[-1]:
                return
            self._imu_ring.append((stamp_ns, int(receive_ns), rot, (float(gyro.x), float(gyro.y), float(gyro.z))))
            self._imu_stamps.append(stamp_ns)

    def push_wheel_odom(self, msg: Any, receive_ns: int, wall_s: float | None = None) -> bool:
        with self._lock:
            if self._mod is None or self._broken:
                self.provider.record_invalid()
                return False
            t_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if self._last_wheel_stamp_ns is not None and t_ns <= self._last_wheel_stamp_ns:
                self.provider.record_invalid()
                return False
            cfg = self._mod.CONFIG
            max_imu_age_ns = int(float(cfg["maximum_imu_age_s"]) * 1_000_000_000)
            max_gap_ns = int(float(cfg["maximum_update_gap_s"]) * 1_000_000_000)

            idx = bisect_right(self._imu_stamps, t_ns) - 1
            imu_item = None
            while idx >= 0:
                cand = self._imu_ring[idx]
                if cand[1] <= int(receive_ns):
                    imu_item = cand
                    break
                idx -= 1
            age_ns = (t_ns - imu_item[0]) if imu_item is not None else math.inf
            if age_ns > max_imu_age_ns:
                if self._last_wheel_stamp_ns is not None and (t_ns - self._last_wheel_stamp_ns) > max_gap_ns:
                    self._broken = True
                    self.unavailable_reason = "phase28_unbridgeable_pose_gap"
                self.provider.record_invalid()
                return False
            if self._last_wheel_stamp_ns is not None and (t_ns - self._last_wheel_stamp_ns) > max_gap_ns:
                self._broken = True
                self.unavailable_reason = "phase28_unbridgeable_pose_gap"
                self.provider.record_invalid()
                return False

            mount_mat = self.extrinsics.lookup(self.body_frame, self.imu_frame)
            if mount_mat is None:
                mount_rot = np.eye(3, dtype=np.float64)
            else:
                mount_rot = mount_mat[:3, :3]

            _, _, raw_rot, gyro = imu_item
            yaw = self._mod.heading(raw_rot @ mount_rot.T)
            rate = float((mount_rot @ np.array(gyro, dtype=np.float64))[2])
            speed = float(msg.twist.twist.linear.x)
            if not (math.isfinite(yaw) and math.isfinite(rate) and math.isfinite(speed)):
                self.provider.record_invalid()
                return False

            if self._yaw_offset is None:
                p = msg.pose.pose.position
                q = quat_valid_and_normalized(
                    (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
                )
                if q is None or not (math.isfinite(float(p.x)) and math.isfinite(float(p.y))):
                    self.provider.record_invalid()
                    return False
                init_yaw = _quat_to_yaw_rad(q)
                self._yaw_offset = self._mod.wrap(init_yaw - yaw)
                self._x = float(p.x)
                self._y = float(p.y)
                self._prev_yaw = init_yaw
                if self.mode == "ekf_heading":
                    self._ekf = self._mod.PlanarEKF(self._x, self._y, init_yaw)

            angle = self._mod.wrap(yaw + self._yaw_offset)
            dt = 0.0 if self._last_wheel_stamp_ns is None else (t_ns - self._last_wheel_stamp_ns) / 1e9
            mid = self._prev_yaw + self._mod.wrap(angle - self._prev_yaw) / 2.0
            self._x += speed * dt * math.cos(mid)
            self._y += speed * dt * math.sin(mid)
            self._prev_yaw = angle

            out_x, out_y, out_yaw = self._x, self._y, angle
            if self.mode == "ekf_heading" and self._ekf is not None:
                self._ekf.predict(dt)
                self._ekf.observe(3, speed, float(cfg["forward_speed_variance"]))
                if imu_item[0] != self._last_imu_stamp_ns:
                    self._ekf.observe(4, rate, float(cfg["yaw_rate_variance"]))
                    self._ekf.observe(2, angle, float(cfg["relative_heading_variance"]))
                out_x, out_y, out_yaw = float(self._ekf.x[0]), float(self._ekf.x[1]), float(self._ekf.x[2])

            self._last_wheel_stamp_ns = t_ns
            self._last_imu_stamp_ns = imu_item[0]
            return self.provider.push_planar_pose(
                t_ns,
                receive_ns,
                out_x,
                out_y,
                out_yaw,
                wall_s=wall_s,
            )
