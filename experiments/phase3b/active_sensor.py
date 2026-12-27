"""Passive, blind RGB-D observations for Phase 3B active exploration.

Only simulated ROS topics and TF are consumed. This module has no command
publisher and does not import, read, or infer ground truth. Call ``Sensor``
after ``rclpy.init`` and while the simulator is active; ``observe`` waits for
a new stationary, synchronized RGB-D observation and writes one NPZ archive.
"""

from __future__ import annotations

from bisect import bisect_right
from collections import deque
import math
import os
from pathlib import Path
import time
from typing import Any

import numpy as np
from pyproj import Geod
import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix
from tf2_ros import Buffer, TransformException, TransformListener

from geozigzag.geometry import xy_to_ll
from geozigzag.motion_health import valid_fix


DEFAULT_ROBOT_NS = "/wildboar_sim"
RGB_TOPIC = "/wildboar_sim/camera/rgb/image_rect_color"
DEPTH_TOPIC = "/wildboar_sim/camera/depth/depth_registered"
RGB_INFO_TOPIC = "/wildboar_sim/camera/rgb/camera_info"
DEPTH_INFO_TOPIC = "/wildboar_sim/camera/depth/camera_info"
ODOM_TOPIC = "/wildboar_sim/odom"
IMU_TOPIC = "/wildboar_sim/imu/data"
GNSS_TOPIC = "/wildboar_sim/gnss/fix"
BASE_FRAME = "base_link"


def resolve_robot_topics(robot_ns: str | None = None) -> dict[str, str]:
    ns = (robot_ns if robot_ns is not None else os.environ.get("GZZ_ROBOT_NS", DEFAULT_ROBOT_NS)).rstrip("/")
    return {
        "rgb": os.environ.get("GZZ_RGB_TOPIC", f"{ns}/camera/rgb/image_rect_color"),
        "depth": os.environ.get("GZZ_DEPTH_TOPIC", f"{ns}/camera/depth/depth_registered"),
        "rgb_info": os.environ.get("GZZ_RGB_INFO_TOPIC", f"{ns}/camera/rgb/camera_info"),
        "depth_info": os.environ.get("GZZ_DEPTH_INFO_TOPIC", f"{ns}/camera/depth/camera_info"),
        "odom": os.environ.get("GZZ_ODOM_TOPIC", f"{ns}/odom"),
        "imu": os.environ.get("GZZ_IMU_TOPIC", f"{ns}/imu/data"),
        "gnss": os.environ.get("GZZ_GNSS_TOPIC", f"{ns}/gnss/fix"),
        "cmd_vel": os.environ.get("GZZ_CMD_VEL_TOPIC", f"{ns}/cmd_vel"),
    }


def _env_use_sim_time() -> bool:
    raw = os.environ.get("GZZ_USE_SIM_TIME", "1").strip().lower()
    return raw not in {"0", "false", "no"}
GEOD = Geod(ellps="WGS84")
MAX_SYNC_NS = 40_000_000
MAX_POSE_AGE_NS = 200_000_000
MAX_SENSOR_AGE_NS = 500_000_000
MAX_GNSS_IMU_SKEW_NS = 250_000_000
MAX_ANCHOR_SOURCE_AGE_NS = 500_000_000
MAX_ANCHOR_WALL_AGE_S = 1.0
MAX_WALL_WAIT_S = 15.0
MAX_STATIONARY_SPEED_MPS = 0.03
MAX_STATIONARY_YAW_RATE_RADPS = 0.05
DEPTH_MIN_M = 0.05
DEPTH_MAX_M = 15.0
STRIDE = 1 if (os.environ.get("GZZ_USE_SIM_TIME") == "1"
               and os.environ.get("ROS_DOMAIN_ID") == "221"
               and os.environ.get("GZZ_DENSE_DEPTH") == "1") else 3
# GeoZigZag's stock Wildboar grounded base_link is 0.20755 m above flat soil.
BASE_LINK_GROUND_HEIGHT_M = 0.20755


def _stamp_ns(message: Any) -> int:
    stamp = message.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def geographic_inputs_ready(gnss, imu, ros_now_ns: int, wall_now_s: float) -> tuple[bool, str]:
    """Check recent fix/IMU samples can establish an ENU anchor without fallback."""
    if ros_now_ns <= 0:
        return False, "waiting_for_ros_clock"
    valid_fixes = [sample for sample in gnss if valid_fix(sample[2])]
    if len(valid_fixes) < 2:
        return False, "waiting_for_two_valid_gnss_fixes"
    latest = valid_fixes[-1]
    fix_ns, fix_wall, fix = latest
    imu_ns, imu_wall, imu_msg = imu[-1] if imu else (0, 0.0, None)
    if not fix.header.frame_id:
        return False, "gnss_frame_id_missing"
    if not imu_msg or not imu_msg.header.frame_id:
        return False, "imu_frame_id_missing"
    if fix_ns <= 0 or imu_ns <= 0:
        return False, "waiting_for_nonzero_sensor_stamps"
    for label, stamp_ns, wall_s in (("gnss", fix_ns, fix_wall), ("imu", imu_ns, imu_wall)):
        ros_age = ros_now_ns - stamp_ns
        wall_age = wall_now_s - wall_s
        if ros_age < -100_000_000 or ros_age > MAX_ANCHOR_SOURCE_AGE_NS:
            return False, f"{label}_stamp_not_recent"
        if wall_age < 0 or wall_age > MAX_ANCHOR_WALL_AGE_S:
            return False, f"{label}_receive_not_recent"
    if abs(fix_ns - imu_ns) > MAX_GNSS_IMU_SKEW_NS:
        return False, "gnss_imu_timestamp_skew"
    matching = [sample for sample in valid_fixes if sample[2].header.frame_id == fix.header.frame_id
                and 0 <= fix_ns - sample[0] <= MAX_ANCHOR_SOURCE_AGE_NS
                and 0 <= wall_now_s - sample[1] <= MAX_ANCHOR_WALL_AGE_S]
    if len({sample[0] for sample in matching}) < 2:
        return False, "waiting_for_coherent_gnss_samples"
    try:
        orientation = np.asarray((imu_msg.orientation.x, imu_msg.orientation.y,
                                  imu_msg.orientation.z, imu_msg.orientation.w), dtype=float)
        norm = float(np.linalg.norm(orientation))
    except (AttributeError, TypeError, ValueError):
        return False, "invalid_imu_orientation"
    if not math.isfinite(norm) or norm < 1e-12:
        return False, "invalid_imu_orientation"
    return True, "geographic_reference_ready"


def _wrap(angle: float) -> float:
    return math.remainder(angle, math.tau)


def _quat_matrix(q: Quaternion) -> np.ndarray:
    values = np.asarray((q.x, q.y, q.z, q.w), dtype=np.float64)
    norm = float(np.linalg.norm(values))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid or zero quaternion")
    x, y, z, w = values / norm
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def _yaw(rotation: np.ndarray) -> float:
    return math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))


def _level_rotation(world_from_base: np.ndarray) -> np.ndarray:
    """Remove yaw from world<-base rotation to keep roll/pitch gravity leveling in heading frame."""
    yaw = _yaw(world_from_base)
    c, s = math.cos(-yaw), math.sin(-yaw)
    rz_neg = np.asarray([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz_neg @ world_from_base


def _signed_odom_delta(
    prev_xy_yaw: tuple[float, float, float] | None,
    curr_xy_yaw: tuple[float, float, float],
    dt_s: float,
) -> float:
    """Signed longitudinal displacement from consecutive odom poses (avoids unsigned diff_drive twist)."""
    if prev_xy_yaw is None or not (0.0 < dt_s <= 0.25):
        return 0.0
    dx = curr_xy_yaw[0] - prev_xy_yaw[0]
    dy = curr_xy_yaw[1] - prev_xy_yaw[1]
    dyaw = _wrap(curr_xy_yaw[2] - prev_xy_yaw[2])
    yaw_mid = prev_xy_yaw[2] + 0.5 * dyaw
    return dx * math.cos(yaw_mid) + dy * math.sin(yaw_mid)


def _camera_matrix(info: CameraInfo) -> tuple[float, float, float, float]:
    fx, fy, cx, cy = map(float, (info.k[0], info.k[4], info.k[2], info.k[5]))
    if not all(math.isfinite(x) for x in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0:
        raise ValueError("CameraInfo contains invalid pinhole intrinsics")
    return fx, fy, cx, cy


def _decode_rgb(message: Image) -> np.ndarray:
    if message.encoding not in {"rgb8", "bgr8"}:
        raise ValueError(f"unsupported RGB encoding: {message.encoding}")
    width, height = int(message.width), int(message.height)
    if width <= 0 or height <= 0 or message.step < width * 3:
        raise ValueError("invalid RGB image dimensions or row stride")
    dtype = np.uint8
    rows = np.frombuffer(message.data, dtype=dtype)
    rows = np.ndarray((height, message.step), dtype=dtype, buffer=rows)
    rgb = rows[:, :width * 3].reshape(height, width, 3)
    if message.encoding == "bgr8":
        rgb = rgb[..., ::-1]
    return np.ascontiguousarray(rgb[::STRIDE, ::STRIDE])


def _decode_depth(message: Image) -> np.ndarray:
    width, height, step = int(message.width), int(message.height), int(message.step)
    if width <= 0 or height <= 0:
        raise ValueError("invalid depth image dimensions")
    encoding = message.encoding.upper()
    if encoding in {"32FC1", "TYPE_32FC1"}:
        item_size = 4
        dtype = np.dtype(">f4" if message.is_bigendian else "<f4")
        scale = 1.0
    elif encoding in {"16UC1", "MONO16"}:
        item_size = 2
        dtype = np.dtype(">u2" if message.is_bigendian else "<u2")
        scale = 0.001
    else:
        raise ValueError(f"unsupported registered-depth encoding: {message.encoding}")
    if step < width * item_size or len(message.data) < height * step:
        raise ValueError("invalid depth image row stride or truncated buffer")
    buffer = np.frombuffer(message.data, dtype=np.uint8)
    matrix = np.ndarray((height, width), dtype=dtype, buffer=buffer, strides=(step, item_size))
    return np.asarray(matrix[::STRIDE, ::STRIDE], dtype=np.float32) * scale


def _unproject(depth_m: np.ndarray, k: tuple[float, float, float, float],
               min_m: float = DEPTH_MIN_M, max_m: float = DEPTH_MAX_M) -> tuple[np.ndarray, np.ndarray]:
    """Unproject a strided depth image to optical-frame xyz and retain valid near-ground returns."""
    fx, fy, cx, cy = k
    rows, cols = np.indices(depth_m.shape, dtype=np.float64)
    u = cols * STRIDE
    v = rows * STRIDE
    valid = np.isfinite(depth_m) & (depth_m >= min_m) & (depth_m <= max_m)
    z = depth_m[valid].astype(np.float64)
    x = (u[valid] - cx) * z / fx
    y = (v[valid] - cy) * z / fy
    return np.column_stack((x, y, z)), valid


def _tf_transform_points(points: np.ndarray, translation: tuple[float, float, float],
                         rotation: np.ndarray) -> np.ndarray:
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    return points @ rotation.T + np.asarray(translation, dtype=np.float64)


class Sensor(Node):
    """Passive simulated RGB-D and causal planar-pose sensor.

    The caller must initialize rclpy before construction and should continue
    spinning the node between calls. ``observe`` also spins while waiting.
    ``observe(index)`` returns one archive-backed view or raises on timeout,
    stale data, inconsistent frames, or missing exact TF.
    """

    def __init__(
        self,
        output_dir: str | Path,
        *,
        robot_ns: str | None = None,
        use_sim_time: bool | None = None,
    ) -> None:
        self._use_sim_time = _env_use_sim_time() if use_sim_time is None else bool(use_sim_time)
        self._topics = resolve_robot_topics(robot_ns)
        super().__init__(
            "phase3b_active_sensor",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, self._use_sim_time)],
        )
        self.output_dir = Path(output_dir).resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._rgb: deque[tuple[int, float, Image]] = deque(maxlen=12)
        self._depth: deque[tuple[int, float, Image]] = deque(maxlen=12)
        self._rgb_info: deque[tuple[int, float, CameraInfo]] = deque(maxlen=12)
        self._depth_info: deque[tuple[int, float, CameraInfo]] = deque(maxlen=12)
        self._odom: deque[tuple[int, float, Odometry]] = deque(maxlen=512)
        self._imu: deque[tuple[int, float, Imu]] = deque(maxlen=512)
        self._gnss: deque[tuple[int, float, NavSatFix]] = deque(maxlen=256)
        self._pose_history: deque[tuple[int, float, float, float]] = deque(maxlen=50000)
        self._prev_odom_state: tuple[int, float, float, float] | None = None
        self._odom_imu_offset: float | None = None
        self._int_x = 0.0
        self._int_y = 0.0
        self._int_yaw = 0.0
        self._last_observation_ns = -1
        self._origin_pose: tuple[float, float, float] | None = None
        self._pose_mode: str | None = None
        self._gnss_origin_ll: tuple[float, float] | None = None
        self._gnss_lever: np.ndarray | None = None
        self._imu_mount: np.ndarray | None = None
        self._gnss_frame_id: str | None = None
        self._imu_frame_id: str | None = None
        self.geographic_anchor: dict[str, Any] | None = None
        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        for message_type, topic, callback in (
            (Image, self._topics["rgb"], self._on_rgb),
            (Image, self._topics["depth"], self._on_depth),
            (CameraInfo, self._topics["rgb_info"], self._on_rgb_info),
            (CameraInfo, self._topics["depth_info"], self._on_depth_info),
            (Odometry, self._topics["odom"], self._on_odom),
            (Imu, self._topics["imu"], self._on_imu),
            (NavSatFix, self._topics["gnss"], self._on_gnss),
        ):
            self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)

    @staticmethod
    def _append(store: deque, message: Any) -> None:
        store.append((_stamp_ns(message), time.monotonic(), message))

    def _on_rgb(self, message: Image) -> None:
        self._append(self._rgb, message)

    def _on_depth(self, message: Image) -> None:
        self._append(self._depth, message)

    def _on_rgb_info(self, message: CameraInfo) -> None:
        self._append(self._rgb_info, message)

    def _on_depth_info(self, message: CameraInfo) -> None:
        self._append(self._depth_info, message)

    def _on_odom(self, message: Odometry) -> None:
        if message.header.frame_id != "odom" or message.child_frame_id != BASE_FRAME:
            return
        self._append(self._odom, message)
        stamp_ns = _stamp_ns(message)
        p = message.pose.pose.position
        try:
            odom_yaw = _yaw(_quat_matrix(message.pose.pose.orientation))
        except ValueError:
            return
        curr = (float(p.x), float(p.y), odom_yaw)
        imu_item = self._nearest_before(self._imu, stamp_ns)
        if self._imu_mount is None and imu_item is not None:
            try:
                self._ensure_imu_mount(imu_item[2].header.frame_id)
            except (TransformException, ValueError):
                pass
        if imu_item is not None and self._imu_mount is not None and stamp_ns - imu_item[0] <= MAX_POSE_AGE_NS:
            if imu_item[2].header.frame_id != self._imu_frame_id:
                return
            try:
                imu_yaw = self._imu_base_yaw(imu_item[2])
            except ValueError:
                return
            if self._odom_imu_offset is None:
                self._odom_imu_offset = _wrap(odom_yaw - imu_yaw)
                self._int_x, self._int_y, self._int_yaw = curr[0], curr[1], odom_yaw
            else:
                new_yaw = _wrap(imu_yaw + self._odom_imu_offset)
                if self._prev_odom_state is not None and stamp_ns > self._prev_odom_state[0]:
                    dt_s = (stamp_ns - self._prev_odom_state[0]) / 1e9
                    ds = _signed_odom_delta(self._prev_odom_state[1:], curr, dt_s)
                    mid_yaw = self._int_yaw + 0.5 * _wrap(new_yaw - self._int_yaw)
                    self._int_x += ds * math.cos(mid_yaw)
                    self._int_y += ds * math.sin(mid_yaw)
                self._int_yaw = new_yaw
            self._pose_history.append((stamp_ns, self._int_x, self._int_y, self._int_yaw))
        self._prev_odom_state = (stamp_ns, *curr)

    def _on_imu(self, message: Imu) -> None:
        self._append(self._imu, message)

    def _on_gnss(self, message: NavSatFix) -> None:
        if valid_fix(message):
            self._append(self._gnss, message)
        else:
            self._gnss.clear()

    def wait_for_geographic_anchor(
        self, *, timeout_s: float, is_cancelled=None, on_wait=None,
    ) -> bool:
        """Wait for fresh, frame-coherent GNSS/IMU and an exact antenna/base TF."""
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("anchor timeout must be a positive finite duration")
        deadline = time.monotonic() + timeout_s
        next_report = 0.0
        reason = "waiting_for_gnss_imu"
        while time.monotonic() < deadline:
            if is_cancelled is not None and is_cancelled():
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
            now_wall = time.monotonic()
            ready, reason = geographic_inputs_ready(
                self._gnss, self._imu, self.get_clock().now().nanoseconds, now_wall
            )
            if ready:
                fix_ns, _, fix = self._gnss[-1]
                imu_item = self._nearest_before(self._imu, max(fix_ns, self._imu[-1][0]))
                if imu_item is not None:
                    try:
                        self._ensure_imu_mount(imu_item[2].header.frame_id)
                        pose = self._gnss_imu_global_pose(fix_ns, imu_item[2])
                    except (TransformException, ValueError) as exc:
                        reason = f"waiting_for_geographic_tf: {exc}"
                    else:
                        if pose is not None and all(math.isfinite(float(v)) for v in pose):
                            self._origin_pose = pose
                            self._pose_mode = "gnss_imu"
                            anchor_lat, anchor_lon = xy_to_ll(
                                float(pose[0]), float(pose[1]),
                                float(self._gnss_origin_ll[0]), float(self._gnss_origin_ll[1]),
                            )
                            self.geographic_anchor = {
                                "datum": "WGS84", "frame": "ENU",
                                "origin_wgs84": [float(anchor_lat), float(anchor_lon)],
                                "origin_yaw_enu_rad": float(pose[2]),
                                "pose_source": "gnss_imu",
                                "gnss_topic": self._topics["gnss"],
                                "imu_topic": self._topics["imu"],
                            }
                            return True
                        reason = "waiting_for_aligned_gnss_imu_pose"
            if on_wait is not None and now_wall >= next_report:
                on_wait(reason, max(0.0, deadline - now_wall))
                next_report = now_wall + 0.5
        return False

    @staticmethod
    def _nearest_before(items: deque, stamp_ns: int) -> tuple[int, float, Any] | None:
        candidates = [item for item in items if item[0] <= stamp_ns]
        return candidates[-1] if candidates else None

    def _select_bundle(self) -> tuple[Any, Any, Any, Any, Any, Any] | None:
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= 0:
            return None
        for rgb_ns, rgb_wall, rgb in reversed(self._rgb):
            if rgb_ns <= self._last_observation_ns or now_ns - rgb_ns > MAX_SENSOR_AGE_NS:
                continue
            depth_candidates = [item for item in self._depth
                                if item[0] > self._last_observation_ns
                                and abs(item[0] - rgb_ns) <= MAX_SYNC_NS
                                and 0 <= now_ns - item[0] <= MAX_SENSOR_AGE_NS]
            if not depth_candidates:
                continue
            depth_ns, depth_wall, depth = min(depth_candidates, key=lambda x: abs(x[0] - rgb_ns))
            target_ns = max(rgb_ns, depth_ns)
            rgb_info = self._nearest_before(self._rgb_info, target_ns)
            depth_info = self._nearest_before(self._depth_info, target_ns)
            odom = self._nearest_before(self._odom, target_ns)
            if not (rgb_info and depth_info and odom):
                continue
            imu = self._nearest_before(self._imu, odom[0])
            if not imu or target_ns - odom[0] > MAX_POSE_AGE_NS or odom[0] - imu[0] > MAX_POSE_AGE_NS:
                continue
            if any(time.monotonic() - item[1] > 2.5 for item in (rgb_info, depth_info, odom, imu)):
                continue
            odom_msg = odom[2]
            twist = odom_msg.twist.twist
            if math.hypot(twist.linear.x, twist.linear.y) > MAX_STATIONARY_SPEED_MPS:
                continue
            if abs(twist.angular.z) > MAX_STATIONARY_YAW_RATE_RADPS:
                continue
            return rgb, depth, rgb_info[2], depth_info[2], odom, imu
        return None

    def _ensure_imu_mount(self, imu_frame: str) -> None:
        if not imu_frame or (self._imu_frame_id is not None and imu_frame != self._imu_frame_id):
            raise ValueError("IMU frame missing or changed")
        if self._imu_mount is not None:
            return
        transform = self._tf_buffer.lookup_transform(BASE_FRAME, imu_frame, Time(), timeout=Duration(seconds=0.5))
        self._imu_mount = _quat_matrix(transform.transform.rotation)
        self._imu_frame_id = imu_frame

    def _imu_base_yaw(self, imu: Imu) -> float:
        if self._imu_mount is None:
            raise RuntimeError("IMU mount transform is not initialized")
        # orientation is world<-imu; static TF is base<-imu. Convert to
        # world<-base exactly as the Phase 2.8 causal estimator does.
        return _yaw(_quat_matrix(imu.orientation) @ self._imu_mount.T)

    def _gnss_imu_global_pose(self, target_ns: int, imu_msg: Imu) -> tuple[float, float, float] | None:
        """Stationary GNSS+IMU base_link pose in local ENU (eliminates skid-steer turn creep)."""
        if self._imu_mount is None or imu_msg.header.frame_id != self._imu_frame_id:
            return None
        recent = [
            item for item in self._gnss
            if 0 <= target_ns - item[0] <= 500_000_000
        ]
        if not recent or target_ns - recent[-1][0] > 250_000_000:
            return None
        # Average up to 5 recent stationary fixes (robot is stationary during observe()).
        selected = recent[-5:]
        frame_id = selected[-1][2].header.frame_id
        if (not frame_id or any(item[2].header.frame_id != frame_id for item in selected)
                or (self._gnss_frame_id is not None and frame_id != self._gnss_frame_id)
                or time.monotonic() - selected[-1][1] > MAX_ANCHOR_WALL_AGE_S):
            return None
        if self._gnss_lever is None and frame_id:
            try:
                tr = self._tf_buffer.lookup_transform(
                    BASE_FRAME, frame_id, Time(), timeout=Duration(seconds=0.3),
                ).transform.translation
                self._gnss_lever = np.asarray((float(tr.x), float(tr.y), float(tr.z)), dtype=np.float64)
                if not np.all(np.isfinite(self._gnss_lever)):
                    self._gnss_lever = None
                    return None
                self._gnss_frame_id = frame_id
            except TransformException:
                return None
        if self._gnss_lever is None:
            return None
        if self._gnss_origin_ll is None:
            self._gnss_origin_ll = (float(selected[-1][2].latitude), float(selected[-1][2].longitude))
        lat0, lon0 = self._gnss_origin_ll
        world_from_base = _quat_matrix(imu_msg.orientation) @ self._imu_mount.T
        lever_enu = world_from_base @ self._gnss_lever
        enus = []
        for _, _, fix in selected:
            az, _, dist = GEOD.inv(lon0, lat0, float(fix.longitude), float(fix.latitude))
            az_rad = math.radians(az)
            enus.append((
                dist * math.sin(az_rad) - float(lever_enu[0]),
                dist * math.cos(az_rad) - float(lever_enu[1]),
            ))
        e_med = float(np.median([p[0] for p in enus]))
        n_med = float(np.median([p[1] for p in enus]))
        return e_med, n_med, _yaw(world_from_base)

    def _causal_global_pose(self, target_ns: int) -> tuple[float, float, float]:
        if self._pose_history:
            candidates = [item for item in self._pose_history if item[0] <= target_ns]
            if candidates and target_ns - candidates[-1][0] <= MAX_POSE_AGE_NS:
                _, x, y, yaw = candidates[-1]
                return x, y, yaw
        # Fallback if TF became available only on the very first observation.
        odom_item = self._nearest_before(self._odom, target_ns)
        imu_item = self._nearest_before(self._imu, odom_item[0]) if odom_item is not None else None
        if odom_item is None or imu_item is None or target_ns - odom_item[0] > MAX_POSE_AGE_NS:
            raise RuntimeError("causal wheel/IMU pose is stale at RGB-D exposure")
        p = odom_item[2].pose.pose.position
        odom_yaw = _yaw(_quat_matrix(odom_item[2].pose.pose.orientation))
        imu_yaw = self._imu_base_yaw(imu_item[2])
        self._odom_imu_offset = _wrap(odom_yaw - imu_yaw)
        self._int_x, self._int_y, self._int_yaw = float(p.x), float(p.y), odom_yaw
        self._pose_history.append((odom_item[0], self._int_x, self._int_y, self._int_yaw))
        return self._int_x, self._int_y, self._int_yaw

    def observe(self, index: int, *, is_cancelled=None) -> dict[str, Any]:
        if type(index) is not int or index < 0:
            raise ValueError("observation index must be a nonnegative integer")
        archive = self.output_dir / f"view_{index:02d}.npz"
        if archive.exists():
            raise FileExistsError(f"refusing to overwrite observation archive: {archive}")
        if self._pose_mode != "gnss_imu" or self.geographic_anchor is None:
            raise RuntimeError("GNSS/IMU geographic anchor must be established before RGB-D acquisition")
        deadline = time.monotonic() + MAX_WALL_WAIT_S
        bundle = None
        gnss_pose = None
        while time.monotonic() < deadline:
            if is_cancelled is not None and is_cancelled():
                raise InterruptedError("cancelled_while_waiting_for_sensor_bundle")
            rclpy.spin_once(self, timeout_sec=0.05)
            bundle = self._select_bundle()
            if bundle is not None:
                candidate_imu = bundle[-1][2]
                candidate_stamp = max(_stamp_ns(bundle[0]), _stamp_ns(bundle[1]))
                try:
                    self._ensure_imu_mount(candidate_imu.header.frame_id)
                    gnss_pose = self._gnss_imu_global_pose(candidate_stamp, candidate_imu)
                except (TransformException, ValueError):
                    gnss_pose = None
                if gnss_pose is not None:
                    break
        if bundle is None:
            raise TimeoutError("no fresh stationary synchronized RGB-D/CameraInfo/odom/IMU bundle")
        if gnss_pose is None:
            raise TimeoutError("no fresh GNSS fix aligned with RGB-D exposure and IMU")
        rgb, depth, rgb_info, depth_info, odom_item, imu_item = bundle
        target_ns = max(_stamp_ns(rgb), _stamp_ns(depth))
        if rgb.header.frame_id != depth.header.frame_id:
            raise ValueError("RGB and registered depth frame IDs do not match")
        if rgb_info.header.frame_id and rgb_info.header.frame_id != rgb.header.frame_id:
            raise ValueError("RGB CameraInfo frame does not match RGB image")
        if depth_info.header.frame_id and depth_info.header.frame_id != depth.header.frame_id:
            raise ValueError("depth CameraInfo frame does not match registered depth")
        if rgb_info.width != rgb.width or rgb_info.height != rgb.height:
            raise ValueError("RGB CameraInfo dimensions differ from image dimensions")
        if depth_info.width != depth.width or depth_info.height != depth.height:
            raise ValueError("depth CameraInfo dimensions differ from registered depth")
        try:
            camera_tf = self._tf_buffer.lookup_transform(
                BASE_FRAME, depth.header.frame_id,
                Time(nanoseconds=target_ns), timeout=Duration(seconds=0.5),
            ).transform
            self._ensure_imu_mount(imu_item[2].header.frame_id)
        except TransformException as exc:
            raise RuntimeError(f"exact sensor/base TF unavailable at exposure: {exc}") from exc
        # Re-evaluate the exact exposure after frame checks. Never lock a geographic
        # reconnaissance session to wheel odometry when a fix is late or unavailable.
        global_pose = self._gnss_imu_global_pose(target_ns, imu_item[2])
        if global_pose is None:
            raise RuntimeError("GNSS+IMU pose lost at RGB-D exposure")
        pose_source = "gnss_imu"
        if self._origin_pose is None:
            self._origin_pose = global_pose
            if pose_source == "gnss_imu" and self._gnss_origin_ll is not None:
                origin_lat, origin_lon = xy_to_ll(
                    float(global_pose[0]),
                    float(global_pose[1]),
                    self._gnss_origin_ll[0],
                    self._gnss_origin_ll[1],
                )
                self.geographic_anchor = {
                    "datum": "WGS84",
                    "frame": "ENU",
                    "origin_wgs84": [float(origin_lat), float(origin_lon)],
                    "origin_yaw_enu_rad": float(global_pose[2]),
                    "pose_source": pose_source,
                    "gnss_topic": self._topics["gnss"],
                    "imu_topic": self._topics["imu"],
                }
        ox, oy, oyaw = self._origin_pose
        dx, dy = global_pose[0] - ox, global_pose[1] - oy
        c0, s0 = math.cos(oyaw), math.sin(oyaw)
        pose_x = c0 * dx + s0 * dy
        pose_y = -s0 * dx + c0 * dy
        pose_yaw = _wrap(global_pose[2] - oyaw)
        pose_wgs84: list[float] | None = None
        if self.geographic_anchor is not None:
            o_lat, o_lon = self.geographic_anchor["origin_wgs84"]
            p_lat, p_lon = xy_to_ll(float(dx), float(dy), o_lat, o_lon)
            pose_wgs84 = [float(p_lat), float(p_lon)]

        rgb_small = _decode_rgb(rgb)
        depth_small = _decode_depth(depth)
        if rgb_small.shape[:2] != depth_small.shape:
            raise ValueError("RGB and depth resolution differ after sampling")
        k = _camera_matrix(depth_info)
        points_camera, valid = _unproject(depth_small, k)
        tf_rotation = _quat_matrix(camera_tf.rotation)
        translation = (camera_tf.translation.x, camera_tf.translation.y, camera_tf.translation.z)
        local = _tf_transform_points(points_camera, translation, tf_rotation)
        # Level roll/pitch via IMU so ground plane remains horizontal on ridged/sloped terrain
        # while staying exact identity on flat T0 ground.
        world_from_base = _quat_matrix(imu_item[2].orientation) @ self._imu_mount.T
        level_rot = _level_rotation(world_from_base)
        if local.size:
            local = local @ level_rot.T
            local[:, 2] += BASE_LINK_GROUND_HEIGHT_M
        points = np.empty_like(local)
        cp, sp = math.cos(pose_yaw), math.sin(pose_yaw)
        points[:, 0] = pose_x + cp * local[:, 0] - sp * local[:, 1]
        points[:, 1] = pose_y + sp * local[:, 0] + cp * local[:, 1]
        points[:, 2] = local[:, 2]
        stamp_s = target_ns / 1e9
        save_kwargs: dict[str, Any] = dict(
            rgb=rgb_small,
            depth_m=depth_small,
            valid_depth=valid,
            points=points.astype(np.float32),
            local=local.astype(np.float32),
            pose=np.asarray((pose_x, pose_y, pose_yaw), dtype=np.float64),
            stamp_s=np.asarray(stamp_s, dtype=np.float64),
            rgb_stamp_s=np.asarray(_stamp_ns(rgb) / 1e9, dtype=np.float64),
            depth_stamp_s=np.asarray(_stamp_ns(depth) / 1e9, dtype=np.float64),
            depth_intrinsics=np.asarray(k, dtype=np.float64),
            stride=np.asarray(STRIDE, dtype=np.int32),
            points_frame=np.asarray("first_observation_base_link_FLU_ground_relative"),
            local_frame=np.asarray("current_base_link_FLU_ground_relative"),
            pose_source=np.asarray(pose_source),
        )
        if self.geographic_anchor is not None and pose_wgs84 is not None:
            save_kwargs["origin_wgs84"] = np.asarray(
                self.geographic_anchor["origin_wgs84"], dtype=np.float64
            )
            save_kwargs["origin_yaw_enu_rad"] = np.asarray(
                self.geographic_anchor["origin_yaw_enu_rad"], dtype=np.float64
            )
            save_kwargs["pose_wgs84"] = np.asarray(pose_wgs84, dtype=np.float64)
            save_kwargs["yaw_enu_rad"] = np.asarray(float(global_pose[2]), dtype=np.float64)
        np.savez_compressed(archive, **save_kwargs)
        self._last_observation_ns = target_ns
        return {
            "points": points.astype(np.float32),
            "pose": np.asarray((pose_x, pose_y, pose_yaw), dtype=np.float64),
            "pose_wgs84": pose_wgs84,
            "yaw_enu_rad": float(global_pose[2]) if pose_source == "gnss_imu" else None,
            "local": local.astype(np.float32),
            "stamp_s": float(stamp_s),
            "archive": archive,
            "pose_source": pose_source,
        }

