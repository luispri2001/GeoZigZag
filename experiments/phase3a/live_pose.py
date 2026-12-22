"""Sensor-only live pose snapshot (GNSS + IMU + static TF + encoder odom).

Never reads Gazebo ground truth, model states, or sidecar CSVs.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from pyproj import Geod

GEOD = Geod(ellps="WGS84")


def matched_indices(fix_ns, imu_ns, odom_ns):
    """Match stationary fixes causally using the feedback freshness bounds."""
    if (len(fix_ns) < 3 or not imu_ns or abs(odom_ns - fix_ns[-1]) > 250_000_000
            or any(not 0 < b-a <= 250_000_000 for a,b in zip(fix_ns, fix_ns[1:]))
            or any(b < a for a,b in zip(imu_ns, imu_ns[1:]))):
        return None
    indices = np.searchsorted(imu_ns, fix_ns, side="right") - 1
    if any(i < 0 or t-imu_ns[i] > 60_000_000 for i,t in zip(indices,fix_ns)):
        return None
    return indices.tolist()


def snapshot_live_pose(
    origin_lat_lon: list[float],
    *,
    timeout_s: float = 10.0,
    min_fixes: int = 3,
    odom_topic: str = "/wildboar_sim/odom",
    imu_topic: str = "/wildboar_sim/imu/data",
    gnss_topic: str = "/wildboar_sim/gnss/fix",
) -> dict:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, NavSatFix
    from tf2_ros import Buffer, TransformListener
    from experiments.phase23_minimum_acquisition.run import rotation, stamp

    rclpy.init(args=None)
    node = Node("phase3a_live_pose_snapshot")
    tf_buffer = Buffer()
    _listener = TransformListener(tf_buffer, node, spin_thread=False)
    imus: list[tuple[int, np.ndarray]] = []
    fixes: list[tuple[int, float, float]] = []
    odoms: list[tuple[int, float, float, float]] = []

    def _on_imu(msg: Imu) -> None:
        if msg.header.frame_id == "imu_link" and msg.orientation_covariance[0] != -1:
            imus.append((stamp(msg), rotation(msg)))

    def _on_fix(msg: NavSatFix) -> None:
        if msg.status.status >= 0 and msg.header.frame_id == "ublox_rtk_base_link":
            fixes.append((stamp(msg), float(msg.latitude), float(msg.longitude)))

    def _on_odom(msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        odoms.append((stamp(msg), float(p.x), float(p.y), float(yaw)))

    node.create_subscription(Imu, imu_topic, _on_imu, qos_profile_sensor_data)
    node.create_subscription(NavSatFix, gnss_topic, _on_fix, qos_profile_sensor_data)
    node.create_subscription(Odometry, odom_topic, _on_odom, qos_profile_sensor_data)

    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                len(fixes) >= min_fixes
                and len(imus) >= 5
                and len(odoms) >= 5
                and tf_buffer.can_transform("base_link", "imu_link", Time())
                and tf_buffer.can_transform("base_link", "ublox_rtk_base_link", Time())
            ):
                indices = matched_indices([v[0] for v in fixes[-min_fixes:]],
                                          [v[0] for v in imus], odoms[-1][0])
                if indices is not None:
                    break
        else:
            raise RuntimeError("Timed out waiting for synchronized GNSS, IMU, odometry and TF")
        if len(fixes) < min_fixes or not imus or not odoms:
            raise RuntimeError(f"Insufficient live sensor samples (fixes={len(fixes)}, imu={len(imus)}, odom={len(odoms)})")
        if not (
            tf_buffer.can_transform("base_link", "imu_link", Time())
            and tf_buffer.can_transform("base_link", "ublox_rtk_base_link", Time())
        ):
            raise RuntimeError("Missing static TF edges for IMU or GNSS antenna")

        mount = rotation(tf_buffer.lookup_transform("base_link", "imu_link", Time()).transform)
        tp = tf_buffer.lookup_transform("base_link", "ublox_rtk_base_link", Time()).transform.translation
        lever_body = np.array([float(tp.x), float(tp.y), float(tp.z)])

        # Compute base_link ENU for the last min_fixes fixes using matched IMU attitude.
        enus = []
        yaws = []
        for idx, (ft, lat, lon) in zip(indices, fixes[-min_fixes:]):
            rot = imus[idx][1] @ mount.T
            lever = rot @ lever_body
            az, _, d = GEOD.inv(origin_lat_lon[1], origin_lat_lon[0], lon, lat)
            a = math.radians(az)
            enus.append([d * math.sin(a) - float(lever[0]), d * math.cos(a) - float(lever[1])])
            yaws.append(math.atan2(float(rot[1, 0]), float(rot[0, 0])))

        enu_mean = np.mean(enus, axis=0)
        scatter = float(np.max(np.linalg.norm(np.asarray(enus) - enu_mean, axis=1)))
        yaw_mean = float(np.angle(np.mean(np.exp(1j * np.asarray(yaws)))))
        last_odom = odoms[-1]
        return {
            "origin_lat_lon": [float(origin_lat_lon[0]), float(origin_lat_lon[1])],
            "enu_m": [float(enu_mean[0]), float(enu_mean[1])],
            "yaw_rad": yaw_mean,
            "max_scatter_m": scatter,
            "fix_count": min_fixes,
            "fix_stamps_ns": [v[0] for v in fixes[-min_fixes:]],
            "imu_stamps_ns": [imus[i][0] for i in indices],
            "encoder_odom": {
                "stamp_ns": int(last_odom[0]),
                "x_m": last_odom[1],
                "y_m": last_odom[2],
                "yaw_rad": last_odom[3],
            },
        }
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--origin-lat", type=float, required=True)
    parser.add_argument("--origin-lon", type=float, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--timeout-s", type=float, default=12.0)
    args = parser.parse_args(argv)
    snap = snapshot_live_pose([args.origin_lat, args.origin_lon], timeout_s=args.timeout_s)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(snap, indent=2, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
