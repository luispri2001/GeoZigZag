"""Isolated headland step/rotation executor for Phase 3B reconnaissance.

Runs as a short-lived subprocess invoked by ``active.py:move()`` so the passive
``Sensor`` node never owns a ``/wildboar_sim/cmd_vel`` publisher. Uses IMU yaw
and signed wheel odometry with a bounded minimum torque floor so skid-steer turns
do not stall short of target on high-friction ridged terrains (T2-T4).
"""
from __future__ import annotations

import argparse
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix
from geozigzag.motion_health import fresh, sample_time, valid_fix
from tf2_ros import Buffer, TransformException, TransformListener

from .active_sensor import (
    _env_use_sim_time,
    _quat_matrix,
    _signed_odom_delta,
    _wrap,
    _yaw,
    resolve_robot_topics,
)
from .terrain_drive import _validate_simulation_environment

CMD_TOPIC = "/wildboar_sim/cmd_vel"
ODOM_TOPIC = "/wildboar_sim/odom"
IMU_TOPIC = "/wildboar_sim/imu/data"
BASE_FRAME = "base_link"

YAW_TOL_RAD = 0.035
POS_TOL_M = 0.025
MIN_OMEGA_RAD_S = 0.50
MAX_OMEGA_RAD_S = 0.80
MIN_SPEED_MPS = 0.14
MAX_SPEED_MPS = 0.28


def bounded_angular_cmd(err_rad: float, max_omega: float = MAX_OMEGA_RAD_S) -> float:
    if abs(err_rad) <= YAW_TOL_RAD:
        return 0.0
    mag = max(MIN_OMEGA_RAD_S, min(max_omega, 1.8 * abs(err_rad)))
    return math.copysign(mag, err_rad)


def execute_move(
    delta_rad: float,
    step_m: float,
    *,
    timeout_s: float = 25.0,
    settle_s: float = 0.45,
    robot_ns: str | None = None,
    use_sim_time: bool | None = None,
) -> None:
    sim_time = _env_use_sim_time() if use_sim_time is None else bool(use_sim_time)
    topics = resolve_robot_topics(robot_ns)
    cmd_topic = topics["cmd_vel"]
    odom_topic = topics["odom"]
    imu_topic = topics["imu"]
    if sim_time:
        _validate_simulation_environment()
    if step_m and (abs(delta_rad) > 0.015 or not 0.0 < step_m <= 0.85):
        raise ValueError("Translation requires pure forward motion within (0, 0.85] m")

    rclpy.init(args=[])
    node = Node(
        "phase3b_active_mover",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, sim_time)],
    )
    tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
    _tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

    imu_mount: np.ndarray | None = None
    last_imu_yaw: float | None = None
    last_odom: tuple[int, float, float, float] | None = None
    prev_odom: tuple[int, float, float, float] | None = None
    travel_s = 0.0
    tracking = False

    samples = {}

    def _on_fix(msg):
        samples["gnss"] = sample_time(msg) if valid_fix(msg) else None

    def _on_imu(msg: Imu) -> None:
        nonlocal imu_mount, last_imu_yaw
        if imu_mount is None:
            try:
                tr = tf_buffer.lookup_transform(
                    BASE_FRAME, msg.header.frame_id, Time(), timeout=Duration(seconds=0.1),
                )
                imu_mount = _quat_matrix(tr.transform.rotation)
            except TransformException:
                return
        samples["imu"] = sample_time(msg)
        last_imu_yaw = _yaw(_quat_matrix(msg.orientation) @ imu_mount.T)

    def _on_odom(msg: Odometry) -> None:
        nonlocal last_odom, prev_odom, travel_s
        p = msg.pose.pose.position
        oyaw = _yaw(_quat_matrix(msg.pose.pose.orientation))
        st_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        samples["odom"] = sample_time(msg)
        curr = (st_ns, float(p.x), float(p.y), oyaw)
        if tracking and prev_odom is not None and st_ns > prev_odom[0]:
            dt_s = (st_ns - prev_odom[0]) / 1e9
            travel_s += _signed_odom_delta(prev_odom[1:], curr[1:], dt_s)
        prev_odom = curr
        last_odom = curr

    node.create_subscription(NavSatFix, topics["gnss"], _on_fix, qos_profile_sensor_data)
    node.create_subscription(Imu, imu_topic, _on_imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, odom_topic, _on_odom, qos_profile_sensor_data)

    pub = None
    try:
        # Wait for valid IMU + odom + sim clock before checking endpoints and publishing.
        wait_end = time.monotonic() + 10.0
        while time.monotonic() < wait_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                last_imu_yaw is not None
                and last_odom is not None
                and (sim_time or samples.get("gnss") is not None)
                and node.get_clock().now().nanoseconds > 0
                and node.count_subscribers(cmd_topic) >= 1
            ):
                break
        if last_imu_yaw is None or last_odom is None:
            raise TimeoutError("Timed out waiting for IMU/odom before headland move")
        if node.count_subscribers(cmd_topic) < 1:
            raise RuntimeError(f"No cmd_vel subscriber available on {cmd_topic}")

        pub = node.create_publisher(Twist, cmd_topic, 10)

        def _publish(lin: float, ang: float) -> None:
            if lin or ang:
                now = node.get_clock().now().nanoseconds
                required = ("imu", "odom") if sim_time else ("imu", "odom", "gnss")
                for name in required:
                    if not fresh(samples.get(name), now, time.monotonic()):
                        raise RuntimeError(f"Stale or invalid {name} during reconnaissance")
                if not all(math.isfinite(v) for v in (lin, ang, last_imu_yaw, *last_odom, travel_s)):
                    raise RuntimeError("Non-finite motion state")
            t = Twist()
            t.linear.x = float(lin)
            t.angular.z = float(ang)
            pub.publish(t)

        start_yaw = last_imu_yaw
        start_sim_ns = node.get_clock().now().nanoseconds
        wall_end = time.monotonic() + timeout_s

        if abs(delta_rad) > 0.015:
            target_yaw = _wrap(start_yaw + delta_rad)
            last_prog_ns = start_sim_ns
            last_prog_yaw = start_yaw
            nudge_until_ns = 0
            while True:
                rclpy.spin_once(node, timeout_sec=0.03)
                now_ns = node.get_clock().now().nanoseconds
                err = _wrap(target_yaw - last_imu_yaw)
                if abs(err) <= YAW_TOL_RAD:
                    break
                if abs(_wrap(last_imu_yaw - last_prog_yaw)) >= 0.04:
                    last_prog_ns = now_ns
                    last_prog_yaw = last_imu_yaw
                elif sim_time and (now_ns - last_prog_ns) > 2_500_000_000 and now_ns >= nudge_until_ns:
                    # Break 4-wheel high-center stall on convex terrain ridges via a brief low-speed arc.
                    nudge_until_ns = now_ns + 700_000_000
                    last_prog_ns = now_ns
                sim_elapsed = (now_ns - start_sim_ns) * 1e-9
                if sim_elapsed > timeout_s or time.monotonic() > wall_end + 15.0:
                    raise TimeoutError(
                        f"Headland rotate timed out with residual {math.degrees(err):.2f} deg"
                    )
                lin_cmd = 0.08 if now_ns < nudge_until_ns else 0.0
                _publish(lin_cmd, bounded_angular_cmd(err))
        elif step_m > 0.0:
            travel_s = 0.0
            tracking = True
            hold_yaw = start_yaw
            while True:
                rclpy.spin_once(node, timeout_sec=0.03)
                rem = step_m - travel_s
                if rem <= POS_TOL_M:
                    break
                sim_elapsed = (node.get_clock().now().nanoseconds - start_sim_ns) * 1e-9
                if sim_elapsed > timeout_s or time.monotonic() > wall_end + 15.0:
                    raise TimeoutError(
                        f"Headland drive timed out with remaining {rem:.3f} m"
                    )
                herr = _wrap(hold_yaw - last_imu_yaw)
                lin = max(MIN_SPEED_MPS, min(MAX_SPEED_MPS, 1.5 * rem)) * max(0.0, math.cos(herr))
                ang = max(-0.45, min(0.45, 1.8 * herr))
                _publish(lin, ang)
            tracking = False

        # Settle stop in sim time.
        stop_start_ns = node.get_clock().now().nanoseconds
        settle_wall = time.monotonic() + 8.0
        while (node.get_clock().now().nanoseconds - stop_start_ns) < int(settle_s * 1e9):
            _publish(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.03)
            if time.monotonic() > settle_wall:
                break
        _publish(0.0, 0.0)
    finally:
        if pub is not None:
            try:
                pub.publish(Twist())
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--delta-rad", type=float, default=0.0)
    parser.add_argument("--step-m", type=float, default=0.0)
    parser.add_argument("--timeout-s", type=float, default=25.0)
    args = parser.parse_args(argv)
    execute_move(args.delta_rad, args.step_m, timeout_s=args.timeout_s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
