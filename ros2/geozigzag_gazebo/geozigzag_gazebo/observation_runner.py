"""ROS 2 adapter for predefined, bounded observation profiles."""

from __future__ import annotations

import math
from pathlib import Path
import signal

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import yaml

from .observations import (
    HeadingCorrectedOdometry,
    ObservationController,
    OdometryPose,
    Observe,
    is_newer_stamp,
    load_observation_profile,
    motion_feedback_is_fresh,
    observation_event,
    timestamp_is_fresh,
)
from .scenario import load_scenario_config


_ODOMETRY_MAX_AGE_NS = 250_000_000
_SENSOR_FUTURE_TOLERANCE_NS = 50_000_000
_IMU_MAX_STAMP_DELTA_NS = 200_000_000
_CONTROL_PERIOD_SECONDS = 0.05


def _quaternion_yaw(quaternion) -> float | None:
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    norm_squared = x * x + y * y + z * z + w * w
    if not math.isfinite(norm_squared) or norm_squared < 1e-12:
        return None
    return math.atan2(2.0 * (w * z + x * y), norm_squared - 2.0 * (y * y + z * z))


class ObservationRunner(Node):
    def __init__(self) -> None:
        super().__init__("observation_runner")
        if not self.get_parameter("use_sim_time").value:
            raise ValueError("observation_runner requires use_sim_time=true")
        profile_path = Path(self.declare_parameter("profile_path", "").value)
        scenario_path = Path(self.declare_parameter("scenario_path", "").value)
        mapping_path = Path(self.declare_parameter("mapping_path", "").value)
        world_yaw = self.declare_parameter("initial_world_yaw_rad", math.nan).value
        profile = load_observation_profile(profile_path)
        scenario = load_scenario_config(scenario_path)
        mapping = yaml.safe_load(mapping_path.read_text(encoding="utf-8"))
        topics = mapping["topics"]
        self._topics = {key: self.resolve_topic_name(topic) for key, topic in topics.items()}
        self._frames = mapping["frames"]
        self._controller = ObservationController(
            profile, scenario, initial_world_yaw_rad=None if math.isnan(world_yaw) else world_yaw,
        )
        self._command_pub = self.create_publisher(Twist, topics["cmd_vel"], 10)
        self._event_pub = self.create_publisher(String, topics["events"], 10)
        self._odometry_pose = None
        self._odometry_stamp_ns = None
        self._odometry_imu_stamp_ns = None
        self._heading_corrector = None
        self._imu_yaw = None
        if any(not isinstance(action, Observe) for action in profile.actions):
            self._heading_corrector = HeadingCorrectedOdometry()
            self.create_subscription(
                Imu, topics["imu"], self._on_imu, qos_profile_sensor_data,
            )
        self.create_subscription(
            Odometry, topics["odometry"], self._on_odometry, qos_profile_sensor_data,
        )
        self._timer = self.create_timer(_CONTROL_PERIOD_SECONDS, self._on_tick)
        self.done = False
        self.failed = False

    def _on_imu(self, message: Imu) -> None:
        if message.header.frame_id != self._frames["imu"]:
            return
        if message.orientation_covariance[0] == -1:
            return
        now_ns = self.get_clock().now().nanoseconds
        previous_stamp_ns = None if self._imu_yaw is None else self._imu_yaw[0]
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        if not is_newer_stamp(stamp_ns, previous_stamp_ns) or not timestamp_is_fresh(
            stamp_ns, now_ns, _ODOMETRY_MAX_AGE_NS, _SENSOR_FUTURE_TOLERANCE_NS,
        ):
            return
        yaw = _quaternion_yaw(message.orientation)
        if yaw is not None:
            self._imu_yaw = (stamp_ns, yaw)

    def _on_odometry(self, message: Odometry) -> None:
        if message.header.frame_id != self._frames["odom"]:
            return
        if message.child_frame_id != self._frames["base"]:
            return
        position, quaternion = message.pose.pose.position, message.pose.pose.orientation
        yaw = _quaternion_yaw(quaternion)
        speed = message.twist.twist.linear.x
        if yaw is None or not all(
            math.isfinite(value) for value in (position.x, position.y, speed)
        ):
            return
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        now_ns = self.get_clock().now().nanoseconds
        if not is_newer_stamp(stamp_ns, self._odometry_stamp_ns) or not timestamp_is_fresh(
            stamp_ns, now_ns, _ODOMETRY_MAX_AGE_NS, _SENSOR_FUTURE_TOLERANCE_NS,
        ):
            return
        pose = OdometryPose(position.x, position.y, yaw)
        if self._heading_corrector is not None:
            if self._imu_yaw is None:
                return
            imu_stamp_ns, imu_yaw = self._imu_yaw
            if (
                abs(stamp_ns - imu_stamp_ns) > _IMU_MAX_STAMP_DELTA_NS
                or not motion_feedback_is_fresh(
                    stamp_ns, imu_stamp_ns, now_ns,
                    _ODOMETRY_MAX_AGE_NS, _SENSOR_FUTURE_TOLERANCE_NS,
                )
            ):
                return
            pose = self._heading_corrector.update(pose, imu_yaw, speed, stamp_ns)
            self._odometry_imu_stamp_ns = imu_stamp_ns
        self._odometry_pose = pose
        self._odometry_stamp_ns = stamp_ns

    def _on_tick(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        odom = self._odometry_pose
        stamp_ns = self._odometry_stamp_ns
        if self._heading_corrector is None:
            fresh = stamp_ns is not None and timestamp_is_fresh(
                stamp_ns, now_ns, _ODOMETRY_MAX_AGE_NS, _SENSOR_FUTURE_TOLERANCE_NS,
            )
        else:
            fresh = motion_feedback_is_fresh(
                stamp_ns, self._odometry_imu_stamp_ns, now_ns,
                _ODOMETRY_MAX_AGE_NS, _SENSOR_FUTURE_TOLERANCE_NS,
            )
        if not fresh:
            odom = None
        try:
            step = self._controller.advance(now_ns, odom)
        except (TimeoutError, ValueError) as exc:
            self.stop()
            self.get_logger().error(str(exc))
            self.failed = True
            return
        command = Twist()
        command.linear.x = step.linear_mps
        command.angular.z = step.angular_rad_s
        self._command_pub.publish(command)
        if step.label is not None:
            event = observation_event(step.label, now_ns, self._topics, self._frames)
            self._event_pub.publish(String(data=event))
            self.get_logger().info(f"Observation marker {now_ns} {step.label}")
        if step.done:
            self.get_logger().info("Observation profile completed")
            self.done = True

    def stop(self) -> None:
        """Cancel profile execution and send a final zero command."""
        self._timer.cancel()
        self._command_pub.publish(Twist())


def main(args=None) -> int:
    # Let ROS keep the publisher alive while an interrupted profile sends its stop command.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    runner = None
    interrupted = False

    def interrupt(_signal, _frame):
        nonlocal interrupted
        interrupted = True

    previous_handlers = {
        signum: signal.signal(signum, interrupt) for signum in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        runner = ObservationRunner()
        while rclpy.ok() and not (interrupted or runner.done or runner.failed):
            rclpy.spin_once(runner, timeout_sec=0.1)
        return int(runner.failed or interrupted)
    finally:
        if runner is not None:
            if rclpy.ok():
                runner.stop()
            runner.destroy_node()
        rclpy.try_shutdown()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
