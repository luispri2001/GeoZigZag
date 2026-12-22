"""Run a strictly simulated 2 m straight diagnostic and capture sensor evidence.

The Phase 3A ``observation_runner`` remains the sole command publisher. It
provides fresh odometry/IMU checks, the configured clearance envelope, bounded
speed, a finite motion timeout and a final zero command. This wrapper refuses
to run outside the isolated Phase 3A Gazebo environment and waits for advancing
simulation time and live sensor publishers before allowing that runner to start.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState


EXPECTED_DOMAIN = "221"
EXPECTED_GAZEBO_MASTER = "http://127.0.0.1:11566"
EXPECTED_NAMESPACE = "/wildboar_sim"
REQUIRED_TOPICS = (
    "/clock",
    "/wildboar_sim/odom",
    "/wildboar_sim/imu/data",
    "/wildboar_sim/camera/rgb/image_rect_color",
    "/wildboar_sim/camera/depth/depth_registered",
)
OPTIONAL_JOINT_TOPIC = "/wildboar_sim/joint_states"
DRIVE_DISTANCE_M = 2.0
DRIVE_SPEED_MPS = 0.08
DRIVE_TIMEOUT_S = 45.0
PRECHECK_TIMEOUT_WALL_S = 30.0
MIN_CLOCK_ADVANCE_S = 0.5
MAX_CLOCK_GAP_WALL_S = 3.0
MAX_TELEMETRY_AGE_WALL_S = 1.0
MIN_FREE_BYTES = 15 * 1024**3 + 256 * 1024**2


def _validate_simulation_environment() -> None:
    if os.environ.get("ROS_DOMAIN_ID") != EXPECTED_DOMAIN:
        raise RuntimeError(f"ROS_DOMAIN_ID must be exactly {EXPECTED_DOMAIN}")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("ROS_LOCALHOST_ONLY must be 1")
    if os.environ.get("GAZEBO_MASTER_URI") != EXPECTED_GAZEBO_MASTER:
        raise RuntimeError(f"GAZEBO_MASTER_URI must be {EXPECTED_GAZEBO_MASTER}")
    if os.environ.get("GAZEBO_IP") != "127.0.0.1":
        raise RuntimeError("GAZEBO_IP must be 127.0.0.1")


def _quaternion_rpy(q: Quaternion) -> tuple[float, float, float]:
    norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if not math.isfinite(norm2) or norm2 < 1e-12:
        raise ValueError("invalid IMU quaternion")
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return roll, pitch, math.atan2(siny, cosy)


class DiagnosticEvidence(Node):
    def __init__(self, out_dir: Path) -> None:
        super().__init__("phase3b_terrain_drive")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.out_dir = out_dir
        self._telemetry = (out_dir / "telemetry.jsonl").open(
            "x", encoding="utf-8", buffering=1
        )
        self._clock_sim_s: float | None = None
        self._first_clock_sim_s: float | None = None
        self._last_clock_wall = time.monotonic()
        self._last_odom_wall: float | None = None
        self._last_imu_wall: float | None = None
        self._last_rgb_wall: float | None = None
        self._last_depth_wall: float | None = None
        self._first_odom: dict[str, float] | None = None
        self._last_odom: dict[str, float] | None = None
        self._motion_origin: tuple[float, float] | None = None
        self._drive_motion_detected = False
        self.moving = False
        self.publisher_counts: dict[str, int] = {}
        self.create_subscription(
            Clock, "/clock", self._on_clock, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, REQUIRED_TOPICS[1], self._on_odom, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, REQUIRED_TOPICS[2], self._on_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, REQUIRED_TOPICS[3], self._on_rgb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, REQUIRED_TOPICS[4], self._on_depth, qos_profile_sensor_data
        )
        self._joint_subscription = None

    @staticmethod
    def _stamp(message: Any) -> float:
        return message.header.stamp.sec + message.header.stamp.nanosec / 1e9

    def _write(self, record: dict[str, Any]) -> None:
        record.setdefault("wall_time_s", time.time())
        self._telemetry.write(
            json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n"
        )

    def endpoint_status(self) -> dict[str, int]:
        return {
            topic: len(self.get_publishers_info_by_topic(topic))
            for topic in REQUIRED_TOPICS
        }

    def readiness(self) -> tuple[bool, list[str]]:
        problems = []
        endpoints = self.endpoint_status()
        self.publisher_counts = endpoints
        for topic, count in endpoints.items():
            if count < 1:
                problems.append(f"no publisher on {topic}")
        for label, seen_at in (
            ("odom", self._last_odom_wall),
            ("imu", self._last_imu_wall),
            ("rgb", self._last_rgb_wall),
            ("depth", self._last_depth_wall),
        ):
            if seen_at is None:
                problems.append(f"no {label} sample received")
            elif time.monotonic() - seen_at > MAX_TELEMETRY_AGE_WALL_S:
                problems.append(f"{label} sample is stale")
        if self._first_clock_sim_s is None or self._clock_sim_s is None:
            problems.append("no /clock sample received")
        elif self._clock_sim_s - self._first_clock_sim_s < MIN_CLOCK_ADVANCE_S:
            problems.append("simulation clock has not advanced by 0.5 s")
        if self.get_parameter("use_sim_time").value is not True:
            problems.append("use_sim_time is not true")
        return not problems, problems

    def command_endpoint_status(self) -> dict[str, int]:
        topic = "/wildboar_sim/cmd_vel"
        return {
            "publishers": len(self.get_publishers_info_by_topic(topic)),
            "subscribers": len(self.get_subscriptions_info_by_topic(topic)),
        }

    def _on_clock(self, message: Clock) -> None:
        now = message.clock.sec + message.clock.nanosec / 1e9
        if self._clock_sim_s is not None and now < self._clock_sim_s:
            self._write(
                {
                    "kind": "clock_error",
                    "previous_sim_time_s": self._clock_sim_s,
                    "sim_time_s": now,
                    "wall_time_s": time.time(),
                }
            )
        self._first_clock_sim_s = (
            now if self._first_clock_sim_s is None else self._first_clock_sim_s
        )
        self._clock_sim_s = now
        self._last_clock_wall = time.monotonic()
        self._write({"kind": "clock", "sim_time_s": now, "wall_time_s": time.time()})

    def _on_odom(self, message: Odometry) -> None:
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        row = {
            "kind": "odom",
            "sim_time_s": self._stamp(message),
            "x_m": position.x,
            "y_m": position.y,
            "z_m": position.z,
            "yaw_rad": yaw,
            "linear_x_mps": message.twist.twist.linear.x,
            "angular_z_radps": message.twist.twist.angular.z,
        }
        self._write(row)
        self._last_odom_wall = time.monotonic()
        self._last_odom = row
        if self._first_odom is None:
            self._first_odom = row
        if self._motion_origin is not None:
            self._drive_motion_detected = (
                math.hypot(
                    position.x - self._motion_origin[0],
                    position.y - self._motion_origin[1],
                )
                >= 0.03
            )

    def _on_imu(self, message: Imu) -> None:
        roll, pitch, yaw = _quaternion_rpy(message.orientation)
        self._write(
            {
                "kind": "imu",
                "sim_time_s": self._stamp(message),
                "roll_rad": roll,
                "pitch_rad": pitch,
                "yaw_rad": yaw,
                "angular_velocity_radps": [
                    message.angular_velocity.x,
                    message.angular_velocity.y,
                    message.angular_velocity.z,
                ],
                "linear_acceleration_mps2": [
                    message.linear_acceleration.x,
                    message.linear_acceleration.y,
                    message.linear_acceleration.z,
                ],
            }
        )
        self._last_imu_wall = time.monotonic()

    def _snapshot(self, message: Image, kind: str) -> None:
        if (
            not self.moving
            or not self._drive_motion_detected
            or (self.out_dir / f"{kind}.raw").exists()
        ):
            return
        payload = bytes(message.data)
        raw_path = self.out_dir / f"{kind}.raw"
        with raw_path.open("xb") as stream:
            stream.write(payload)
        metadata = {
            "topic": REQUIRED_TOPICS[3] if kind == "rgb" else REQUIRED_TOPICS[4],
            "sim_time_s": self._stamp(message),
            "encoding": message.encoding,
            "width_px": message.width,
            "height_px": message.height,
            "step_bytes": message.step,
            "is_bigendian": bool(message.is_bigendian),
            "raw_file": raw_path.name,
            "bytes": len(payload),
        }
        (self.out_dir / f"{kind}.json").write_text(
            json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
        )

    def _on_rgb(self, message: Image) -> None:
        self._last_rgb_wall = time.monotonic()
        self._snapshot(message, "rgb")

    def _on_depth(self, message: Image) -> None:
        self._last_depth_wall = time.monotonic()
        self._snapshot(message, "depth")

    def attach_joint_states(self) -> None:
        self._joint_subscription = self.create_subscription(
            JointState,
            OPTIONAL_JOINT_TOPIC,
            self._on_joint_states,
            qos_profile_sensor_data,
        )

    def _on_joint_states(self, message: JointState) -> None:
        self._write(
            {
                "kind": "joint_states",
                "sim_time_s": self._stamp(message),
                "names": list(message.name),
                "position_rad": list(message.position),
                "velocity_radps": list(message.velocity),
                "effort_nm": list(message.effort),
            }
        )

    def close(self) -> None:
        self._telemetry.flush()
        self._telemetry.close()


def _profile_text(scenario_path: Path) -> str:
    # Keep the initial pose exactly aligned with the scenario. The existing
    # runner uses it to align encoder yaw with the ENU row direction.
    try:
        from geozigzag_gazebo.scenario import load_scenario_config

        config = load_scenario_config(scenario_path)
    except Exception as exc:
        raise RuntimeError(
            f"could not load simulation scenario {scenario_path}: {exc}"
        ) from exc
    pose = config.robot_pose
    return (
        "name: phase3b_terrain_drive\n"
        f"initial_pose: {{x_m: {pose.x_m!r}, y_m: {pose.y_m!r}, yaw_deg: {pose.yaw_deg!r}}}\n"
        "pose_presets: {}\n"
        "actions:\n"
        "  - type: observe\n"
        "    label: command_endpoint_gate\n"
        "    duration_s: 1.0\n"
        "  - type: drive_distance\n"
        f"    distance_m: {DRIVE_DISTANCE_M:.3f}\n"
        f"    speed_mps: {DRIVE_SPEED_MPS:.3f}\n"
        f"    timeout_s: {DRIVE_TIMEOUT_S:.1f}\n"
    )


def _stop_process(
    proc: subprocess.Popen[Any] | None, *, timeout_s: float = 10.0
) -> int | None:
    if proc is None:
        return None
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return proc.wait(timeout=3)
        try:
            return proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                return proc.wait(timeout=3)
            try:
                return proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
    return proc.wait(timeout=3)


def run(
    scenario_path: Path,
    out_dir: Path,
    *,
    precheck_timeout_s: float = PRECHECK_TIMEOUT_WALL_S,
) -> Path:
    _validate_simulation_environment()
    scenario_path = scenario_path.resolve(strict=True)
    out_dir = out_dir.resolve()
    if out_dir.exists() and (not out_dir.is_dir() or any(out_dir.iterdir())):
        raise FileExistsError(f"output directory must be new or empty: {out_dir}")
    if not math.isfinite(precheck_timeout_s) or precheck_timeout_s <= 0:
        raise ValueError("precheck timeout must be finite and positive")
    out_dir.parent.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(out_dir.parent).free
    if free < MIN_FREE_BYTES:
        raise OSError("need at least 15 GiB free plus a 256 MiB diagnostic budget")
    ros2 = shutil.which("ros2")
    if not ros2:
        raise FileNotFoundError(
            "ros2 CLI is not on PATH; source ROS 2 Humble and GeoZigZag simulation"
        )
    mapping_path = (
        Path(__file__).resolve().parents[2]
        / "ros2/geozigzag_gazebo/config/mappings/simulation.yaml"
    )
    profile_path = out_dir / "terrain_drive_profile.yaml"
    profile_path.parent.mkdir(parents=True, exist_ok=True)
    profile_path.write_text(_profile_text(scenario_path), encoding="utf-8")
    try:
        from geozigzag_gazebo.observations import load_observation_profile

        load_observation_profile(profile_path)
    except Exception as exc:
        raise RuntimeError(
            f"generated profile failed installed observation_runner validation: {exc}"
        ) from exc
    rclpy.init(args=None)
    node = DiagnosticEvidence(out_dir)
    runner: subprocess.Popen[str] | None = None
    runner_log = None
    status: dict[str, Any] = {
        "schema": "geozigzag.phase3b.terrain_drive.v1",
        "status": "preflight",
        "simulation_only": True,
        "ros_domain_id": EXPECTED_DOMAIN,
        "gazebo_master_uri": EXPECTED_GAZEBO_MASTER,
        "scenario_path": str(scenario_path),
        "drive_distance_m": DRIVE_DISTANCE_M,
        "drive_speed_mps": DRIVE_SPEED_MPS,
        "out_dir": str(out_dir),
    }
    try:
        deadline = time.monotonic() + precheck_timeout_s
        ready = False
        reasons: list[str] = []
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            ready, reasons = node.readiness()
            if ready:
                break
        if not ready:
            status.update(
                status="preflight_failed",
                preflight_errors=reasons,
                publisher_counts=node.publisher_counts,
            )
            raise RuntimeError("sensor preflight failed: " + "; ".join(reasons))
        if node.command_endpoint_status() != {"publishers": 0, "subscribers": 1}:
            raise RuntimeError(
                "unexpected command endpoints on /wildboar_sim/cmd_vel before motion"
            )
        node.attach_joint_states() if node.get_publishers_info_by_topic(
            OPTIONAL_JOINT_TOPIC
        ) else None
        status.update(
            status="preflight_passed",
            publisher_counts=node.publisher_counts,
            sim_clock_start_s=node._first_clock_sim_s,
        )
        runner_cmd = [
            ros2,
            "run",
            "geozigzag_gazebo",
            "observation_runner",
            "--ros-args",
            "-r",
            f"__ns:={EXPECTED_NAMESPACE}",
            "-p",
            "use_sim_time:=true",
            "-p",
            f"profile_path:={profile_path}",
            "-p",
            f"scenario_path:={scenario_path}",
            "-p",
            f"mapping_path:={mapping_path}",
        ]
        if node._last_odom is None:
            raise RuntimeError("no pre-motion odometry baseline")
        node._motion_origin = (node._last_odom["x_m"], node._last_odom["y_m"])
        node.moving = True
        runner_log = (out_dir / "observation_runner.log").open("x", encoding="utf-8")
        runner = subprocess.Popen(
            runner_cmd,
            stdin=subprocess.DEVNULL,
            stdout=runner_log,
            stderr=subprocess.STDOUT,
            text=True,
            env=os.environ.copy(),
            start_new_session=True,
        )
        endpoint_deadline = time.monotonic() + 10.0
        endpoints: dict[str, int] = {}
        while time.monotonic() < endpoint_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            endpoints = node.command_endpoint_status()
            if endpoints["publishers"] == 1 and endpoints["subscribers"] == 1:
                break
            if runner.poll() is not None:
                raise RuntimeError(
                    f"observation_runner exited before command endpoint ready ({runner.returncode})"
                )
        else:
            raise TimeoutError(
                f"/wildboar_sim/cmd_vel endpoints not ready before motion: {endpoints}"
            )
        status["cmd_vel_endpoints_before_drive"] = endpoints
        start_wall = time.monotonic()
        # Low real-time factors on mesh contacts. Keep simulation and freshness guards.
        drive_deadline = start_wall + 210.0
        while runner.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now - node._last_clock_wall > MAX_CLOCK_GAP_WALL_S:
                raise RuntimeError("simulation clock stopped during diagnostic drive")
            if shutil.disk_usage(out_dir.parent).free < 15 * 1024**3:
                raise OSError(
                    "diagnostic stopped to preserve the hard 15 GiB free-space reserve"
                )
            for label, stamp in (
                ("odometry", node._last_odom_wall),
                ("IMU", node._last_imu_wall),
            ):
                if stamp is None or now - stamp > MAX_TELEMETRY_AGE_WALL_S:
                    raise RuntimeError(
                        f"{label} stream became stale during diagnostic drive"
                    )
            if now > drive_deadline:
                raise TimeoutError(
                    "diagnostic drive exceeded its bounded wall deadline"
                )
        runner_rc = int(runner.returncode)
        runner = None
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        if runner_rc != 0:
            raise RuntimeError(
                f"observation_runner failed with exit status {runner_rc}"
            )
        if node._first_odom is None or node._last_odom is None:
            raise RuntimeError("odometry log is missing start or end samples")
        dx = node._last_odom["x_m"] - node._first_odom["x_m"]
        dy = node._last_odom["y_m"] - node._first_odom["y_m"]
        traveled = math.hypot(dx, dy)
        status.update(
            status="completed",
            observation_runner_exit=runner_rc,
            distance_from_first_odom_m=traveled,
            net_dx_m=dx,
            net_dy_m=dy,
            end_sim_time_s=node._clock_sim_s,
            rgb_snapshot=(out_dir / "rgb.raw").is_file(),
            depth_snapshot=(out_dir / "depth.raw").is_file(),
            joint_states_recorded=node._joint_subscription is not None,
        )
        if not 1.8 <= traveled <= 2.2:
            raise RuntimeError(
                f"measured odometry displacement {traveled:.3f} m outside diagnostic band [1.8, 2.2]"
            )
        return_path = out_dir / "terrain_drive.json"
        return_path.write_text(
            json.dumps(status, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        return return_path
    except Exception:
        if status["status"] != "preflight_failed":
            status["status"] = "failed"
        (out_dir / "terrain_drive.json").write_text(
            json.dumps(status, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        raise
    finally:
        if runner is not None:
            _stop_process(runner)
        if runner_log is not None:
            runner_log.close()
        node.moving = False
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "scenario",
        type=Path,
        help="Phase 2 YAML scenario used for the already-launched simulation",
    )
    parser.add_argument(
        "out_dir",
        type=Path,
        help="new directory for odom/IMU log and RGB/depth raw snapshots",
    )
    parser.add_argument(
        "--precheck-timeout-s", type=float, default=PRECHECK_TIMEOUT_WALL_S
    )
    args = parser.parse_args(argv)
    try:
        result = run(
            args.scenario, args.out_dir, precheck_timeout_s=args.precheck_timeout_s
        )
    except (OSError, RuntimeError, ValueError, TimeoutError) as exc:
        print(f"terrain-drive: error: {exc}", file=sys.stderr)
        return 2
    print(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
