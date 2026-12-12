"""Configure the generated Wildboar simulation URDF and its sensor outputs."""

from __future__ import annotations

from array import array
import math
import xml.etree.ElementTree as ET

from .scenario import CameraConfig, NoiseConfig


DEFAULT_SIM_DOMAIN_ID = 220
MAX_ROS_DOMAIN_ID = 232
# The Wildboar wheel axle is 0.125 m below base_link and its radius is 0.08255 m.
WILDBOAR_GROUNDED_BASE_HEIGHT_M = 0.20755
RAW_DEPTH_TOPIC = "_geozigzag/depth_raw"
RAW_POINT_CLOUD_TOPIC = "_geozigzag/points_raw"


def validate_domain_id(sim_domain_id: int, physical_domain_id: int | None) -> None:
    """Check ROS domain bounds and reject the configured physical robot domain."""
    for setting, value in (
        ("ros_domain_id", sim_domain_id), ("physical_domain_id", physical_domain_id),
    ):
        if setting == "physical_domain_id" and value is None:
            continue
        if type(value) is not int or not 0 <= value <= MAX_ROS_DOMAIN_ID:
            raise ValueError(f"{setting} must be an integer in [0, {MAX_ROS_DOMAIN_ID}]")
    if sim_domain_id == physical_domain_id:
        raise ValueError(
            f"Simulation ROS domain {sim_domain_id} collides with the physical robot domain"
        )


def resolve_topic(namespace: str, topic: str) -> str:
    """Resolve a mapping topic using the namespace provided to ROS nodes."""
    if topic.startswith("/"):
        return topic
    return f"/{namespace.strip('/')}/{topic}"


def _required(element: ET.Element, path: str) -> ET.Element:
    child = element.find(path)
    if child is None:
        raise ValueError(f"Wildboar simulation description is missing {path}")
    return child


def _ensure(element: ET.Element, path: str) -> ET.Element:
    for name in path.split("/"):
        child = element.find(name)
        element = child if child is not None else ET.SubElement(element, name)
    return element


def _set(element: ET.Element, path: str, value: str | float | int) -> None:
    _ensure(element, path).text = str(value)


def _validate_frame(
    robot: ET.Element, frames: dict[str, str], key: str, expected: str | None
) -> None:
    if not expected or frames.get(key) != expected:
        raise ValueError(f"frames.{key} must match the Wildboar simulation frame {expected!r}")
    _required(robot, f"link[@name='{expected}']")


def _replace_remaps(plugin: ET.Element, rules: dict[str, str]) -> None:
    ros = _required(plugin, "ros")
    for remapping in ros.findall("remapping"):
        ros.remove(remapping)
    # The plugins' default QoS is sufficient for the mapped streams.
    qos = ros.find("qos")
    if qos is not None:
        ros.remove(qos)
    for source, topic in rules.items():
        ET.SubElement(ros, "remapping").text = f"{source}:={topic}"


def _gaussian_noise(parent: ET.Element, stddev: float, *, camera: bool = False) -> None:
    old_noise = parent.find("noise")
    if old_noise is not None:
        parent.remove(old_noise)
    noise = ET.SubElement(parent, "noise")
    noise_type = "gaussian" if stddev else "none"
    if camera:
        _set(noise, "type", noise_type)
    else:
        noise.set("type", noise_type)
    _set(noise, "mean", 0.0)
    _set(noise, "stddev", stddev)


def overlay_robot_description(description_xml: str, config: dict[str, object]) -> str:
    """Apply scenario camera/noise settings and a topic/frame mapping to the stock rig.

    Pass camera and noise sections from ScenarioConfig as dictionaries, with the
    simulation namespace and mapping. Camera height applies to the grounded robot.
    """
    robot = ET.fromstring(description_xml)
    camera = CameraConfig(**config.get("camera", {}))
    noise = NoiseConfig(**config.get("noise", {}))
    camera_sensors_enabled = config.get("camera_sensors_enabled", True)
    if type(camera_sensors_enabled) is not bool:
        raise ValueError("camera_sensors_enabled must be a boolean")
    namespace = "/" + config["namespace"].strip("/")
    topics = config["mapping"]["topics"]
    frames = config["mapping"]["frames"]
    if camera_sensors_enabled:
        origin = _required(robot, "joint[@name='zed_camera_link_joint']/origin")
        x, y, _ = origin.attrib["xyz"].split()
        mount_z = camera.height_m - WILDBOAR_GROUNDED_BASE_HEIGHT_M
        origin.set("xyz", f"{x} {y} {mount_z:.12g}")
    else:
        parents = {child: parent for parent in robot.iter() for child in parent}
        for sensor in list(robot.findall(".//sensor")):
            if sensor.get("type") in {"camera", "depth"}:
                parents[sensor].remove(sensor)

    for plugin in robot.findall(".//plugin"):
        if not plugin.get("filename", "").startswith("libgazebo_ros_"):
            continue
        old_namespace = plugin.findtext("ros/namespace", "").strip("/")
        plugin_namespace = f"{namespace}/{old_namespace}" if old_namespace else namespace
        _set(plugin, "ros/namespace", plugin_namespace)
        time_parameter = ET.SubElement(
            _required(plugin, "ros"), "parameter", name="use_sim_time", type="bool"
        )
        time_parameter.text = "true"
        for remapping in plugin.findall("ros/remapping"):
            source, topic = remapping.text.split(":=", 1)
            if topic.startswith("/"):
                remapping.text = f"{source}:={namespace}{topic}"

    camera_sensors = (
        robot.findall(".//sensor[@type='camera']") + robot.findall(".//sensor[@type='depth']")
    )
    for sensor in camera_sensors:
        _set(sensor, "update_rate", camera.update_rate_hz)
        _set(sensor, "camera/horizontal_fov", camera.horizontal_fov_rad)
        _set(sensor, "camera/image/width", camera.width)
        _set(sensor, "camera/image/height", camera.height)
        _set(sensor, "camera/image/format", "R8G8B8")
        _set(sensor, "camera/clip/near", camera.near_clip_m)
        _set(sensor, "camera/clip/far", camera.far_clip_m)
        camera_sdf = _required(sensor, "camera")
        vertical_fov = camera_sdf.find("vertical_fov")
        if vertical_fov is not None:
            camera_sdf.remove(vertical_fov)  # Derived from aspect ratio and horizontal FOV.
        _gaussian_noise(camera_sdf, noise.rgb_stddev, camera=True)

    if camera_sensors_enabled:
        rgbd = _required(robot, ".//sensor[@name='zed_camera_sensor']/plugin")
        _validate_frame(robot, frames, "camera_optical", rgbd.findtext("frame_name"))
        _set(rgbd, "ros/namespace", namespace)
        camera_name = rgbd.findtext("camera_name")
        depth_topic = RAW_DEPTH_TOPIC if noise.depth_stddev_m else topics["depth"]
        cloud_topic = RAW_POINT_CLOUD_TOPIC if noise.depth_stddev_m else topics["point_cloud"]
        _replace_remaps(rgbd, {
            f"{camera_name}/image_raw": topics["rgb"],
            f"{camera_name}/camera_info": topics["camera_info"],
            f"{camera_name}/depth/image_raw": depth_topic,
            f"{camera_name}/depth/camera_info": topics["depth_camera_info"],
            f"{camera_name}/points": cloud_topic,
        })
        _set(rgbd, "min_depth", camera.near_clip_m)
        _set(rgbd, "max_depth", camera.far_clip_m)
        # Match the pixel centers used by the stock plugin's PointCloud2 projection.
        _set(rgbd, "cx", (camera.width - 1) / 2)
        _set(rgbd, "cy", (camera.height - 1) / 2)

    for imu in robot.findall(".//sensor[@type='imu']"):
        for channel, stddev in (
            ("angular_velocity", noise.imu_angular_velocity_stddev_rad_s),
            ("linear_acceleration", noise.imu_linear_acceleration_stddev_mps2),
        ):
            for axis in "xyz":
                _gaussian_noise(_ensure(imu, f"imu/{channel}/{axis}"), stddev)
        # SDFormat 9 has no orientation noise channel.
        for orientation in imu.findall("imu/orientation"):
            _required(imu, "imu").remove(orientation)
    imu_plugin = _required(robot, ".//sensor[@name='imu_sensor']/plugin")
    _validate_frame(robot, frames, "imu", imu_plugin.findtext("frame_name"))
    _replace_remaps(imu_plugin, {"~/out": topics["imu"]})

    antenna_link = "ublox_rtk_base_link"
    gps = _required(robot, f"gazebo[@reference='{antenna_link}']/sensor[@name='ublox_rtk_sensor']")
    _validate_frame(robot, frames, "gnss", antenna_link)
    gps_sdf = _required(gps, "gps")
    stock_velocity = gps_sdf.find("vertical_sensing")
    if stock_velocity is not None:
        gps_sdf.remove(stock_velocity)  # The SDFormat element is velocity_sensing.
    for channel, stddev in (
        ("position_sensing", noise.gnss_position_stddev_m),
        ("velocity_sensing", noise.gnss_velocity_stddev_mps),
    ):
        for axis in ("horizontal", "vertical"):
            _gaussian_noise(_ensure(gps_sdf, f"{channel}/{axis}"), stddev)
    gps_plugin = _required(gps, "plugin")
    _replace_remaps(gps_plugin, {"~/out": topics["gnss_fix"], "~/vel": topics["gnss_velocity"]})
    _set(gps_plugin, "frame_name", antenna_link)

    drive = _required(robot, ".//plugin[@name='differential_drive']")
    _validate_frame(robot, frames, "base", drive.findtext("robot_base_frame"))
    _set(drive, "odometry_frame", frames["odom"])
    _set(drive, "odometry_source", 0)  # Encoder odometry, independent of Gazebo model pose.
    # robot_state_publisher publishes the wheel transforms from joint_states.
    _set(drive, "publish_wheel_tf", "false")
    _replace_remaps(drive, {"cmd_vel": topics["cmd_vel"], "odom": topics["odometry"]})

    magnetometer = robot.find(".//plugin[@filename='libhector_gazebo_ros_magnetic.so']")
    if magnetometer is not None:
        _set(magnetometer, "topicName", f"{namespace}/zed/zed_node/imu/mag")
    return ET.tostring(robot, encoding="unicode")


def _noise_depth_values(depth, stddev_m, rng, limits):
    import numpy as np

    valid = np.isfinite(depth) & (depth > 0)
    original = depth[valid]
    perturbed = original + rng.normal(0.0, stddev_m, original.size)
    depth[valid] = np.clip(perturbed, *limits)
    return valid, depth[valid] / original


def add_depth_noise(
    data, width, height, step, is_bigendian, stddev_m, rng, *, limits=(0.0, math.inf)
):
    """Perturb finite depth values in meters while preserving the 32FC1 layout."""
    import numpy as np

    result = bytearray(data)
    depth = np.ndarray(
        (height, width), dtype=">f4" if is_bigendian else "<f4", buffer=result,
        strides=(step, 4),
    )
    _noise_depth_values(depth, stddev_m, rng, limits)
    return result


def add_point_cloud_noise(cloud, stddev_m, rng, *, limits=(0.0, math.inf)):
    """Perturb z along the same optical rays, keeping organized layout and color."""
    import numpy as np

    result = bytearray(cloud.data)
    offsets = {field.name: field.offset for field in cloud.fields}
    coords = [
        np.ndarray(
            (cloud.height, cloud.width), dtype=">f4" if cloud.is_bigendian else "<f4",
            buffer=result, offset=offsets[axis], strides=(cloud.row_step, cloud.point_step),
        )
        for axis in "xyz"
    ]
    x, y, depth = coords
    valid, scale = _noise_depth_values(depth, stddev_m, rng, limits)
    x[valid] *= scale
    y[valid] *= scale
    return result


def depth_noise_main() -> None:
    """Publish consistently perturbed image and cloud from the stock depth rig."""
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, PointCloud2

    rclpy.init()
    node = Node("depth_noise")
    try:
        seed = node.declare_parameter("seed", 7).value
        stddev = node.declare_parameter("stddev_m", 0.0).value
        limits = (
            node.declare_parameter("near_clip_m", 0.15).value,
            node.declare_parameter("far_clip_m", 15.0).value,
        )
        depth = node.create_publisher(Image, "depth", 5)
        cloud = node.create_publisher(PointCloud2, "points", 5)

        def frame_rng(msg):
            stamp = msg.header.stamp
            return np.random.default_rng([seed, stamp.sec, stamp.nanosec])

        def publish_depth(msg):
            msg.data = array("B", add_depth_noise(
                msg.data, msg.width, msg.height, msg.step, msg.is_bigendian,
                stddev, frame_rng(msg), limits=limits,
            ))
            depth.publish(msg)

        def publish_points(msg):
            perturbed = add_point_cloud_noise(msg, stddev, frame_rng(msg), limits=limits)
            msg.data = array("B", perturbed)
            cloud.publish(msg)

        node.create_subscription(Image, RAW_DEPTH_TOPIC, publish_depth, 5)
        node.create_subscription(PointCloud2, RAW_POINT_CLOUD_TOPIC, publish_points, 5)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
