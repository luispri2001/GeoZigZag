"""Start the Phase 2 field and Wildboar simulation in a dedicated local domain."""

from dataclasses import asdict, replace
import math
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from rclpy.validate_full_topic_name import validate_full_topic_name
from rclpy.validate_namespace import validate_namespace
import xacro
import yaml

from geozigzag_gazebo.description_overlay import (
    DEFAULT_SIM_DOMAIN_ID,
    RAW_DEPTH_TOPIC,
    RAW_POINT_CLOUD_TOPIC,
    WILDBOAR_GROUNDED_BASE_HEIGHT_M,
    overlay_robot_description,
    resolve_topic,
    validate_domain_id,
)
from geozigzag_gazebo.observations import load_observation_profile, select_initial_pose
from geozigzag_gazebo.scenario import (
    load_scenario_config,
    transform_field_pose,
    write_scenario_outputs,
)


def _gazebo_launch(gazebo_share, name, arguments=None):
    return GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / "launch" / f"{name}.launch.py")),
            launch_arguments=(arguments or {}).items(),
        ),
    ])


def _require_package(package):
    try:
        get_package_prefix(package)
    except PackageNotFoundError as exc:
        raise RuntimeError(
            f"Install the optional {package} package to enable this launch option"
        ) from exc


def _on_spawn_exit(event, _context):
    if event.returncode:
        return [Shutdown(reason=f"Wildboar spawn failed (exit code {event.returncode})")]
    return []


def _launch_setup(context):
    def value(argument):
        return LaunchConfiguration(argument).perform(context)

    physical = value("physical_domain_id")
    domain_id = int(value("ros_domain_id"))
    validate_domain_id(domain_id, int(physical) if physical else None)

    namespace = "/" + value("namespace").strip("/")
    if namespace == "/":
        raise ValueError("namespace must identify the simulated Wildboar")
    validate_namespace(namespace)
    mapping_path = Path(value("mapping")).resolve()
    mapping = yaml.safe_load(mapping_path.read_text(encoding="utf-8"))
    topics = mapping["topics"]
    resolved_topics = {resolve_topic(namespace, topic) for topic in topics.values()}
    for topic in resolved_topics:
        validate_full_topic_name(topic)
    for topic in (RAW_DEPTH_TOPIC, RAW_POINT_CLOUD_TOPIC):
        if resolve_topic(namespace, topic) in resolved_topics:
            raise ValueError(f"{topic} is reserved for the internal depth-noise adapter")

    scenario_path = Path(value("scenario")).resolve()
    scenario = load_scenario_config(scenario_path)
    profile_path = Path(profile_arg).resolve() if (profile_arg := value("profile")) else None
    profile = load_observation_profile(profile_path) if profile_path is not None else None
    pose_overrides = {
        parameter: float(override)
        for parameter in ("x_m", "y_m", "z_m", "yaw_deg")
        if (override := value(f"initial_{parameter}"))
    }
    pose = select_initial_pose(
        profile, scenario.robot_pose, value("observation_pose"), pose_overrides,
    )
    scenario = replace(scenario, robot_pose=pose)
    x, y, yaw = transform_field_pose(scenario, pose.x_m, pose.y_m, math.radians(pose.yaw_deg))
    z = WILDBOAR_GROUNDED_BASE_HEIGHT_M + pose.z_m

    teleop = value("teleop") == "true"
    camera_sensors_enabled = value("camera_sensors") == "true"
    rviz = value("rviz") == "true"
    if teleop:
        _require_package("teleop_twist_keyboard")
        if not shutil.which("x-terminal-emulator"):
            raise RuntimeError("The optional keyboard teleop launch requires x-terminal-emulator")
    if rviz:
        _require_package("rviz2")

    wildboar_share = Path(get_package_share_directory("wildboar_description"))
    gazebo_share = Path(get_package_share_directory("gazebo_ros"))
    stock = xacro.process_file(
        str(wildboar_share / "robots" / "wildboar.urdf.xacro"),
        mappings={"simulation": "true"},
    ).toxml()
    description = overlay_robot_description(
        stock, {
            **asdict(scenario), "namespace": namespace, "mapping": mapping,
            "camera_sensors_enabled": camera_sensors_enabled,
        }
    )
    import os
    output = Path(value("output_dir")).resolve()
    if os.getenv("GZZ3B_TRACK"):
        from experiments.phase3b.track import calibration_world
        world = calibration_world(Path(os.environ["GZZ3B_TRACK"]), output, domain_id, namespace,
                                  survey=os.getenv("GZZ3B_SURVEY") == "1")
        ground_truth = "isolated Phase 3B simulator"
    elif os.getenv("GZZ3_SCENE"):
        from experiments.phase3a.runtime import prepare
        world, ground_truth = prepare(scenario, output, domain_id, namespace)
    else:
        world, ground_truth = write_scenario_outputs(scenario, output)

    # Experimental simulator sidecar. Never published into ROS.
    from xml.etree import ElementTree as ET
    pose_plugin = os.getenv("GZZ_POSE_PLUGIN")
    if pose_plugin:
        if namespace != "/wildboar_sim" or domain_id != 221:
            raise ValueError("Pose sidecar requires the dedicated local simulation domain")
        tree = ET.parse(world)
        plugin = ET.SubElement(tree.getroot().find("world"), "plugin",
                               {"name": "phase27_pose_recorder", "filename": str(Path(pose_plugin).resolve(strict=True))})
        ET.SubElement(plugin, "output").text = str(world.parent / "poses.csv")
        tree.write(world, encoding="unicode")

    if os.getenv("GZZ3_SCENE") == "maize":
        from experiments.phase3a.runtime import seal_world
        seal_world(world, ground_truth)

    # gzserver is an ExecuteProcess in gazebo_ros, so provide its ROS parameters via a file.
    gazebo_parameters = TemporaryDirectory(prefix="geozigzag_gazebo_")
    gazebo_params_file = Path(gazebo_parameters.name) / "params.yaml"
    gazebo_params_file.write_text(
        "/**:\n  ros__parameters:\n    use_sim_time: true\n", encoding="utf-8"
    )

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace=namespace,
        parameters=[{"robot_description": ParameterValue(description, value_type=str)}],
        output="screen",
    )
    spawn = Node(
        package="gazebo_ros", executable="spawn_entity.py", namespace=namespace,
        arguments=[
            "-entity", namespace.strip("/").replace("/", "_"),
            "-topic", resolve_topic(namespace, "robot_description"),
            "-timeout", "60", "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw),
        ],
        output="screen",
    )
    actions = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", str(domain_id)),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        SetEnvironmentVariable("GAZEBO_MASTER_URI", f"http://127.0.0.1:{11345 + domain_id}"),
        SetParameter(name="use_sim_time", value=True),
        LogInfo(msg=f"Simulation ROS domain {domain_id}. Ground truth: {ground_truth}"),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _context: gazebo_parameters.cleanup()),
        ])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=_on_spawn_exit)),
        _gazebo_launch(gazebo_share, "gzserver", {
            "world": str(world), "seed": str(scenario.seed), "server_required": "true",
            "params_file": str(gazebo_params_file), "record": "false", "profile": "",
        }),
        rsp,
        spawn,
    ]
    if profile_path is not None:
        actions.append(Node(
            package="geozigzag_gazebo", executable="observation_runner", namespace=namespace,
            parameters=[{
                "profile_path": str(profile_path),
                "scenario_path": str(scenario_path),
                "mapping_path": str(mapping_path),
                "initial_world_yaw_rad": yaw,
                "use_sim_time": True,
            }],
            output="screen",
        ))
    if camera_sensors_enabled and scenario.noise.depth_stddev_m:
        actions.append(Node(
            package="geozigzag_gazebo", executable="depth_noise", namespace=namespace,
            remappings=[("depth", topics["depth"]), ("points", topics["point_cloud"])],
            parameters=[{
                "seed": scenario.seed,
                "stddev_m": float(scenario.noise.depth_stddev_m),
                "near_clip_m": float(scenario.camera.near_clip_m),
                "far_clip_m": float(scenario.camera.far_clip_m),
            }],
            output="screen",
        ))
    if value("gui") == "true":
        actions.append(_gazebo_launch(gazebo_share, "gzclient"))
    if teleop:
        actions.append(Node(
            package="teleop_twist_keyboard", executable="teleop_twist_keyboard",
            namespace=namespace,
            prefix="x-terminal-emulator -e", remappings=[("cmd_vel", topics["cmd_vel"])],
            output="screen",
        ))
    if rviz:
        actions.append(Node(
            package="rviz2", executable="rviz2", namespace=namespace,
            arguments=["-f", mapping["frames"]["odom"]], output="screen",
        ))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("geozigzag_gazebo"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "scenario", default_value=str(share / "config/scenarios/baseline.yaml"),
            description="Scenario YAML path.",
        ),
        DeclareLaunchArgument(
            "mapping", default_value=str(share / "config/mappings/simulation.yaml"),
            description="Simulation topic and frame mapping YAML path.",
        ),
        DeclareLaunchArgument("output_dir", default_value="outputs/phase2_datasets/manual",
                              description="Directory for generated world and ground-truth JSON."),
        DeclareLaunchArgument("ros_domain_id", default_value=str(DEFAULT_SIM_DOMAIN_ID),
                              description="Dedicated, localhost-only simulation ROS domain."),
        DeclareLaunchArgument("physical_domain_id", default_value="",
                              description="Audited physical ROS domain to reject, when known."),
        DeclareLaunchArgument("namespace", default_value="wildboar_sim",
                              description="ROS namespace for simulation nodes and mapped topics."),
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"],
                              description="Open the Gazebo client."),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"],
                              description="Open the optional RViz client."),
        DeclareLaunchArgument("teleop", default_value="false", choices=["true", "false"],
                              description="Open the optional keyboard teleop in a terminal."),
        DeclareLaunchArgument(
            "camera_sensors", default_value="true", choices=["true", "false"],
            description="Enable RGB and depth camera sensors.",
        ),
        DeclareLaunchArgument(
            "initial_x_m", default_value="", description="Override field-local x in meters.",
        ),
        DeclareLaunchArgument(
            "initial_y_m", default_value="", description="Override field-local y in meters.",
        ),
        DeclareLaunchArgument(
            "initial_z_m", default_value="",
            description="Extra spawn height in meters. Camera height applies after settling.",
        ),
        DeclareLaunchArgument(
            "initial_yaw_deg", default_value="",
            description="Override yaw relative to the field heading in degrees.",
        ),
        DeclareLaunchArgument(
            "profile", default_value="", description="Observation profile YAML path.",
        ),
        DeclareLaunchArgument(
            "observation_pose", default_value="", description="Named initial pose in the profile.",
        ),
        DeclareLaunchArgument("record", default_value="false", choices=["true", "false"],
                              description="Reserved rosbag recording option."),
        OpaqueFunction(function=_launch_setup),
    ])
