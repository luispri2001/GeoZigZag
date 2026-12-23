"""Launch stock robot_localization (EKF + navsat_transform) and Nav2 for GPS mission execution.

Research simulation profile. Both costmaps lack obstacle sources. Changing the
clock and namespace alone does not qualify this launch for physical deployment.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_share = get_package_share_directory("geozigzag_gazebo")
    default_params = os.path.join(pkg_share, "config", "nav2", "phase3c_nav2.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    odom_topic = LaunchConfiguration("odom_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    gnss_topic = LaunchConfiguration("gnss_topic")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    autostart = LaunchConfiguration("autostart")

    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            "use_sim_time": use_sim_time,
            "odom0": odom_topic,
            "imu0": imu_topic,
            "autostart": autostart,
        },
        convert_types=True,
    )

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            DeclareLaunchArgument("use_sim_time", default_value="True"),
            DeclareLaunchArgument("params_file", default_value=default_params),
            DeclareLaunchArgument("odom_topic", default_value="/wildboar_sim/odom"),
            DeclareLaunchArgument("imu_topic", default_value="/wildboar_sim/imu/data"),
            DeclareLaunchArgument("gnss_topic", default_value="/wildboar_sim/gnss/fix"),
            DeclareLaunchArgument("cmd_vel_topic", default_value="/wildboar_sim/cmd_vel"),
            DeclareLaunchArgument("autostart", default_value="True"),
            # 1. Global map EKF fusing wheel linear velocity + IMU ENU yaw + GPS XY
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_map_filter_node",
                output="screen",
                parameters=[configured_params],
                remappings=[
                    ("odometry/filtered", "/global_odom"),
                    ("accel/filtered", "/global_accel"),
                    ("set_pose", "/ekf_map/set_pose"),
                ],
            ),
            # 2. WGS84 <-> map ENU transform node + /fromLL service
            Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform",
                output="screen",
                parameters=[configured_params],
                remappings=[
                    ("imu", imu_topic),
                    ("gps/fix", gnss_topic),
                    ("odometry/filtered", "/global_odom"),
                    ("odometry/gps", "/gps_odom"),
                    ("gps/filtered", "/gps/filtered"),
                ],
            ),
            # 3. Stock Nav2 navigation servers
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[configured_params],
                remappings=[("cmd_vel", "/cmd_vel_nav")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[configured_params],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[configured_params],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[configured_params],
                remappings=[("cmd_vel", "/cmd_vel_nav")],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[configured_params],
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[configured_params],
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=[configured_params],
                remappings=[
                    ("cmd_vel", "/cmd_vel_nav"),
                    ("cmd_vel_smoothed", cmd_vel_topic),
                ],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": lifecycle_nodes},
                    {"bond_timeout": 10.0},
                ],
            ),
        ]
    )
