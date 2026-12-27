"""Opt-in rosbag2 capture for the isolated Phase 3C runner. Never publishes motion."""

import hashlib
import json
import os
from pathlib import Path
import subprocess

TOPICS = {
    "/local_costmap/costmap_raw": "nav2_msgs/msg/Costmap",
    "/clock": "rosgraph_msgs/msg/Clock",
    "/plan": "nav_msgs/msg/Path",
    "/received_global_plan": "nav_msgs/msg/Path",
    "/lookahead_collision_arc": "nav_msgs/msg/Path",
    "/lookahead_point": "geometry_msgs/msg/PointStamped",
    "/global_odom": "nav_msgs/msg/Odometry",
    "/wildboar_sim/odom": "nav_msgs/msg/Odometry",
    "/wildboar_sim/imu/data": "sensor_msgs/msg/Imu",
    "/wildboar_sim/gnss/fix": "sensor_msgs/msg/NavSatFix",
    "/cmd_vel_nav": "geometry_msgs/msg/Twist",
    "/wildboar_sim/cmd_vel": "geometry_msgs/msg/Twist",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    **{
        f"/{side}_costmap/{name}": kind
        for side in ("local", "global")
        for name, kind in (
            ("published_footprint", "geometry_msgs/msg/PolygonStamped"),
            ("costmap", "nav_msgs/msg/OccupancyGrid"),
            ("costmap_updates", "map_msgs/msg/OccupancyGridUpdate"),
        )
    },
}


def record_args(bag):
    return [
        "ros2",
        "bag",
        "record",
        "--use-sim-time",
        "-s",
        "sqlite3",
        "-o",
        str(bag),
        *TOPICS,
    ]


def capture(run, sim_base, spacing):
    folder = run / "navigation"
    folder.mkdir()
    args = record_args(folder / "bag")
    installed = sim_base / "install/geozigzag_gazebo/share/geozigzag_gazebo"
    files = [
        run / "phase3c_nav2.yaml" if (run / "phase3c_nav2.yaml").exists() else installed / "config/nav2/phase3c_nav2.yaml",
        installed / "launch/phase3c_nav2.launch.py",
        run / "spawn_sim_only.yaml",
        next(run.glob("studio_sessions/*/mission/waypoints.yaml")),
        Path(__file__).with_name("jabali_collision.json"),
    ]
    hashes = {}
    for path in files:
        data = path.read_bytes()
        (folder / path.name).write_bytes(data)
        hashes[path.name] = hashlib.sha256(data).hexdigest()
    env = dict(
        HOME=os.environ["HOME"],
        USER=os.environ["USER"],
        PATH="/usr/bin:/bin",
        LANG="C.UTF-8",
        ROS_DOMAIN_ID="221",
        ROS_LOCALHOST_ONLY="1",
        ROS_LOG_DIR=str(run / "log"),
    )
    command = [
        "bash",
        "-c",
        'source /opt/ros/humble/setup.bash && exec "$@"',
        "record",
        *args,
    ]
    meta = dict(
        command=command,
        domain=221,
        localhost=True,
        sha256=hashes,
        min_spacing_m=spacing,
        commit=subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, cwd=Path(__file__).parent
        ).strip(),
        topics=TOPICS,
    )
    (folder / "capture.json").write_text(json.dumps(meta, indent=2))
    with (folder / "record.log").open("x") as log:
        return subprocess.Popen(
            command,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
