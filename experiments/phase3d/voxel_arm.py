"""Generate an inactive, simulation-only Nav2 VoxelLayer experiment configuration.

This module never launches ROS, publishes commands or arms a robot. The output
must remain offline until a supervised stop and sensor-health interlock exist.
The generated copy enables the layer only in that copy. Nothing installs or
loads it. The stock simulation mapping specifies the cloud topic and optical
frame. Verify the actual PointCloud2 header, rate, valid returns and TF at
measurement time before any supervised trial.

Marking inserts valid returns within the configured height and range bounds.
Raytracing clears observed free rays only. Occluded plants and missing returns
can leave stale marks, while noisy returns can clear or mark incorrectly.
Inflation may block a narrow aisle. The layer cannot establish that an aisle
is traversable or that a stop command reached the base.

An observation buffer becoming stale is not a guaranteed emergency stop.
Cloud loss, TF loss, invalid points and stalled costmaps require an independent
supervisor that inhibits motion and verifies stopping. Validate this with
bounded tests before enabling the arm. Range and height values are proposed
simulation parameters and require measurement against the camera and field.
"""
import argparse
from contextlib import closing
from copy import deepcopy
import json
from pathlib import Path
import sqlite3

import yaml

CLOUD_TOPIC = "/wildboar_sim/camera/points"
CLOUD_FRAME = "zed_camera_depth_optical_frame"


def make_config(original):
    """Return a separate experimental copy. Reject unexpected base configurations."""
    config = deepcopy(original)
    for side in ("local_costmap", "global_costmap"):
        params = config[side][side]["ros__parameters"]
        if params.get("use_sim_time") is not True:
            raise ValueError(f"{side}: simulation time is required")
        if params.get("robot_base_frame") != "base_link":
            raise ValueError(f"{side}: unexpected robot base frame")
        if params.get("plugins") != ["inflation_layer"] or "voxel_layer" in params:
            raise ValueError(f"{side}: expected inflation-only baseline")
        params["plugins"] = ["voxel_layer", "inflation_layer"]
        params["voxel_layer"] = {
            "plugin": "nav2_costmap_2d::VoxelLayer",
            "enabled": True,
            "publish_voxel_map": False,
            "origin_z": 0.0,
            "z_resolution": 0.10,
            "z_voxels": 16,
            "max_obstacle_height": 1.5,
            "mark_threshold": 0,
            "unknown_threshold": 15,
            "observation_sources": "depth",
            "depth": {
                "topic": CLOUD_TOPIC,
                "sensor_frame": CLOUD_FRAME,
                "data_type": "PointCloud2",
                "marking": True,
                "clearing": True,
                "min_obstacle_height": 0.08,
                "max_obstacle_height": 1.5,
                "obstacle_min_range": 0.15,
                "obstacle_max_range": 3.0,
                "raytrace_min_range": 0.15,
                "raytrace_max_range": 3.5,
                "observation_persistence": 0.0,
                "expected_update_rate": 0.5,
            },
        }
    return config


def inspect_bag(db):
    """Inspect recorded TF and cloud headers without opening a ROS graph."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage

    edges = set()
    frames = set()
    count = 0
    with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
        for topic_id, name, kind in conn.execute(
            "select id,name,type from topics where name in ('/tf_static', ?)", (CLOUD_TOPIC,)
        ):
            if name == "/tf_static":
                if kind != "tf2_msgs/msg/TFMessage":
                    raise ValueError("Unexpected static TF type")
                for (blob,) in conn.execute("select data from messages where topic_id=?", (topic_id,)):
                    edges.update((t.header.frame_id, t.child_frame_id)
                                 for t in deserialize_message(blob, TFMessage).transforms)
            else:
                if kind != "sensor_msgs/msg/PointCloud2":
                    raise ValueError("Unexpected cloud type")
                for (blob,) in conn.execute("select data from messages where topic_id=?", (topic_id,)):
                    frames.add(deserialize_message(blob, PointCloud2).header.frame_id)
                    count += 1
    reachable = {"base_link"}
    while True:
        expanded = reachable | {b for a, b in edges if a in reachable} | {a for a, b in edges if b in reachable}
        if expanded == reachable:
            break
        reachable = expanded
    return dict(expected_topic=CLOUD_TOPIC, expected_frame=CLOUD_FRAME,
                static_tf_connected=CLOUD_FRAME in reachable,
                cloud_messages=count, observed_cloud_frames=sorted(frames),
                cloud_frame_verified=(frames == {CLOUD_FRAME}) if count else None,
                note="Static TF connectivity does not establish cloud publication or freshness.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--inspect-bag", type=Path)
    args = parser.parse_args()
    if args.baseline.resolve() == args.output.resolve():
        parser.error("Output must differ from baseline")
    config = make_config(yaml.safe_load(args.baseline.read_text()))
    with args.output.open("x", encoding="utf-8") as f:
        yaml.safe_dump(config, f, sort_keys=False)
    if args.inspect_bag:
        print(json.dumps(inspect_bag(args.inspect_bag), indent=2))
    print("Experimental configuration written; navigation remains unarmed.")


if __name__ == "__main__":
    main()
