"""Audit Gazebo GNSS conventions using timestamp-matched antenna positions."""

import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from pyproj import Geod
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import NavSatFix
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from experiments.phase26.session import SIM, db3_for_bag, deserialize_message
from experiments.phase27.replay import PhysicsPose


def audit(case):
    geod = Geod(ellps="WGS84")
    poses = PhysicsPose(case / "world/poses.csv", (0, 0), 0)
    database = db3_for_bag(case / "bag")
    with sqlite3.connect(database.as_uri() + "?mode=ro", uri=True) as db:

        def messages(topic, cls):
            for (raw,) in db.execute(
                "select data from messages join topics on topics.id=topic_id where name=? order by timestamp,messages.id",
                (topic,),
            ):
                yield deserialize_message(raw, cls)

        tf = Buffer()
        for message in messages("/tf_static", TFMessage):
            for transform in message.transforms:
                tf.set_transform_static(transform, "bag")
        gps = []
        truth = []
        statuses = set()
        frame_ids = set()
        stamps = []
        for fix in messages(SIM["gnss_fix"], NavSatFix):
            stamp = fix.header.stamp.sec * 10**9 + fix.header.stamp.nanosec
            pose = poses.at(stamp)
            if pose is None:
                continue
            t = tf.lookup_transform(
                "base_link", fix.header.frame_id, Time()
            ).transform.translation
            _, v = pose
            antenna = v[:3] + Rotation.from_quat(v[3:7]).apply([t.x, t.y, t.z])
            az, _, dist = geod.inv(-5.57, 42.6, fix.longitude, fix.latitude)
            yaw = np.deg2rad(az)
            gps.append([dist * np.sin(yaw), dist * np.cos(yaw)])
            truth.append(antenna[:2])
            statuses.add(fix.status.status)
            frame_ids.add(fix.header.frame_id)
            stamps.append(stamp)
    gps, world = np.asarray(gps), np.asarray(truth)
    if len(gps) < 2:
        raise ValueError("Not enough timestamp-matched fixes")
    return dict(
        samples=len(gps),
        fix_status=sorted(statuses),
        frames=sorted(frame_ids),
        stamps_strictly_increasing=all(b > a for a, b in zip(stamps, stamps[1:])),
        world_displacement_m=(world[-1] - world[0]).tolist(),
        gps_displacement_m=(gps[-1] - gps[0]).tolist(),
        identity_rmse_m=float(np.sqrt(np.mean(np.sum((world - gps) ** 2, axis=1)))),
        reversed_rmse_m=float(np.sqrt(np.mean(np.sum((world + gps) ** 2, axis=1)))),
    )


if __name__ == "__main__":
    print(json.dumps({Path(p).name: audit(Path(p)) for p in sys.argv[1:]}, indent=2))
