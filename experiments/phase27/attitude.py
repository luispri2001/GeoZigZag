"""Audit relative IMU heading and the clocks against physics."""

import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu

from experiments.phase26.session import SIM, db3_for_bag, deserialize_message
from experiments.phase27.replay import PhysicsPose


def audit(case):
    poses = PhysicsPose(case / "world/poses.csv", (0, 0), 0)
    with sqlite3.connect(
        db3_for_bag(case / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:

        def messages(topic, cls):
            for receive, raw in db.execute(
                "select timestamp,data from messages join topics on topics.id=topic_id where name=? order by timestamp,messages.id",
                (topic,),
            ):
                yield receive, deserialize_message(raw, cls)

        clock = [
            m.clock.sec * 10**9 + m.clock.nanosec for _, m in messages("/clock", Clock)
        ]
        refs = []
        readings = []
        for _, imu in messages(SIM["imu"], Imu):
            sample = poses.at(imu.header.stamp.sec * 10**9 + imu.header.stamp.nanosec)
            if sample is None or imu.orientation_covariance[0] == -1:
                continue
            q = imu.orientation
            refs.append(Rotation.from_quat(sample[1][3:7]).as_euler("ZYX")[0])
            readings.append(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("ZYX")[0])
    errors = np.rad2deg(np.unwrap(readings) - readings[0] - np.unwrap(refs) + refs[0])
    return dict(
        clock_samples=len(clock),
        clock_step_back=sum(b < a for a, b in zip(clock, clock[1:])),
        matched_imu=len(errors),
        initial_heading_offset_deg=float(np.rad2deg(readings[0] - refs[0])),
        median_absolute_deg=float(np.median(abs(errors))),
        max_absolute_deg=float(np.max(abs(errors))),
    )


if __name__ == "__main__":
    print(json.dumps({Path(p).name: audit(Path(p)) for p in sys.argv[1:]}, indent=2))
