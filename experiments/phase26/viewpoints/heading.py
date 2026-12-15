"""Cross-check encoder and IMU heading changes after fitting."""

import json
import math
from pathlib import Path
import sqlite3
import sys

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from experiments.phase26.session import SIM, db3_for_bag, deserialize_message


def yaw(q):
    return math.degrees(
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    )


def heading(dataset):
    changes = {}
    with sqlite3.connect(
        db3_for_bag(dataset / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:
        for role, cls in (("odom", Odometry), ("imu", Imu)):
            headings = []
            for order in ("asc", "desc"):
                (payload,) = db.execute(
                    f"select data from messages join topics on topics.id=topic_id where name=? order by timestamp {order},messages.id {order} limit 1",
                    (SIM[role],),
                ).fetchone()
                msg = deserialize_message(payload, cls)
                headings.append(
                    yaw(msg.orientation if role == "imu" else msg.pose.pose.orientation)
                )
            changes[role] = (headings[1] - headings[0] + 180) % 360 - 180
    changes["relative_disagreement_deg"] = (
        changes["odom"] - changes["imu"] + 180
    ) % 360 - 180
    return changes


if __name__ == "__main__":
    print(json.dumps({Path(p).name: heading(Path(p)) for p in sys.argv[1:]}, indent=2))
