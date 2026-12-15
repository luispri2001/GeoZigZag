"""Evaluate the original nominal capture after freezing the estimator output."""

import json
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from rclpy.serialization import deserialize_message

from experiments.phase26.session import SIM, db3_for_bag

root = Path(sys.argv[1])
case = root / "nominal"
truth = json.loads((case / "world/ground_truth.json").read_text())
model = json.loads((case / "reference.json").read_text())["geometry"]["geometry_model"]
ys = np.array([r["start"]["field_m"][1] for r in truth["rows"]])
spawn = truth["parameters"]["robot_pose"]
pts = np.concatenate(
    [
        np.array(record["points_odom_xyz_m"])[:, :2]
        for line in (case / "frames.jsonl").open()
        for record in json.loads(line)["points"]
    ]
)
pts += np.array([spawn["x_m"], spawn["y_m"]])
idx = np.argmin(abs(pts[:, 1, None] - ys), axis=1)
diagnostic = []
for i, y in enumerate(ys):
    data = pts[(idx == i) & (abs(pts[:, 1] - y) < 0.25) & (abs(pts[:, 0]) <= 5.0)]
    p = np.polyfit(data[:, 0], data[:, 1] - y, 1)
    diagnostic.append(
        dict(
            wall=i + 1,
            points=len(data),
            along_span_m=float(np.ptp(data[:, 0])),
            point_yaw_deg=math.degrees(math.atan(p[0])),
            median_y_bias_m=float(np.median(data[:, 1] - y)),
        )
    )
angle = 90 - model["row_direction_deg"]
x, y = model["row_anchor_xy_odom_m"]
field_x = x + spawn["x_m"]
at_observation = y + spawn["y_m"] - 0.5
swing = -field_x * math.tan(math.radians(angle))


def messages(db, name, cls):
    for (raw,) in db.execute(
        "select data from messages where topic_id=(select id from topics where name=?) order by timestamp,id",
        (name,),
    ):
        msg = deserialize_message(raw, cls)
        stamp = msg.header.stamp
        yield stamp.sec + stamp.nanosec / 1e9, msg


with sqlite3.connect(db3_for_bag(case / "bag").as_uri() + "?mode=ro", uri=True) as db:
    fixes = list(messages(db, SIM["gnss_fix"], NavSatFix))
    poses = list(messages(db, SIM["odom"], Odometry))
times = np.array([t for t, _ in poses])
xy = np.array([[m.pose.pose.position.x, m.pose.pose.position.y] for _, m in poses])
fixes = [(t, m) for t, m in fixes if times[0] <= t <= times[-1]]
fix_times = [t for t, _ in fixes]
ref = fixes[0][1]
scale = 6378137 * math.pi / 180
gnss = np.array(
    [
        [
            (m.longitude - ref.longitude)
            * scale
            * math.cos(math.radians(ref.latitude)),
            (m.latitude - ref.latitude) * scale,
        ]
        for _, m in fixes
    ]
)
odom = np.column_stack([np.interp(fix_times, times, xy[:, i]) for i in (0, 1)])
drift = odom - odom[0] - gnss
result = dict(
    point_audit=diagnostic,
    model_direction_deg=model["row_direction_deg"],
    anchor_observed_station_field_x_m=field_x,
    anchor_error_at_observed_station_m=at_observation,
    angle_extrapolation_to_field_center_m=swing,
    anchor_at_field_center_m=at_observation + swing,
    simulated_gnss_displacement_check=dict(
        samples=len(drift),
        odom_end_displacement_m=(odom[-1] - odom[0]).tolist(),
        gnss_end_displacement_m=gnss[-1].tolist(),
        median_abs_m=np.median(abs(drift), axis=0).tolist(),
        max_abs_m=np.max(abs(drift), axis=0).tolist(),
        final_m=drift[-1].tolist(),
        limitation="Antenna displaced from body; only relative motion, straight run, no fitted transform.",
    ),
)
print(json.dumps(result, indent=2))
