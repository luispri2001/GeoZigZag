"""Sensor-only perimeter data reduction. Input windows are simulation-clock ns."""
import bisect
import hashlib
import json
import math
from pathlib import Path
import re
import sqlite3
import sys

import numpy as np
from pyproj import Geod
from shapely.geometry import Polygon

GEOD = Geod(ellps="WGS84")


def local_boundary(corners, origin, yaw):
    if len(corners) != 4 or not Polygon(corners).is_valid or Polygon(corners).area < 1:
        raise ValueError("Four ordered measured corners required")
    c, s = math.cos(yaw), math.sin(yaw)
    return ((np.asarray(corners) - origin) @ np.array([[c, -s], [s, c]])).tolist()


def samples(path):
    from experiments.phase26.session import SIM, db3_for_bag, deserialize_message
    from sensor_msgs.msg import NavSatFix, Imu
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer
    from rclpy.time import Time
    from scipy.spatial.transform import Rotation
    from experiments.phase23_minimum_acquisition.run import rotation, stamp

    with sqlite3.connect(db3_for_bag(path).as_uri() + "?mode=ro", uri=True) as db:
        def read(topic, cls):
            for raw, in db.execute("SELECT data FROM messages JOIN topics ON topic_id=topics.id "
                                   "WHERE name=? ORDER BY timestamp,messages.id", (topic,)):
                yield deserialize_message(raw, cls)
        tf = Buffer()
        for message in read("/tf_static", TFMessage):
            for edge in message.transforms:
                tf.set_transform_static(edge, "bag")
        mount = rotation(tf.lookup_transform("base_link", "imu_link", Time()).transform)
        imu = [(stamp(msg), rotation(msg) @ mount.T) for msg in read(SIM["imu"], Imu)
               if msg.header.frame_id == "imu_link" and msg.orientation_covariance[0] != -1]
        times = [s for s, _ in imu]
        result = []
        for fix in read(SIM["gnss_fix"], NavSatFix):
            t = stamp(fix)
            i = bisect.bisect_right(times, t) - 1
            if fix.status.status < 0 or i < 0 or t-times[i] > 60000000:
                continue
            if result and t <= result[-1]["stamp_ns"]:
                raise ValueError("Nonmonotonic fixes")
            if fix.header.frame_id != "ublox_rtk_base_link":
                raise ValueError("Unexpected antenna frame")
            offset = tf.lookup_transform("base_link", fix.header.frame_id, Time()).transform.translation
            rot = imu[i][1]
            lever = rot @ [offset.x, offset.y, offset.z]
            lon, lat, _ = GEOD.fwd(fix.longitude, fix.latitude,
                                   math.degrees(math.atan2(-lever[0], -lever[1])),
                                   math.hypot(*lever[:2]))
            result.append(dict(stamp_ns=t, raw_lat_lon=[fix.latitude, fix.longitude],
                               base_lat_lon=[lat, lon], yaw_rad=math.atan2(rot[1,0], rot[0,0]),
                               status=int(fix.status.status), covariance=list(fix.position_covariance),
                               covariance_type=int(fix.position_covariance_type)))
    if not result:
        raise ValueError("No valid antenna and IMU pairs")
    return result


def summarize(rows, anchor):
    if len(rows) < 3:
        raise ValueError("Insufficient stopped fixes")
    points = []
    for row in rows:
        az, _, d = GEOD.inv(*anchor[::-1], *row["base_lat_lon"][::-1])
        a = math.radians(az)
        points.append([d * math.sin(a), d * math.cos(a)])
    center = np.mean(points, axis=0)
    scatter = float(np.max(np.linalg.norm(points-center, axis=1)))
    if scatter > .02:
        raise ValueError("Unstable stationary fix window")
    yaw = float(np.angle(np.mean(np.exp(1j*np.array([r["yaw_rad"] for r in rows])))))
    return dict(enu_m=center.tolist(), yaw_rad=yaw, max_scatter_m=scatter, fixes=rows)


def reduce_boundary(perimeter, survey, output):
    fixes = samples(perimeter/"bag")
    starts = re.findall(r"Observation marker (\d+) corner_([1-4])", (perimeter/"drive.log").read_text())
    if [n for _, n in starts] != list("1234"):
        raise ValueError("Missing or repeated corner events")
    survey_fixes = samples(survey/"bag")
    anchor = survey_fixes[0]["base_lat_lon"]
    initial = summarize([r for r in survey_fixes if r["stamp_ns"]-survey_fixes[0]["stamp_ns"] < 800000000], anchor)
    corners = [summarize([r for r in fixes if 400000000 <= r["stamp_ns"]-int(t) < 1800000000], anchor)
               for t, _ in starts]
    evidence = dict(origin_lat_lon=anchor, initial=initial, corners=corners)
    raw = json.dumps(evidence, allow_nan=False, indent=2).encode()
    boundary = dict(schema_version="1.0", frame_id="odom", units="m", source="measured_four_corner_fixes",
                    corner_fixes_sha256=hashlib.sha256(raw).hexdigest(),
                    vertices_xy_m=local_boundary([c["enu_m"] for c in corners], initial["enu_m"], initial["yaw_rad"]))
    output.mkdir()
    (output/"corner_fixes.json").write_bytes(raw)
    (output/"boundary.json").write_text(json.dumps(boundary, allow_nan=False, indent=2))


if __name__ == "__main__":
    reduce_boundary(*map(lambda p: Path(p).resolve(), sys.argv[1:]))
