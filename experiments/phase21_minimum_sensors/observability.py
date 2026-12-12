"""Audit direct RTK pose support and calibrated monocular plane assumptions."""
from bisect import bisect_left
from collections import Counter
import hashlib
import math
from pathlib import Path
import sqlite3
import struct
import sys
import time

import cv2
import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from geozigzag.phase2_gnss_quality import analyze_bag_gnss_quality
from geozigzag.phase2_gnss_trajectory import resolve_antenna_lever_arm_from_bag
from run import BAGS, TOPICS, save
import json


def timestamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def cdr_time(raw):
    assert raw[:2] == b"\0\1"
    sec, ns = struct.unpack_from("<iI", raw, 4)
    return sec * 10**9 + ns


def query(db, topic, column="data"):
    assert column in {"data", "substr(data,1,12)"}
    return db.execute(f"select {column} from messages join topics on topics.id=messages.topic_id "
                      "where topics.name=? order by timestamp,messages.id", (topic,))


def quat(q):
    return [q.x, q.y, q.z, q.w]


def coverage(epochs, stamps, max_gap_ns):
    times = sorted(set(epochs))
    supported = 0
    for ns in stamps:
        k = bisect_left(times, ns)
        if k < len(times) and (times[k] == ns or (k > 0 and times[k] - times[k - 1] <= max_gap_ns)):
            supported += 1
    return supported


def audit(bag, dest, rgb_image_index=0.25):
    start = time.perf_counter()
    orig = next(bag.glob("*.db3"))
    db = sqlite3.connect(orig.as_uri() + "?mode=ro", uri=True)
    metadata = hashlib.sha256((bag / "metadata.yaml").read_bytes()).hexdigest()
    with orig.open("rb") as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    depths = sorted({cdr_time(raw) for raw, in query(db, TOPICS["depth"], "substr(data,1,12)")})
    quality, epochs = analyze_bag_gnss_quality(bag, config={"topics": TOPICS})
    fixed = [e for e in epochs if e["accepted"] and e["tier"] == "rtk_fixed"]
    heading = [e for e in fixed if e["valid_vehicle_heading_deg_cw_north"] is not None]
    imu = {}
    imu_frames = Counter()
    for raw, in query(db, TOPICS["imu"]):
        m = deserialize_message(raw, Imu)
        q = np.array(quat(m.orientation))
        if m.orientation_covariance[0] != -1 and np.isfinite(q).all() and np.linalg.norm(q) > 0:
            imu[timestamp(m)] = q
            imu_frames[m.header.frame_id] += 1
    edges = Counter()
    tf = Buffer(cache_time=Duration(seconds=3600))
    for label, fn in (("tf", tf.set_transform), ("tf_static", tf.set_transform_static)):
        for raw, in query(db, TOPICS[label]):
            for tr in deserialize_message(raw, TFMessage).transforms:
                edges[label + " " + tr.header.frame_id + " -> " + tr.child_frame_id] += 1
                fn(tr, "offline")
    lever = resolve_antenna_lever_arm_from_bag(bag)
    rgb_stamps = sorted({cdr_time(raw) for raw, in query(db, TOPICS["rgb"], "substr(data,1,12)")})
    target = rgb_stamps[round(rgb_image_index * (len(rgb_stamps) - 1))]
    raw = next(raw for raw, in query(db, TOPICS["rgb"]) if cdr_time(raw) == target)
    rgb = deserialize_message(raw, Image)
    assert rgb.encoding in {"bgra8", "rgba8", "bgr8", "rgb8"}
    channels = 4 if len(rgb.encoding) == 5 else 3
    # ROS encoding strings have a numeric suffix (for example bgra8).
    img = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.step)[:, :rgb.width * channels]
    img = img.reshape(rgb.height, rgb.width, channels)
    conversions = {"bgra8": cv2.COLOR_BGRA2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "rgb8": cv2.COLOR_RGB2BGR}
    if rgb.encoding in conversions:
        img = cv2.cvtColor(img, conversions[rgb.encoding])
    info = next(deserialize_message(raw, CameraInfo) for raw, in query(db, TOPICS["rgb_info"])
                if cdr_time(raw) == target)
    tr = tf.lookup_transform("odom", rgb.header.frame_id, Time(nanoseconds=target)).transform
    p = tr.translation
    name = bag.name
    assert cv2.imwrite(str(dest / (name + "-rgb.png")), img)
    e_times = sorted({e["timestamp_ns"] for e in fixed})
    save(dest / (name + ".json"), {
        "source_db3_sha256": digest.hexdigest(), "source_metadata_sha256": metadata,
        "recorded_depth_frames": len(depths), "imu_orientation_samples": len(imu), "imu_frames": imu_frames,
        "recorded_tf_edges": edges, "gnss_quality": quality["counts"], "accepted_fixed": len(fixed),
        "accepted_fixed_with_altitude": sum(e["alt_m"] is not None for e in fixed),
        "fixed_with_valid_vehicle_heading": len(heading),
        "position_bracketed_at_0_10s": coverage(e_times, depths, 100_000_000),
        "position_bracketed_at_0_35s_diagnostic": coverage(e_times, depths, 350_000_000),
        "imu_bracketed_at_0_10s": coverage(imu, depths, 100_000_000),
        "fixed_heading_bracketed_at_0_35s_diagnostic": coverage([e["timestamp_ns"] for e in heading], depths, 350_000_000),
        "fixed_largest_gap_s": max((b-a for a,b in zip(e_times,e_times[1:])), default=0)/1e9,
        "depth_after_last_fixed_s": max(0, depths[-1] - e_times[-1])/1e9 if e_times else None,
        "antenna_lever_arm": lever,
        "direct_rtk_pose_status": "ABSTAINED_UNOBSERVED_ABSOLUTE_HEADING" if not heading else "UNVALIDATED_HEADING_COVERAGE",
        "rgb_probe": {"timestamp_ns": target, "image_frame": rgb.header.frame_id,
                      "intrinsics": list(info.k), "camera_position_odom_m": [p.x,p.y,p.z],
                      "camera_rotation_optical_to_odom_xyzw": quat(tr.rotation)},
        "audit_wall_s": time.perf_counter() - start,
    })
    db.close()


def project_plane(probe, points, plane_z):
    k = np.asarray(probe["intrinsics"]).reshape(3,3)
    rays = Rotation.from_quat(probe["camera_rotation_optical_to_odom_xyzw"]).apply(
        np.linalg.solve(k, np.column_stack((points,np.ones(len(points)))).T).T)
    camera = np.asarray(probe["camera_position_odom_m"])
    t = (plane_z - camera[2]) / rays[:,2]
    if np.any(t <= 0):
        return None
    return (camera + t[:,None]*rays)[:,:2]


def monocular(dest, annotations):
    start = time.perf_counter()
    records = {}
    for bag, annotation in json.loads(annotations.read_text()).items():
        probe = json.loads((dest / (bag + ".json")).read_text())["rgb_probe"]
        pixels = np.array(annotation["segments"],dtype=float).reshape(4,2)
        assert probe["timestamp_ns"] == annotation["timestamp_ns"]
        lines = []
        for dz in (-0.10, 0.0, 0.10):
            xy = project_plane(probe, pixels, dz)
            if xy is None:
                lines.append({"plane_z_m": dz, "status": "NON_FORWARD_INTERSECTION"})
                continue
            v0, v1 = xy[1]-xy[0], xy[3]-xy[2]
            u = v0/np.linalg.norm(v0)
            n = np.array([-u[1],u[0]])
            axial = [math.degrees(math.atan2(v[0],v[1])) % 180 for v in (v0,v1)]
            lines.append({"plane_z_m": dz, "local_wall_direction_cw_y_deg": axial,
                          "axial_disagreement_deg": abs(math.remainder(axial[1]-axial[0],180)),
                          "centroid_separation_normal_to_first_m": abs(float((xy[2:].mean(axis=0)-xy[:2].mean(axis=0))@n)),
                          "candidate_segments_xy_odom_m": xy.reshape(2,2,2).tolist()})
        img = cv2.imread(str(dest / (bag + "-rgb.png")))
        for points, color in zip(pixels.reshape(2,2,2), [(50,255,255),(255,170,60)]):
            a,b = (tuple(map(int, point)) for point in points)
            cv2.line(img,a,b,color,2)
            for point in (a,b):
                cv2.circle(img,point,4,color,-1)
        cv2.imwrite(str(dest / (bag + "-rgb-annotated.png")),img)
        records[bag] = {"status": "DIAGNOSTIC_ONLY_MANUAL_UNVERIFIED_PLANE", "annotation": annotation,
                        "planes": lines, "automatic_planning": "NOT_EVALUATED"}
    save(dest / "monocular.json", {"records": records, "wall_s_including_render_s":time.perf_counter()-start})


if __name__ == "__main__":
    root, dest = map(Path, sys.argv[1:3])
    dest.mkdir(parents=True,exist_ok=True)
    if len(sys.argv) > 3:
        monocular(dest,Path(sys.argv[3]))
    else:
        for name in sorted(BAGS):
            audit(root / name,dest)
