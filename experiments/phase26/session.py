"""Survey acquisition and immutable SQLite inspection. No motion interface."""

import argparse
import json
import os
from pathlib import Path
import shutil
import sqlite3
import struct
import subprocess
import time

import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, CompressedImage
from tf2_msgs.msg import TFMessage
from geozigzag.phase2_contracts import db3_for_bag, sha256_file
from geozigzag.survey_images import raw_rgb, select_rgb

ROOT = Path(__file__).resolve().parents[2]
REAL = json.loads((ROOT / "configs/phase2_wildboar2_survey.json").read_text())["topics"]
MAPPING = yaml.safe_load(
    (ROOT / "ros2/geozigzag_gazebo/config/mappings/simulation.yaml").read_text()
)["topics"]
SIM = {k: v if v.startswith("/") else "/wildboar_sim/" + v for k, v in MAPPING.items()}
SIM.update(
    rgb_info=SIM["camera_info"],
    depth_info=SIM["depth_camera_info"],
    odom=SIM["odometry"],
)
IMAGES = ["rgb", "depth", "rgb_info", "depth_info"]
TYPES = dict(
    rgb="sensor_msgs/msg/Image",
    depth="sensor_msgs/msg/Image",
    rgb_info="sensor_msgs/msg/CameraInfo",
    depth_info="sensor_msgs/msg/CameraInfo",
    imu="sensor_msgs/msg/Imu",
    odom="nav_msgs/msg/Odometry",
    tf="tf2_msgs/msg/TFMessage",
    tf_static="tf2_msgs/msg/TFMessage",
)


def discover(types, jpeg=False):
    sim = SIM["depth"] in types
    mapping = SIM if sim else REAL
    names = {k: mapping[k] for k in TYPES}
    names["rgb"] = (
        mapping["rgb"] + "/compressed" if jpeg else select_rgb(types, mapping["rgb"])
    )
    transport = "/wildboar_sim/zed_node/image_raw/compressed"
    if (
        sim
        and (jpeg or mapping["rgb"] not in types)
        and names["rgb"] not in types
        and transport in types
    ):
        names["rgb"] = transport
    expected = TYPES.copy()
    if (
        names["rgb"].endswith("/compressed")
        or types.get(names["rgb"]) == "sensor_msgs/msg/CompressedImage"
    ):
        expected["rgb"] = "sensor_msgs/msg/CompressedImage"
    if not sim:
        names["zed_odom"] = REAL["zed_odom"]
        expected["zed_odom"] = TYPES["odom"]
    errors = [
        f"Missing or wrong type: {names[k]} ({v})"
        for k, v in expected.items()
        if types.get(names[k]) != v
    ]
    names.update(
        {
            k: v
            for k, v in mapping.items()
            if (k.startswith("gnss") or k == "clock") and v in types
        }
    )
    return sim, names, errors


def record(path, jpeg):
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "221":
        raise SystemExit("Simulation only: require localhost domain 221")
    listing = subprocess.check_output(
        ["ros2", "topic", "list", "-t", "--no-daemon"], text=True, timeout=10
    )
    types = dict(
        line.rstrip("]").split(" [", 1) for line in listing.splitlines() if " [" in line
    )
    sim, names, errors = discover(types, jpeg)
    if not sim or errors:
        raise SystemExit(errors or "No simulation source")
    if any(
        not v.startswith("/wildboar_sim/") and v not in ("/tf", "/tf_static", "/clock")
        for v in names.values()
    ):
        raise SystemExit("Unexpected namespace")
    free = shutil.disk_usage(path.parent).free
    if free < 2 * 1024**3 or path.exists():
        raise SystemExit("Need 2 GiB free and a new bag path")
    args = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "sqlite3",
        "--qos-profile-overrides-path",
        str(Path(__file__).with_name("qos.yaml")),
        "-o",
        str(path),
        *names.values(),
    ]
    with Path(str(path) + ".session.json").open("x") as meta:
        meta.write(
            json.dumps(
                dict(
                    command=args,
                    free_bytes=free,
                    started=time.time(),
                    topics=names,
                    domain=221,
                    source="simulation",
                ),
                indent=2,
            )
        )
    os.execvp("ros2", args)


def inspect(path):
    file = db3_for_bag(path)
    with sqlite3.connect(file.as_uri() + "?mode=ro", uri=True) as db:
        types = dict(db.execute("select name,type from topics"))
        sim, names, errors = discover(types)
        result = dict(
            bag=path.name,
            source="simulation" if sim else "recorded",
            topics=names,
            bytes=file.stat().st_size,
            issues=errors,
            streams={},
            sha256=sha256_file(file),
        )
        stamps = {}
        edges = {}
        for role, name in names.items():
            if role not in TYPES and role != "zed_odom" or name not in types:
                continue
            if types[name] != TYPES.get(role, TYPES["odom"]) and not (
                role == "rgb" and types[name] == "sensor_msgs/msg/CompressedImage"
            ):
                continue
            data = "data" if role.startswith("tf") else "substr(data,1,12)"
            rows = db.execute(
                f"select timestamp,{data} from messages where topic_id=(select id from topics where name=?) order by timestamp,id",
                (name,),
            )
            ts = []
            for receive, raw in rows:
                if role.startswith("tf"):
                    for tf in deserialize_message(raw, TFMessage).transforms:
                        t = tf.header.stamp
                        edges.setdefault(
                            (tf.header.frame_id, tf.child_frame_id), []
                        ).append(t.sec * 10**9 + t.nanosec)
                    ts.append(receive)
                else:
                    sec, ns = struct.unpack_from(
                        "<iI" if raw[1] == 1 else ">iI", raw, 4
                    )
                    ts.append(sec * 10**9 + ns)
            if not ts:
                errors.append("Empty " + name)
                continue
            stamps[role] = set(ts)
            gaps = [b - a for a, b in zip(ts, ts[1:])]
            result["streams"][role] = dict(
                count=len(ts),
                clock="receive" if role.startswith("tf") else "header",
                hz=(len(ts) - 1) * 1e9 / (ts[-1] - ts[0]) if ts[-1] > ts[0] else None,
                max_gap_s=max(gaps, default=0) / 1e9,
                non_increasing=sum(g <= 0 for g in gaps),
            )
            if role in IMAGES and any(g <= 0 for g in gaps):
                errors.append("Duplicate or reversed stamps in " + name)
            if role in ("rgb", "depth"):
                (blob,) = db.execute(
                    "select data from messages where topic_id=(select id from topics where name=?) limit 1",
                    (name,),
                ).fetchone()
                cls = (
                    CompressedImage
                    if types[name].endswith("CompressedImage")
                    else Image
                )
                msg = raw_rgb(deserialize_message(blob, cls))
                result[role] = [
                    msg.header.frame_id,
                    msg.width,
                    msg.height,
                    msg.encoding,
                    cls.__name__,
                ]
                if role == "depth" and msg.encoding != "32FC1":
                    errors.append("Expected registered Float32 depth")
        aligned = set.intersection(*(stamps.get(k, set()) for k in IMAGES))
        result["paired"] = len(aligned)
        if not aligned or any(stamps.get(k) != aligned for k in IMAGES):
            errors.append("Incomplete exact RGB-D/calibration pairing")
        body = edges.get(("odom", "base_link" if sim else "base_footprint"), [])
        reachable = {"odom"}
        for _ in range(len(edges)):
            reachable.update(b for a, b in edges if a in reachable)
        if not body or result.get("rgb", [None])[0] not in reachable:
            errors.append("Missing odom to optical TF chain")
        result["body_tf_overlap"] = (
            sum(min(body) <= t <= max(body) for t in aligned) if body else 0
        )
        if result["body_tf_overlap"] != len(aligned):
            errors.append("Partial body TF span")
        result["rtk"] = "simulated GNSS" if sim else "unknown"
        if not sim and "gnss_fix" in names:
            from geozigzag.phase2_gnss_quality import analyze_bag_gnss_quality

            report, _ = analyze_bag_gnss_quality(path)
            result["rtk"] = {
                k: report.get(k)
                for k in (
                    "tier_counts",
                    "counts",
                    "availability_fraction",
                    "missing_message_types",
                )
            }
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["inspect", "record"])
    parser.add_argument("path", type=Path)
    parser.add_argument("--jpeg", action="store_true")
    args = parser.parse_args()
    if args.action == "record":
        record(args.path, args.jpeg)
    else:
        print(json.dumps(inspect(args.path), indent=2))
