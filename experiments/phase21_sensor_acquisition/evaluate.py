"""Create temporary offline bag variants and replay the unchanged pipeline."""
import argparse
from array import array
from bisect import bisect_left
from collections import Counter
import json
import math
import os
from pathlib import Path
import shutil
import sqlite3
import struct
import subprocess
import sys
import time

import cv2
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
import yaml

CONFIG = Path("configs/phase2_wildboar2_survey.json")
TOPICS = json.loads(CONFIG.read_text())["topics"]
VARIANTS = [
    "hz10", "hz7.5", "hz5", "hz2", "hz1", "jpeg90", "jpeg80", "jpeg70",
    "png", "m0.10", "m0.15", "m0.25", "m0.50", "m0.25+yaw5", "depth-only",
]
ZED = "/wildboar2/zed/odom"
cv2.setNumThreads(1)


def stamp(raw):
    assert raw[:2] == b"\0\1", "Expected little-endian ROS CDR"
    sec, ns = struct.unpack_from("<iI", raw, 4)
    return sec * 10**9 + ns


def nearest(values, target):
    i = bisect_left(values, target)
    return min(values[max(0, i - 1): i + 1], key=lambda v: (abs(v - target), v))


def select(pairs, tokens, poses):
    hz = next((float(t[2:]) for t in tokens if t.startswith("hz")), None)
    distance = next((float(t[1:]) for t in tokens if t.startswith("m")), None)
    yaw_trigger = next((math.radians(float(t[3:])) for t in tokens if t.startswith("yaw")), None)
    if hz:
        return sorted({nearest(pairs, pairs[0] + round(i * 1e9 / hz))
                       for i in range(math.floor((pairs[-1] - pairs[0]) * hz / 1e9) + 1)})
    if distance is None:
        return pairs
    pose_stamps = sorted(poses)
    chosen = []
    last = None
    for t in pairs:
        k = nearest(pose_stamps, t)
        if abs(t - k) > 100_000_000:
            continue
        x, y, yaw = poses[k]
        if (last is None or math.hypot(x - last[0], y - last[1]) >= distance
                or (yaw_trigger is not None and abs(math.remainder(yaw - last[2], math.tau)) >= yaw_trigger)):
            chosen.append(t)
            last = (x, y, yaw)
    return chosen


def write_pixels(msg, pixels, encoding):
    msg.encoding = encoding
    msg.step = pixels.nbytes // msg.height
    msg.is_bigendian = 0
    msg.data = array("B", pixels.tobytes())


def decode_image(msg):
    encoding = msg.encoding
    if encoding == "gz_exp_neutral":
        write_pixels(msg, np.zeros((msg.height, msg.width, 3), np.uint8), "bgr8")
        return
    pixels = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
    assert pixels is not None and pixels.shape[:2] == (msg.height, msg.width)
    write_pixels(msg, pixels, "16UC1" if encoding == "gz_exp_png_mm" else "bgr8")


def encode_image(raw, kind, stats):
    msg = deserialize_message(raw, Image)
    start = time.perf_counter()
    diagnostics_s = 0.0
    if kind == "depth-only":
        msg.encoding = "gz_exp_neutral"
        msg.data = array("B")
    elif kind.startswith("jpeg"):
        channels = {"bgra8": 4, "rgba8": 4, "bgr8": 3, "rgb8": 3}[msg.encoding]
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
        img = img.reshape(msg.height, msg.width, channels)
        conversion = {"bgra8": cv2.COLOR_BGRA2BGR, "rgba8": cv2.COLOR_RGBA2BGR,
                      "rgb8": cv2.COLOR_RGB2BGR}.get(msg.encoding)
        if conversion is not None:
            img = cv2.cvtColor(img, conversion)
        ok, data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(kind[4:])])
        assert ok
        msg.encoding = "gz_exp_jpeg"
        msg.data = array("B", data.tobytes())
    else:
        assert msg.encoding == "32FC1"
        dtype = ">f4" if msg.is_bigendian else "<f4"
        depth = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 4)[:, :msg.width]
        valid = np.isfinite(depth) & (depth > 0)
        values = depth[valid].astype(np.float64)
        mm = np.rint(values * 1000)
        quantized = np.zeros(depth.shape, np.uint16)
        quantized[valid] = np.clip(mm, 1, 65535).astype(np.uint16)
        diagnostics_start = time.perf_counter()
        stats["nan_depth_pixels"] += int(np.isnan(depth).sum())
        stats["inf_depth_pixels"] += int(np.isinf(depth).sum())
        stats["finite_nonpositive_depth_pixels"] += int((np.isfinite(depth) & (depth <= 0)).sum())
        stats["invalid_pixels"] += int(depth.size - values.size)
        stats["saturated_pixels"] += int(np.count_nonzero(mm > 65535))
        restored = quantized[valid] * 0.001
        errors = abs(restored - values)
        original_band = (values >= .25) & (values <= 6.0)
        restored_band = (restored >= .25) & (restored <= 6.0)
        stats["depth_band_membership_changes"] += int(np.count_nonzero(original_band != restored_band))
        if values.size:
            stats["max_error_m"] = max(stats["max_error_m"], float(errors.max()))
            stats["sum_error_m"] += float(errors.sum())
            stats["valid_pixels"] += int(values.size)
        diagnostics_s = time.perf_counter() - diagnostics_start
        ok, data = cv2.imencode(".png", quantized, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        assert ok
        msg.encoding = "gz_exp_png_mm"
        msg.data = array("B", data.tobytes())
    stats[kind + "_encode_s"] += time.perf_counter() - start - diagnostics_s
    stats[kind + "_diagnostics_s"] += diagnostics_s
    packed = serialize_message(msg)
    start = time.perf_counter()
    decode_image(msg)
    stats[kind + "_decode_s"] += time.perf_counter() - start
    stats[kind + "_frames"] += 1
    if kind == "png":
        assert np.array_equal(np.frombuffer(msg.data, "<u2").reshape(quantized.shape), quantized)
    return packed


def bag_variant(bag, dst, variant):
    tokens = variant.split("+")
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())
    info = meta["rosbag2_bagfile_information"]
    name, = info["relative_file_paths"]
    source_path = bag / name
    start = time.perf_counter()
    with sqlite3.connect(source_path.as_uri() + "?mode=ro", uri=True) as src:
        topic_ids = dict(src.execute("select name,id from topics"))
        rgb, depth = (topic_ids[TOPICS[k]] for k in ("rgb", "depth"))
        stamps_by_id = {}
        pairs_by_topic = {}
        for topic in (rgb, depth):
            by_stamp = {}
            for ident, head in src.execute("select id,substr(data,1,12) from messages where topic_id=? order by id", (topic,)):
                t = stamp(head)
                stamps_by_id[ident] = t
                assert t not in by_stamp, "Duplicate image stamp"
                by_stamp[t] = ident
            pairs_by_topic[topic] = by_stamp
        pairs = sorted(set(pairs_by_topic[rgb]) & set(pairs_by_topic[depth]))
        stats = Counter()
        stats["raw_rgb_frames"] = len(pairs_by_topic[rgb])
        stats["raw_depth_frames"] = len(pairs_by_topic[depth])
        stats["original_pairs"] = len(pairs)
        stats["original_db_bytes"] = source_path.stat().st_size
        stats["original_cdr_bytes"] = src.execute("select sum(length(data)) from messages").fetchone()[0]
        poses = {}
        if any(t.startswith("m") for t in tokens):
            for raw, in src.execute("select data from messages where topic_id=?", (topic_ids[ZED],)):
                odom = deserialize_message(raw, Odometry)
                p = odom.pose.pose.position
                q = odom.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                poses[stamp(raw)] = (p.x, p.y, yaw)
        selected = pairs if variant == "original" else select(pairs, tokens, poses)
        stats["retained_pairs"] = len(selected)
        stats["mean_hz_over_original_span"] = (len(selected) - 1) * 1e9 / (pairs[-1] - pairs[0])
        stats["max_gap_s"] = max((b - a for a, b in zip(selected, selected[1:])), default=0) / 1e9
        if variant == "original":
            stats["db_bytes"] = stats["original_db_bytes"]
            stats["cdr_bytes"] = stats["original_cdr_bytes"]
            return stats, bag
        dst.mkdir()
        selected = set(selected)
        subsampled = any(t.startswith(("hz", "m")) for t in tokens)
        rgb_codec = next((t for t in tokens if t.startswith("jpeg") or t == "depth-only"), None)
        counts = Counter()
        with sqlite3.connect(dst / name) as out:
            out.execute("pragma synchronous=off")
            for sql, in src.execute("select sql from sqlite_master where type='table'"):
                out.execute(sql)
            for table in ("schema", "topics"):
                rows = src.execute(f"select * from {table}").fetchall()
                out.executemany(f"insert into {table} values ({','.join('?' for _ in rows[0])})", rows)
            # Copy all telemetry byte-for-byte; only the selected RGB-D payloads can change.
            for ident, topic, ts, raw in src.execute("select id,topic_id,timestamp,data from messages order by id"):
                if subsampled and topic in (rgb, depth) and stamps_by_id[ident] not in selected:
                    continue
                codec = rgb_codec if topic == rgb else "png" if topic == depth and "png" in tokens else None
                if codec:
                    raw = encode_image(raw, codec, stats)
                out.execute("insert into messages values (?,?,?,?)", (ident, topic, ts, raw))
                counts[topic] += 1
                stats["cdr_bytes"] += len(raw)
            out.execute("create index timestamp_idx on messages(timestamp ASC)")
            first, last = out.execute("select min(timestamp),max(timestamp) from messages").fetchone()
        info["message_count"] = sum(counts.values())
        info["starting_time"]["nanoseconds_since_epoch"] = first
        info["duration"]["nanoseconds"] = last - first
        for entry in info["topics_with_message_count"]:
            entry["message_count"] = counts[topic_ids[entry["topic_metadata"]["name"]]]
        info["files"] = [dict(path=name, starting_time=info["starting_time"],
                              duration=info["duration"], message_count=info["message_count"])]
        (dst / "metadata.yaml").write_text(yaml.safe_dump(meta))
        stats["db_bytes"] = (dst / name).stat().st_size
        assert counts[rgb] == (len(selected) if subsampled else stats["raw_rgb_frames"])
        assert counts[depth] == (len(selected) if subsampled else stats["raw_depth_frames"])
        stats["retained_rgb_messages"] = counts[rgb]
        stats["retained_depth_messages"] = counts[depth]
    stats["materialization_s"] = time.perf_counter() - start
    return stats, dst


def run(bag, out, variant):
    out.mkdir(parents=True, exist_ok=True)
    dst = out / "derived"
    if (out / "run/manifest.json").exists():
        raise FileExistsError(out)
    stats, bag_path = bag_variant(bag, dst, variant)
    (out / "input_metrics.json").write_text(json.dumps(stats, indent=2))
    env = os.environ.copy()
    if any(t.startswith("jpeg") or t in {"png", "depth-only"} for t in variant.split("+")):
        env["GEOZIGZAG_EXPERIMENT_CODEC"] = "1"
    command = ["/usr/bin/time", "-v", "-o", str(out / "time.txt"), sys.executable,
               "-m", "geozigzag.phase2_pipeline", "--config", str(CONFIG), "--bag", str(bag_path),
               "--out", str(out / "run"), "--complete-experimental-mission", "--gnss-mode", "auto"]
    (out / "command.json").write_text(json.dumps(command, indent=2))
    with (out / "replay.log").open("w") as log:
        proc = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT)
    (out / "exit_code").write_text(str(proc.returncode))
    if dst.exists():
        shutil.rmtree(dst)
    if proc.returncode:
        raise RuntimeError(f"Pipeline exited {proc.returncode}: {out / 'replay.log'}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("variant")
    args = parser.parse_args()
    run(args.bag.resolve(), args.out.resolve(), args.variant)
