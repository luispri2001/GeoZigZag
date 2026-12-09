#!/usr/bin/env python3
"""Validate integrity, timing, frames, and topic coverage of an execution bag offline."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sqlite3
from collections import Counter
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPIC_CLOCK = os.environ.get("GEOZIGZAG_TOPIC_CLOCK", "/clock")
TOPIC_TF = os.environ.get("GEOZIGZAG_TOPIC_TF", "/tf")
TOPIC_TF_STATIC = os.environ.get("GEOZIGZAG_TOPIC_TF_STATIC", "/tf_static")
TOPIC_ODOM = os.environ.get("GEOZIGZAG_TOPIC_ODOM", "/wildboar_sim/odom")
TOPIC_CMD = os.environ.get("GEOZIGZAG_TOPIC_CMD_VEL", "/wildboar_sim/cmd_vel")
TOPIC_EVENTS = os.environ.get("GEOZIGZAG_TOPIC_MISSION_EVENTS", "/wildboar_sim/mission/events")


def strictly_monotonic(values: list[int]) -> bool:
    return all(second > first for first, second in zip(values, values[1:]))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--db3", required=True, type=Path)
    parser.add_argument("--output-json", required=True, type=Path)
    args = parser.parse_args()

    bag = args.bag.resolve(strict=True)
    db3 = args.db3.resolve(strict=True)
    connection = sqlite3.connect(f"file:{db3}?mode=ro", uri=True)
    try:
        integrity = connection.execute("PRAGMA integrity_check").fetchone()[0]
    finally:
        connection.close()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    message_types = {topic: get_message(type_name) for topic, type_name in types.items()}
    topic_counts: Counter[str] = Counter()
    tf_pairs: Counter[tuple[str, str]] = Counter()
    tf_bounds: dict[tuple[str, str], tuple[int, int]] = {}
    clock_stamps: list[int] = []
    odom_stamps: list[int] = []
    odom_frame_ids: Counter[str] = Counter()
    odom_child_frame_ids: Counter[str] = Counter()

    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        topic_counts[topic] += 1
        if topic in {TOPIC_TF, TOPIC_TF_STATIC}:
            message = deserialize_message(serialized, message_types[topic])
            for transform in message.transforms:
                pair = (transform.header.frame_id, transform.child_frame_id)
                stamp = transform.header.stamp.sec * 1_000_000_000 + transform.header.stamp.nanosec
                tf_pairs[pair] += 1
                previous = tf_bounds.get(pair, (stamp, stamp))
                tf_bounds[pair] = (min(previous[0], stamp), max(previous[1], stamp))
        elif topic == TOPIC_CLOCK:
            message = deserialize_message(serialized, message_types[topic])
            clock_stamps.append(message.clock.sec * 1_000_000_000 + message.clock.nanosec)
        elif topic == TOPIC_ODOM:
            message = deserialize_message(serialized, message_types[topic])
            stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            odom_stamps.append(stamp)
            odom_frame_ids[message.header.frame_id] += 1
            odom_child_frame_ids[message.child_frame_id] += 1

    required = [TOPIC_CLOCK, TOPIC_TF, TOPIC_TF_STATIC, TOPIC_ODOM, TOPIC_CMD, TOPIC_EVENTS]
    result = {
        "classification": "recorded_simulation_only",
        "bag_path": str(bag),
        "db3_sha256": hashlib.sha256(db3.read_bytes()).hexdigest(),
        "sqlite_integrity_check": integrity,
        "topic_counts": dict(topic_counts),
        "types": types,
        "clock": {
            "count": len(clock_stamps),
            "strictly_monotonic": strictly_monotonic(clock_stamps),
            "start_ns": clock_stamps[0] if clock_stamps else None,
            "end_ns": clock_stamps[-1] if clock_stamps else None,
        },
        "odom": {
            "count": len(odom_stamps),
            "header_strictly_monotonic": strictly_monotonic(odom_stamps),
            "frame_ids": dict(odom_frame_ids),
            "child_frame_ids": dict(odom_child_frame_ids),
            "start_ns": odom_stamps[0] if odom_stamps else None,
            "end_ns": odom_stamps[-1] if odom_stamps else None,
        },
        "tf_pairs": {
            "/".join(pair): {
                "count": count,
                "start_ns": tf_bounds[pair][0],
                "end_ns": tf_bounds[pair][1],
            }
            for pair, count in sorted(tf_pairs.items())
        },
        "required_topics_present": all(topic in topic_counts for topic in required),
        "required_odom_tf_pair_present": ("odom", "base_link") in tf_pairs,
        "ground_truth_accessed": False,
    }
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "output": str(args.output_json),
        "db3_sha256": result["db3_sha256"],
        "integrity": integrity,
        "topic_coverage": result["required_topics_present"],
        "odom_tf_coverage": result["required_odom_tf_pair_present"],
        "clock_monotonic": result["clock"]["strictly_monotonic"],
        "odom_monotonic": result["odom"]["header_strictly_monotonic"],
    }, indent=2))


if __name__ == "__main__":
    main()
