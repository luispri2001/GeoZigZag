"""Fit practical pose candidates on fixed camera timestamps, without pose truth."""

import argparse
import json
from pathlib import Path
import sqlite3

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_ros import Buffer

from experiments.phase23_minimum_acquisition import run
from experiments.phase26 import session
from .localize import MODES, estimate, at, heading


def dump(path, Value):
    path.write_text(json.dumps(Value, indent=2, allow_nan=False))


def replay(case, stamps_file, out):
    out.mkdir(parents=True, exist_ok=False)
    stamps = [json.loads(line)["stamp_ns"] for line in stamps_file.open()]
    health = session.inspect(case / "bag")
    topics = health["topics"]
    fits = {k: [] for k in MODES}
    sample_meta = {k: [] for k in MODES}
    with sqlite3.connect(
        session.db3_for_bag(case / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:
        images, static, dynamic, imu = run.build_index(
            db, topics, ("odom", "base_link")
        )
        buf = Buffer()
        first = stamps[0]
        first_receipt = max(images[k][first][1] for k in ("rgb", "depth"))
        for entries in static.values():
            item = run.earlier(entries, first, first_receipt)
            if item:
                buf.set_transform_static(item[2], "recorded-mount")
        mount = run.rotation(
            buf.lookup_transform("base_link", "imu_link", Time()).transform
        )
        camera = buf.lookup_transform(
            "base_link", "zed_camera_depth_optical_frame", Time()
        ).transform
        translation = np.array(
            [camera.translation.x, camera.translation.y, camera.translation.z]
        )
        camera_rot = Rotation.from_matrix(run.rotation(camera))
        states = estimate(db, topics["odom"], imu, mount)
        index = {k: [s.stamp for s in v] for k, v in states.items()}
        for stamp in stamps:
            receive = max(images[k][stamp][1] for k in ("rgb", "depth"))
            samples = {k: at(states[k], index[k], stamp, receive) for k in MODES}
            if not all(samples.values()):
                continue
            for key, sample in samples.items():

                def project(t, body, original):
                    yaw = Rotation.from_euler("z", sample.yaw)
                    p = yaw.apply(translation) + [*sample.xy, 0.0]
                    tf = TransformStamped()
                    tf.header = original.header
                    tf.child_frame_id = original.child_frame_id
                    if tf.child_frame_id != "zed_camera_depth_optical_frame":
                        raise ValueError("Unexpected projection frame")
                    for component, value in zip("xyz", p):
                        setattr(tf.transform.translation, component, float(value))
                    for component, value in zip("xyzw", (yaw * camera_rot).as_quat()):
                        setattr(tf.transform.rotation, component, float(value))
                    return dict(x_m=sample.xy[0], y_m=sample.xy[1]), tf

                result = run.frame(
                    db,
                    stamp,
                    images,
                    static,
                    dynamic,
                    imu,
                    required_edges=("odom->base_link",),
                    projection_pose=project,
                )
                if result["status"] != "processed":
                    raise RuntimeError(
                        f"Fixed phase 2.7 frame rejected: {result['status']}"
                    )
                fits[key].append(result)
                sample_meta[key].append(
                    dict(
                        stamp_ns=stamp,
                        pose_ns=sample.stamp,
                        age_ms=(stamp - sample.stamp) / 1e6,
                        xy=sample.xy,
                        yaw=sample.yaw,
                    )
                )
    dump(out / "poses.json", sample_meta)
    for k in MODES:
        with (out / (k + ".jsonl")).open("w") as stream:
            for frame in fits[k]:
                stream.write(json.dumps(frame, allow_nan=False) + "\n")
    dump(
        out / "inputs.json",
        dict(
            fixed_requested=len(stamps),
            paired=len(fits["imu"]),
            odom=topics["odom"],
            imu=topics["imu"],
            mounted_imu_yaw=heading(mount),
            static_camera_translation_m=translation.tolist(),
            pose_counts={k: len(v) for k, v in states.items()},
        ),
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    args = argparse.ArgumentParser()
    for arg in ("case", "stamps", "out"):
        args.add_argument(arg, type=Path)
    a = args.parse_args()
    replay(a.case, a.stamps, a.out)
