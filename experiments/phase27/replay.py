"""Evaluate the identical causal TF-eligible frames using independent physics poses."""

import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import sqlite3

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformException

from experiments.phase23_minimum_acquisition import run
from experiments.phase26 import session
from experiments.phase26.viewpoints.capture import SCENES


def matrix(tf):
    p = tf.transform.translation
    q = tf.transform.rotation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])


class PhysicsPose:
    def __init__(self, path, spawn, yaw):
        with path.open() as stream:
            rows = list(csv.reader(stream))
        self.stamps = [int(row[0]) for row in rows[1:]]
        self.values = np.array([list(map(float, row[1:])) for row in rows[1:]])
        if (
            self.values.shape != (len(self.stamps), 14)
            or len(self.stamps) < 2
            or not np.isfinite(self.values).all()
        ):
            raise ValueError("Invalid Gazebo sidecar")
        if any(b <= a for a, b in zip(self.stamps, self.stamps[1:])):
            raise ValueError("Physics clock is not strictly increasing")
        self.world_to_local = Rotation.from_euler("z", -yaw)
        self.spawn = np.array([*self.world_to_local.inv().apply([*spawn, 0])[:2], 0.0])
        self.audit = []

    def at(self, stamp):
        i = bisect_right(self.stamps, stamp) - 1
        if i < 0 or stamp - self.stamps[i] > 5_000_000 or stamp > self.stamps[-1]:
            return None
        return self.stamps[i], self.values[i]

    def project(self, stamp, body, camera, *, preserve_body_z=False):
        found = self.at(stamp)
        if found is None:
            return None
        sample, v = found
        p = self.world_to_local.apply(v[:3] - self.spawn)
        c = self.world_to_local.apply(v[7:10] - self.spawn)
        r = self.world_to_local * Rotation.from_quat(v[3:7])
        rc = self.world_to_local * Rotation.from_quat(v[10:14])
        pb, rb = matrix(body)
        pc, rct = matrix(camera)
        optical_error = (r.inv() * rc).inv() * (rb.inv() * rct)
        audit = dict(
            stamp_ns=stamp,
            latency_ms=(stamp - sample) / 1e6,
            body_xy_error_m=float(np.linalg.norm((pb - p)[:2])),
            body_z_delta_m=float(pb[2] - p[2]),
            yaw_error_deg=(
                rb.as_euler("zyx", degrees=True)[0]
                - r.as_euler("zyx", degrees=True)[0]
                + 180
            )
            % 360
            - 180,
            mount_offset_error_m=float(
                np.linalg.norm(r.inv().apply(c - p) - rb.inv().apply(pc - pb))
            ),
            mount_angle_error_deg=math.degrees(optical_error.magnitude()),
        )
        if preserve_body_z:
            c[2] += pb[2] - p[2]
        else:
            self.audit.append(audit)
        tf = TransformStamped()
        tf.header = camera.header
        tf.child_frame_id = camera.child_frame_id
        for key, value in zip("xyz", c):
            setattr(tf.transform.translation, key, float(value))
        for key, value in zip("xyzw", rc.as_quat()):
            setattr(tf.transform.rotation, key, float(value))
        return dict(x_m=float(p[0]), y_m=float(p[1])), tf


def replay(case, out):
    file = session.db3_for_bag(case / "bag")
    scene = "holdout" if case.name in ("complement", "elbow") else "nominal"
    poses = PhysicsPose(case / "world/poses.csv", (-6.5, -0.5), float(SCENES[scene][1]))
    out.mkdir(parents=True, exist_ok=False)
    health = session.inspect(case / "bag")
    dump(out / "health.json", health)
    frames = [[], [], []]
    counts = {}
    with sqlite3.connect(file.as_uri() + "?mode=ro", uri=True) as db:
        images, static, dynamic, imu = run.build_index(
            db, health["topics"], ("odom", "base_link")
        )
        stamps = sorted(images["rgb"].keys() & images["depth"].keys())
        for stamp in stamps:
            args = (db, stamp, images, static, dynamic, imu)
            opts = dict(required_edges=("odom->base_link",))
            try:
                baseline = run.frame(*args, **opts)
            except TransformException:
                baseline = {"status": "transform_unavailable"}
            key = baseline["status"]
            counts[key] = counts.get(key, 0) + 1
            if key != "processed" or poses.at(stamp) is None:
                continue
            oracle = run.frame(*args, **opts, projection_pose=poses.project)
            assert (
                oracle["status"] == "processed"
                and oracle["stamp_ns"] == baseline["stamp_ns"]
            )

            def hybrid(t, body, camera):
                return poses.project(t, body, camera, preserve_body_z=True)

            oracle_tf_z = run.frame(*args, **opts, projection_pose=hybrid)
            assert oracle_tf_z["status"] == "processed"
            for stream, item in zip(frames, (baseline, oracle, oracle_tf_z)):
                stream.append(item)
    dump(
        out / "pose_audit.json",
        dict(
            total=len(stamps),
            baseline=counts,
            common=len(frames[0]),
            independent_time_coverage=sum(poses.at(t) is not None for t in stamps),
            samples=poses.audit,
        ),
    )
    for label, items in zip(("tf", "oracle", "oracle_tf_z"), frames):
        with (out / (label + ".jsonl")).open("w") as stream:
            for item in items:
                stream.write(json.dumps(item, allow_nan=False) + "\n")
        if items:
            distance = sum(
                math.dist(list(a["pose"].values()), list(b["pose"].values()))
                for a, b in zip(items, items[1:])
            )
            result = run.evaluate_window(
                items, dict(budget=None, n_images=len(items), distance_m=distance)
            )
            dump(out / (label + ".fit.json"), result)


def dump(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    parser = argparse.ArgumentParser()
    parser.add_argument("case", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    replay(args.case, args.out)
