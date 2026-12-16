"""Evaluate the frozen practical estimator on unseen simulated fields."""

import json
import math
from pathlib import Path
import sqlite3
import sys

import cv2
import matplotlib.pyplot as plt
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformException

from experiments.phase23_minimum_acquisition import run
from experiments.phase26 import session
from experiments.phase27.score import score
from experiments.phase28.localize import estimate
from experiments.phase28.replay import dump


def run_case(case, output):
    output.mkdir(parents=True, exist_ok=False)
    health = session.inspect(case / "bag")
    dump(output / "health.json", health)
    topics = health["topics"]
    frames = []
    counts = {}
    with sqlite3.connect(
        session.db3_for_bag(case / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:
        images, static, _, imu = run.build_index(db, topics, ("odom", "base_link"))
        stamps = sorted(images["rgb"].keys() & images["depth"].keys())
        # Preserve acquisition-time eligibility for the physical sensor mount.
        t = stamps[0]
        received = max(images[k][t][1] for k in ("rgb", "depth"))
        buf = Buffer()
        for entries in static.values():
            item = run.earlier(entries, t, received)
            if item:
                buf.set_transform_static(item[2], "recorded-mount")
        mount = run.rotation(
            buf.lookup_transform("base_link", "imu_link", Time()).transform
        )
        states = estimate(db, topics["odom"], imu, mount)["imu"]
        dynamics = {("odom", "base_link"): []}
        travel = 0.0
        budget_cutoff = None
        previous = None
        for s in states:
            if previous is not None and s.stamp >= stamps[0]:
                travel += math.dist(previous.xy, s.xy)
            previous = s
            if travel >= 2.0 and budget_cutoff is None:
                budget_cutoff = s.stamp
            tf = TransformStamped()
            tf.header.frame_id = "odom"
            tf.child_frame_id = "base_link"
            tf.header.stamp = Time(nanoseconds=s.stamp).to_msg()
            tf.transform.translation.x, tf.transform.translation.y = s.xy
            tf.transform.rotation.z = math.sin(s.yaw / 2)
            tf.transform.rotation.w = math.cos(s.yaw / 2)
            dynamics[("odom", "base_link")].append((s.stamp, s.receipt, tf))
        # Admission uses the same causal age, extrinsics and attitude guards,
        # now using the practical pose series rather than recorded wheel TF.
        for t in stamps:
            try:
                f = run.frame(
                    db,
                    t,
                    images,
                    static,
                    dynamics,
                    imu,
                    required_edges=("odom->base_link",),
                )
            except TransformException:
                counts["transform_unavailable"] = (
                    counts.get("transform_unavailable", 0) + 1
                )
                continue
            counts[f["status"]] = counts.get(f["status"], 0) + 1
            if f["status"] == "processed":
                frames.append(f)
    dump(
        output / "pose_stream.json",
        [
            dict(
                stamp_ns=s.stamp,
                receipt_ns=s.receipt,
                x_m=s.xy[0],
                y_m=s.xy[1],
                yaw_rad=s.yaw,
            )
            for s in states
        ],
    )
    dump(
        output / "admission.json",
        dict(
            status=counts,
            total_pairs=len(stamps),
            cutoff_2m_ns=budget_cutoff,
            candidate_odometry_travel_m=travel,
            simulated_duration_s=(stamps[-1] - stamps[0]) / 1e9,
        ),
    )
    with (output / "frames.jsonl").open("w") as stream:
        for f in frames:
            stream.write(json.dumps(f, allow_nan=False) + "\n")
    for mode, subset in ("imu_full", frames), (
        "imu_2m",
        [f for f in frames if budget_cutoff and f["stamp_ns"] <= budget_cutoff],
    ):
        if not subset:
            continue
        d = sum(
            math.dist(list(a["pose"].values()), list(b["pose"].values()))
            for a, b in zip(subset, subset[1:])
        )
        w = run.evaluate_window(
            subset, dict(n_images=len(subset), distance_m=d, budget=mode)
        )
        dump(output / (mode + ".fit.json"), w)


def evaluate_pose(case, out):
    # The practical fit is on disk at this point.
    import numpy as np
    from scipy.spatial.transform import Rotation
    from experiments.phase27.replay import PhysicsPose
    from experiments.phase28.localize import wrap

    truth = json.loads((case / "world/ground_truth.json").read_text())["parameters"]
    spawn = truth["robot_pose"]
    yaw = math.radians(truth["field"]["heading_deg"] + spawn["yaw_deg"])
    oracle = PhysicsPose(case / "world/poses.csv", (spawn["x_m"], spawn["y_m"]), yaw)
    streams = json.loads((out / "pose_stream.json").read_text())
    xy = []
    heading = []
    for p in streams:
        source = oracle.at(p["stamp_ns"])
        if source is None:
            continue
        _, v = source
        world = oracle.world_to_local.apply(v[:3] - oracle.spawn)
        world_yaw = (oracle.world_to_local * Rotation.from_quat(v[3:7])).as_euler(
            "ZYX"
        )[0]
        xy.append(math.dist(world[:2], (p["x_m"], p["y_m"])))
        heading.append(math.degrees(wrap(p["yaw_rad"] - world_yaw)))
    if not xy:
        raise ValueError("No matching held-out pose timestamps")
    dump(
        out / "trajectory.json",
        dict(
            samples=len(xy),
            xy_rmse_m=float(np.sqrt(np.mean(np.square(xy)))),
            yaw_rmse_deg=float(np.sqrt(np.mean(np.square(heading)))),
            max_xy_m=max(xy),
            max_yaw_deg=max(map(abs, heading)),
        ),
    )


def render_holdout(root, out):
    fig, panels = plt.subplots(2, 1, figsize=(10, 7), layout="constrained")
    rows = []
    for name, panel in zip(("wide", "asymmetric"), panels):
        case = root / name
        measured = json.loads((case / "world/ground_truth.json").read_text())[
            "parameters"
        ]
        spawn = measured["robot_pose"]
        path = json.loads((out / name / "pose_stream.json").read_text())
        panel.plot(
            [s["x_m"] + spawn["x_m"] for s in path],
            [s["y_m"] + spawn["y_m"] for s in path],
            color="#bd731b",
            label="Acquisition",
        )
        w = measured["field"]["width_m"] / 2
        l = measured["field"]["length_m"] / 2
        panel.plot(
            [-l, l, l, -l, -l],
            [-w, -w, w, w, -w],
            color="#818181",
            lw=0.8,
            label="Supplied boundary",
        )
        cases = score(
            case, out / name, panel, (("imu_2m", "#096e53"), ("imu_full", "#285995"))
        )
        rows.extend(cases)
        if all(r.get("policy") is None for r in cases):
            panel.set_title(name + " | insufficient common row support")
    fig.savefig(out / "overlay.png", dpi=160)
    dump(out / "scores.json", rows)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    root, out = map(Path, sys.argv[1:])
    for name in ("wide", "asymmetric"):
        run_case(root / name, out / name)
    # Both estimates were persisted before the scorer opens crop ground truth.
    for name in ("wide", "asymmetric"):
        evaluate_pose(root / name, out / name)
    render_holdout(root, out)
