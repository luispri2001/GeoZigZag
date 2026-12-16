"""Evaluate the frozen practical trajectories and geometry with withheld truth."""

from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from experiments.phase23_minimum_acquisition.run import evaluate_window
from experiments.phase27.replay import PhysicsPose
from experiments.phase27.score import score
from experiments.phase28.localize import MODES, wrap

COLORS = {
    "tf": "#99305d",
    "oracle": "#202020",
    "imu": "#007a61",
    "ekf_rate": "#c87900",
    "ekf_heading": "#245cb2",
}
DEV = ("longitudinal", "transverse", "elbow", "complement")


def read(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def trajectory(case, out, archived, ax):
    truth = json.loads((case / "world/ground_truth.json").read_text())
    spawn = truth["parameters"]["robot_pose"]
    yaw = math.radians(truth["parameters"]["field"]["heading_deg"] + spawn["yaw_deg"])
    oracle = PhysicsPose(case / "world/poses.csv", (spawn["x_m"], spawn["y_m"]), yaw)
    poses = json.loads((out / "poses.json").read_text())
    common = {s["stamp_ns"] for s in poses["imu"]}
    if not common:
        raise ValueError(f"No common frames for {case.name}")
    original = {
        s["stamp_ns"]: s
        for s in json.loads((archived / "pose_audit.json").read_text())["samples"]
    }
    summary = {}
    for source in ("tf", "oracle", *MODES):
        frames = [
            f
            for f in read(
                (archived if source in ("tf", "oracle") else out) / (source + ".jsonl")
            )
            if f["stamp_ns"] in common
        ]
        assert len(frames) == len(common)
        path = np.array([[f["pose"]["x_m"], f["pose"]["y_m"]] for f in frames])
        travel = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        window = evaluate_window(
            frames, dict(budget=None, n_images=len(frames), distance_m=travel)
        )
        (out / (source + ".fit.json")).write_text(
            json.dumps(window, indent=2, allow_nan=False)
        )
        ax.plot(*path.T, color=COLORS[source], label=source, alpha=0.85)
        yaws = []
        xyz = []
        samples = {s["stamp_ns"]: s for s in poses.get(source, [])}
        for f, xy in zip(frames, path):
            t = f["stamp_ns"]
            _, row = oracle.at(t)
            p = oracle.world_to_local.apply(row[:3] - oracle.spawn)
            true_yaw = (oracle.world_to_local * Rotation.from_quat(row[3:7])).as_euler(
                "ZYX"
            )[0]
            xyz.append(float(np.linalg.norm(p[:2] - xy)))
            if source == "tf":
                yaws.append(original[t]["yaw_error_deg"])
            elif source == "oracle":
                yaws.append(0.0)
            else:
                yaws.append(math.degrees(wrap(samples[t]["yaw"] - true_yaw)))
        summary[source] = dict(
            pairs=len(frames),
            xy_rmse_m=float(np.sqrt(np.mean(np.square(xyz)))),
            yaw_rmse_deg=float(np.sqrt(np.mean(np.square(yaws)))),
            max_xy_m=max(xyz),
            max_yaw_deg=max(map(abs, yaws)),
            endpoint_xy_m=xyz[-1],
            travel_m=travel,
            maximum_pose_age_ms=max(
                (s["age_ms"] for s in samples.values()), default=None
            ),
        )
    ax.set(title=case.name, xlabel="Local x (m)", ylabel="Local y (m)", aspect="equal")
    ax.legend(fontsize=6)
    return summary


def evaluate(root, archived, out):
    fig, ax = plt.subplots(2, 2, figsize=(10, 7), layout="constrained")
    geo, gax = plt.subplots(2, 2, figsize=(11, 9), layout="constrained")
    all_scores = []
    rows = {}
    for case, plot, gplot in zip(DEV, ax.flat, gax.flat):
        rows[case] = trajectory(root / case, out / case, archived / case, plot)
        all_scores += score(root / case, out / case, gplot, tuple(COLORS.items()))
    fig.savefig(out / "trajectories.png", dpi=160)
    geo.savefig(out / "geometry.png", dpi=160)
    (out / "trajectory.json").write_text(json.dumps(rows, indent=2))
    (out / "geometry.json").write_text(
        json.dumps(all_scores, indent=2, allow_nan=False)
    )
    with (out / "geometry.csv").open("w") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(dict.fromkeys(k for row in all_scores for k in row))
        )
        writer.writeheader()
        writer.writerows(all_scores)
    gated = defaultdict(list)
    for row in all_scores:
        if row.get("policy") not in (None, "inferred") or row["source"] not in MODES:
            continue
        t = rows[row["case"]][row["source"]]
        passed = (
            t["xy_rmse_m"] <= 0.25
            and t["yaw_rmse_deg"] <= 5
            and row.get("matched") == 3
            and row.get("walls") == 3
            and row.get("clearance_m", 0) >= 0.3
        )
        gated[row["source"]].append(dict(case=row["case"], passed=passed))
    (out / "gate.json").write_text(json.dumps(gated, indent=2))


if __name__ == "__main__":
    evaluate(*map(Path, sys.argv[1:]))
