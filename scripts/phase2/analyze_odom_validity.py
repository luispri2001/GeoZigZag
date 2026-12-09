#!/usr/bin/env python3
"""Read-only odometry validity analysis and temporal segmentation of a Wildboar 2 rosbag.

Usage: analyze_odom_validity.py --bag <bag dir or .db3> --out <new dir>
Refuses to write into an existing non-empty output directory. Never publishes anything.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from geozigzag.phase2_odom_validity import DEFAULT_PARAMS, Source, analyze_sources, summarize  # noqa: E402

TOPICS = {
    "primary_odom": "/wildboar2/odom",
    "wheel_odom": "/wildboar2/wheel/odometry",
    "zed_odom": "/wildboar2/zed/odom",
}
RGB_INFO_TOPIC = "/wildboar2/zed/rgb/color/rect/camera_info"


def _db3(path: Path) -> Path:
    return path if path.suffix == ".db3" else sorted(path.glob("*.db3"))[0]


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load(bag: Path):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    con = sqlite3.connect(f"file:{_db3(bag)}?mode=ro", uri=True)
    topics = {name: (tid, typ) for tid, name, typ in con.execute("select id,name,type from topics")}
    sources, info_stamps = [], np.array([])
    for key, name in TOPICS.items():
        tid, typ = topics[name]
        cls = get_message(typ)
        t, xy, yaw = [], [], []
        for (data,) in con.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
            m = deserialize_message(data, cls)
            t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            xy.append((m.pose.pose.position.x, m.pose.pose.position.y))
            yaw.append(_yaw(m.pose.pose.orientation))
        sources.append(Source(key, np.array(t), np.array(xy), np.array(yaw)))
    tid, typ = topics[RGB_INFO_TOPIC]
    cls = get_message(typ)
    stamps = []
    for (data,) in con.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
        m = deserialize_message(data, cls)
        stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    info_stamps = np.array(sorted(set(stamps)))
    return sources, info_stamps


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    for key, value in DEFAULT_PARAMS.items():
        ap.add_argument(f"--{key.replace('_', '-')}", type=float, default=value)
    args = ap.parse_args(argv)
    if args.out.exists() and any(args.out.iterdir()):
        print(f"Refusing to write into non-empty {args.out}", file=sys.stderr)
        return 2
    args.out.mkdir(parents=True, exist_ok=True)
    params = {k: getattr(args, k) for k in DEFAULT_PARAMS}
    sources, info_stamps = load(args.bag)
    origin = float(min(s.t[0] for s in sources if len(s.t)))
    origin = float(info_stamps[0]) if len(info_stamps) else origin
    result = analyze_sources(sources, params)
    report = summarize(result, image_stamps_s=info_stamps, t_origin=origin)
    report["bag"] = str(args.bag)
    report["image_stamps"] = {
        "count": int(len(info_stamps)), "first_s": float(info_stamps[0] - origin), "last_s": float(info_stamps[-1] - origin),
        "gaps_gt_1s": [[float(a - origin), float(b - origin)] for a, b in zip(info_stamps[:-1], info_stamps[1:]) if b - a > 1.0],
    }
    for seg in report["segments"]:
        seg["start_ns"] = int(round(seg["start_abs_s"] * 1e9))
        seg["end_ns"] = int(round(seg["end_abs_s"] * 1e9))
    report["method"] = (
        "No command topics are used. Validity = single-source kinematic plausibility + data continuity + "
        "cross-source windowed speed/heading consistency (origin independent) with majority adjudication; "
        "segments are never merged across discontinuities."
    )
    (args.out / "odometry_validity.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    grid = result["grid"]
    names = list(result["valid"])
    with (args.out / "odometry_validity_timeline.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_rel_s"] + [f"{n}_speed_mps" for n in names] + [f"{n}_dyaw_deg" for n in names]
                   + [f"{n}_valid" for n in names] + [f"{n}_reasons" for n in names])
        for k, g in enumerate(grid):
            w.writerow([f"{g - origin:.2f}"]
                       + [("" if not np.isfinite(result['motion'][n][0][k]) else f"{result['motion'][n][0][k]:.3f}") for n in names]
                       + [("" if not np.isfinite(result['motion'][n][1][k]) else f"{result['motion'][n][1][k]:.2f}") for n in names]
                       + [int(result["valid"][n][k]) for n in names]
                       + [";".join(sorted(result["reasons"][n][k])) for n in names])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    colors = {"primary_odom": "tab:blue", "wheel_odom": "tab:orange", "zed_odom": "tab:green"}
    for n in names:
        axes[0].plot(grid - origin, result["motion"][n][0], label=n, color=colors[n], lw=1)
    axes[0].axhline(params["max_speed_mps"], color="r", ls="--", lw=0.8, label="max plausible speed")
    axes[0].set_ylim(0, 4)
    axes[0].set_ylabel("speed over 1 s window (m/s)")
    axes[0].legend(fontsize=8)
    for i, n in enumerate(names):
        for a, b in report["sources"][n]["valid_intervals_s"]:
            axes[1].barh(i, b - a, left=a, color=colors[n], height=0.6)
    for seg in report["segments"]:
        axes[1].axvspan(seg["start_s"], seg["end_s"], color="gray", alpha=0.2)
        axes[1].text(seg["start_s"], len(names) - 0.4, f"seg {seg['segment_id']}", fontsize=8)
    axes[1].set_yticks(range(len(names)))
    axes[1].set_yticklabels(names)
    axes[1].set_xlabel("t from first image (s); bars = valid intervals; gray = common-support segments")
    plt.tight_layout()
    plt.savefig(args.out / "odometry_validity.png", dpi=130)
    print(json.dumps({"segments": report["segments"], "out": str(args.out)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
