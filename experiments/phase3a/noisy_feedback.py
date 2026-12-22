"""Offline, sensor-only robust feedback replay for noisy Phase 3A bags.

Each recent GNSS fix is propagated causally to an odometry timestamp with
wheel speed and IMU heading. The component-wise median rejects isolated GNSS
outliers while retaining the controller's existing freshness bounds.
Ground truth is read only after the estimate CSV has been written, for scoring.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import sqlite3
from typing import Any

import numpy as np

from .feedback import measured_xy


def _angle_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _at(values: list[tuple[int, Any]], stamp_ns: int, max_age_ns: int,
        stamps: list[int] | None = None) -> Any | None:
    if stamps is None:
        stamps = [item[0] for item in values]
    i = bisect_right(stamps, stamp_ns) - 1
    if i < 0 or stamp_ns - stamps[i] > max_age_ns:
        return None
    return values[i][1]


def estimate_causal(
    registration: dict[str, Any],
    fixes: list[tuple[int, float, float]],
    imus: list[tuple[int, np.ndarray]],
    odoms: list[tuple[int, float, float]],
    imu_mount: np.ndarray,
    antenna_lever_body_m: np.ndarray,
    *,
    max_fix_age_ns: int = 250_000_000,
    propagation_window_ns: int = 600_000_000,
    max_imu_age_ns: int = 60_000_000,
    max_fixes: int = 5,
) -> list[dict[str, float | int]]:
    """Produce base poses from GNSS, IMU and wheel records only.

    Tuples are ``(stamp_ns, latitude, longitude)``, ``(stamp_ns, rotation)``,
    and ``(stamp_ns, forward_speed_mps, angular_speed_radps)``. All input
    streams must be monotonic. The estimator never receives sidecar pose data.
    """
    if max_fix_age_ns <= 0 or propagation_window_ns < max_fix_age_ns or max_fixes < 1:
        raise ValueError("invalid bounded propagation settings")
    if not fixes or not imus or len(odoms) < 2:
        raise ValueError("GNSS, IMU and at least two odometry records are required")
    for label, records in (("fix", fixes), ("IMU", imus), ("odometry", odoms)):
        stamps = [int(record[0]) for record in records]
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            raise ValueError(f"{label} timestamps must be strictly increasing")
    origin_yaw = float(registration["yaw"])
    cy, sy = math.cos(origin_yaw), math.sin(origin_yaw)
    mount = np.asarray(imu_mount, dtype=float)
    lever = np.asarray(antenna_lever_body_m, dtype=float)
    if mount.shape != (3, 3) or lever.shape != (3,) or not np.isfinite(mount).all() or not np.isfinite(lever).all():
        raise ValueError("invalid static sensor transform")
    imu_stamps = [int(item[0]) for item in imus]

    yaw_samples: list[float] = []
    valid_odom_indices: list[int] = []
    for i, (stamp_ns, speed, angular) in enumerate(odoms):
        orientation = _at(imus, int(stamp_ns), max_imu_age_ns, imu_stamps)
        if orientation is None or not all(math.isfinite(float(v)) for v in (speed, angular)):
            continue
        base_rot = np.asarray(orientation, dtype=float) @ mount.T
        yaw_world = math.atan2(float(base_rot[1, 0]), float(base_rot[0, 0]))
        yaw_samples.append(_angle_delta(yaw_world, origin_yaw))
        valid_odom_indices.append(i)
    if len(valid_odom_indices) < 2 or valid_odom_indices != list(range(valid_odom_indices[0], valid_odom_indices[-1] + 1)):
        raise ValueError("IMU/odometry stream has a gap beyond the freshness bound")
    valid_odom = [odoms[i] for i in valid_odom_indices]
    path = np.zeros((len(valid_odom), 2), dtype=float)
    for i in range(1, len(valid_odom)):
        t0, v0, _ = valid_odom[i - 1]
        t1, v1, _ = valid_odom[i]
        dt = (int(t1) - int(t0)) * 1e-9
        if dt <= 0 or dt > 0.1:
            raise ValueError("odometry propagation interval is outside the 100 ms bound")
        yaw_mid = yaw_samples[i - 1] + 0.5 * _angle_delta(yaw_samples[i], yaw_samples[i - 1])
        v_mid = 0.5 * (float(v0) + float(v1))
        path[i] = path[i - 1] + dt * v_mid * np.array([math.cos(yaw_mid), math.sin(yaw_mid)])

    fix_points: list[tuple[int, np.ndarray]] = []
    for stamp_ns, lat, lon in fixes:
        orientation = _at(imus, int(stamp_ns), max_imu_age_ns, imu_stamps)
        if orientation is None or not all(math.isfinite(float(v)) for v in (lat, lon)):
            continue
        base_rot = np.asarray(orientation, dtype=float) @ mount.T
        antenna_xy = measured_xy(registration, float(lat), float(lon))
        lever_world = base_rot @ lever
        # Match the existing Phase 3A antenna-to-base conversion convention.
        base_xy = np.array([
            antenna_xy[0] - cy * lever_world[0] - sy * lever_world[1],
            antenna_xy[1] + sy * lever_world[0] - cy * lever_world[1],
        ])
        fix_points.append((int(stamp_ns), base_xy))
    if not fix_points:
        raise ValueError("no time-aligned valid GNSS fixes")

    odom_times = [int(item[0]) for item in valid_odom]

    def path_at(stamp_ns: int) -> np.ndarray | None:
        if stamp_ns < odom_times[0] or stamp_ns > odom_times[-1]:
            return None
        j = bisect_right(odom_times, stamp_ns) - 1
        if j >= len(odom_times) - 1 or stamp_ns == odom_times[j]:
            return path[j].copy()
        frac = (stamp_ns - odom_times[j]) / (odom_times[j + 1] - odom_times[j])
        return path[j] + frac * (path[j + 1] - path[j])

    output: list[dict[str, float | int]] = []
    for i, ((stamp_ns, speed, angular), yaw) in enumerate(zip(valid_odom, yaw_samples)):
        t = int(stamp_ns)
        eligible = [(ft, xy) for ft, xy in fix_points
                    if max(0, t - ft) <= propagation_window_ns and ft <= t]
        if not eligible or t - eligible[-1][0] > max_fix_age_ns:
            continue
        candidates = []
        for ft, xy in eligible[-max_fixes:]:
            fix_path = path_at(ft)
            if fix_path is not None:
                candidates.append(xy + path[i] - fix_path)
        if not candidates:
            continue
        estimate_xy = np.median(np.asarray(candidates), axis=0)
        output.append({
            "stamp_ns": t,
            "x": float(estimate_xy[0]),
            "y": float(estimate_xy[1]),
            "yaw": float(yaw),
            "fix_age_s": (t - eligible[-1][0]) * 1e-9,
            "v": float(speed),
            "w": float(angular),
            "fixes_used": min(len(candidates), max_fixes),
        })
    if len(output) < 2:
        raise ValueError("fewer than two poses passed sensor freshness gates")
    return output


def _load_bag(bag: Path):
    from experiments.phase26.session import SIM, db3_for_bag, deserialize_message
    from experiments.phase23_minimum_acquisition.run import rotation, stamp
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, NavSatFix
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer
    from rclpy.time import Time

    db_path = db3_for_bag(bag)
    tf_buffer = Buffer()
    with sqlite3.connect(db_path.as_uri() + "?mode=ro", uri=True) as db:
        def messages(topic: str, typ):
            for raw, in db.execute(
                "SELECT data FROM messages JOIN topics ON topic_id=topics.id WHERE name=? ORDER BY timestamp,messages.id",
                (topic,),
            ):
                yield deserialize_message(raw, typ)

        for msg in messages("/tf_static", TFMessage):
            for edge in msg.transforms:
                tf_buffer.set_transform_static(edge, "phase3a-noisy-offline")
        imu_tf = tf_buffer.lookup_transform("base_link", "imu_link", Time()).transform
        gps_tf = tf_buffer.lookup_transform("base_link", "ublox_rtk_base_link", Time()).transform
        mount = rotation(imu_tf)
        p = gps_tf.translation
        lever = np.array([p.x, p.y, p.z], dtype=float)
        imus, fixes, odoms = [], [], []
        for msg in messages(SIM["imu"], Imu):
            if msg.header.frame_id == "imu_link" and msg.orientation_covariance[0] != -1:
                imus.append((stamp(msg), rotation(msg)))
        for msg in messages(SIM["gnss_fix"], NavSatFix):
            if msg.status.status >= 0 and msg.header.frame_id == "ublox_rtk_base_link":
                fixes.append((stamp(msg), float(msg.latitude), float(msg.longitude)))
        for msg in messages(SIM["odom"], Odometry):
            tw = msg.twist.twist
            odoms.append((stamp(msg), float(tw.linear.x), float(tw.angular.z)))
    imus.sort(key=lambda x: x[0]); fixes.sort(key=lambda x: x[0]); odoms.sort(key=lambda x: x[0])
    return fixes, imus, odoms, mount, lever, db_path


def _write_estimate(path: Path, rows: list[dict[str, float | int]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["stamp_ns", "x", "y", "yaw", "fix_age_s", "v", "w", "fixes_used"])
        writer.writeheader(); writer.writerows(rows)


def _score_after_estimation(
    rows: list[dict[str, float | int]], run: Path, evaluation_stamps_ns: np.ndarray
) -> dict[str, float | int]:
    """Post-estimation only: compare sensor output with the independent pose sidecar."""
    from .evaluation.trajectory import _odom_to_field_poses, pose_field, read_numeric_csv
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines() if line.strip()]
    starts = [e for e in events if e.get("event") == "mission_start"]
    ends = [e for e in events if e.get("event") in {"mission_complete", "mission_failed", "stop_unverified"}]
    if len(starts) != 1 or not ends:
        raise ValueError("S07 run lacks a unique mission interval")
    mission_lo, mission_hi = int(starts[0]["sim_stamp_ns"]), int(ends[-1]["sim_stamp_ns"])
    poses, _ = read_numeric_csv(run / "world/poses.csv", ("stamp_ns", "bx", "by", "bqx", "bqy", "bqz", "bqw"))
    stamps = np.array([int(r["stamp_ns_int"]) for r in poses], dtype=np.int64)
    raw_truth = np.array([[r["bx"], r["by"], math.atan2(2*(r["bqw"]*r["bqz"]+r["bqx"]*r["bqy"]),
                                                        1-2*(r["bqy"]**2+r["bqz"]**2))] for r in poses])
    gt = json.loads((run / "world/ground_truth.json").read_text())
    truth = pose_field(raw_truth[:, 0], raw_truth[:, 1], raw_truth[:, 2], float(gt["field"]["heading_deg"]))
    comparison = json.loads((run.parent / "score/comparison.json").read_text())
    b = np.asarray(comparison["poses"], dtype=float)
    row_stamps = np.array([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
    row_est_local = np.array([[r["x"], r["y"], r["yaw"]] for r in rows])
    row_est = _odom_to_field_poses(row_est_local, b[0])
    t = np.asarray(evaluation_stamps_ns, dtype=np.int64)
    if len(t) < 2 or np.any(np.diff(t) <= 0) or t[0] < mission_lo or t[-1] > mission_hi:
        raise ValueError("common evaluation stamps must lie within the mission interval")
    est = np.column_stack([
        np.interp(t, row_stamps, row_est[:, 0]),
        np.interp(t, row_stamps, row_est[:, 1]),
        np.interp(t, row_stamps, np.unwrap(row_est[:, 2])),
    ])
    tx = np.interp(t, stamps, truth[:, 0]); ty = np.interp(t, stamps, truth[:, 1])
    tyaw = np.interp(t, stamps, np.unwrap(truth[:, 2]))
    xy = np.hypot(est[:, 0]-tx, est[:, 1]-ty)
    yaw = np.array([_angle_delta(a, b) for a, b in zip(est[:, 2], tyaw)])
    max_i = int(np.argmax(xy))
    return {"samples": int(len(t)), "xy_rmse_m": float(np.sqrt(np.mean(xy**2))),
            "xy_p95_m": float(np.percentile(xy, 95)), "xy_max_m": float(xy[max_i]),
            "xy_max_stamp_ns": int(t[max_i]),
            "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(yaw**2))))}


def replay(
    run: Path,
    output: Path,
    *,
    propagation_window_ns: int = 300_000_000,
    max_fixes: int = 2,
) -> dict[str, Any]:
    registration = json.loads((run / "registration.json").read_text())
    fixes, imus, odoms, mount, lever, bag_file = _load_bag(run / "bag")
    rows = estimate_causal(registration, fixes, imus, odoms, mount, lever,
                           propagation_window_ns=propagation_window_ns, max_fixes=max_fixes)
    _write_estimate(output / "estimate.csv", rows)
    # Sidecar is first accessed below, after the operational estimate is persisted.
    from .evaluation.trajectory import read_numeric_csv
    before_rows, _ = read_numeric_csv(
        run / "estimate.csv", ("stamp_ns", "x", "y", "yaw", "fix_age_s", "v", "w"))
    pre_rows = [{k: r[k] for k in ("stamp_ns", "x", "y", "yaw")} for r in before_rows]
    baseline_stamps = np.array([int(r["stamp_ns_int"]) for r in before_rows], dtype=np.int64)
    refined_stamps = np.array([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines() if line.strip()]
    mission_lo = int(next(e["sim_stamp_ns"] for e in events if e.get("event") == "mission_start"))
    terminal = [e for e in events if e.get("event") in {"mission_complete", "mission_failed", "stop_unverified"}]
    mission_hi = int(terminal[-1]["sim_stamp_ns"])
    common_stamps = np.intersect1d(baseline_stamps, refined_stamps)
    common_stamps = common_stamps[(common_stamps >= mission_lo) & (common_stamps <= mission_hi)]
    pre = _score_after_estimation(pre_rows, run, common_stamps)
    post = _score_after_estimation(rows, run, common_stamps)
    wp21_start = [e for e in events if e.get("event") == "waypoint_started"
                  and int(e.get("waypoint_sequence", -1)) == 21]
    wp21_metrics = None
    if wp21_start:
        lo = int(wp21_start[0]["sim_stamp_ns"])
        next_events = [e for e in events if int(e.get("sim_stamp_ns", 0)) > lo and
                       ((e.get("event") == "waypoint_started" and int(e.get("waypoint_sequence", -1)) != 21)
                        or e.get("event") in {"mission_complete", "mission_failed", "stop_unverified"})]
        hi = int(next_events[0]["sim_stamp_ns"]) if next_events else mission_hi
        interval = common_stamps[(common_stamps >= lo) & (common_stamps <= hi)]
        if len(interval) >= 2:
            wp21_metrics = {"start_ns": lo, "end_ns": hi,
                            "baseline_operational_estimate": _score_after_estimation(pre_rows, run, interval),
                            "refined_estimate": _score_after_estimation(rows, run, interval)}
    result = {"input_bag_sha256": hashlib.sha256(bag_file.read_bytes()).hexdigest(),
              "estimator": "causal_wheel_imu_propagation_median_of_recent_gnss_fixes",
              "bounds": {"fresh_fix_age_ms": 250, "propagation_window_ms": propagation_window_ns / 1e6,
                         "max_fixes": max_fixes},
              "evaluation": {"window": "S07 mission_start through terminal event", "common_odometry_samples": int(len(common_stamps))},
              "wp21_interval": wp21_metrics,
              "baseline_operational_estimate": pre, "refined_estimate": post,
              "delta_xy_rmse_m": post["xy_rmse_m"] - pre["xy_rmse_m"]}
    output.mkdir(parents=True, exist_ok=True)
    (output / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    print(json.dumps(replay(args.run.resolve(), args.output.resolve()), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
