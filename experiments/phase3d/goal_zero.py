"""Offline Goal 0 diagnostics from recorded SQLite bags, logs and evaluation truth.

No ROS graph is opened. Wall-to-simulation time interpolation is approximate.
Usage: python -m experiments.phase3d.goal_zero RUN_DIRECTORY
"""

import argparse
from contextlib import closing
import csv
import json
import math
from pathlib import Path
import re
import sqlite3
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .audit import project


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def nearest_indices(times, queries):
    """Nearest sample indices for sorted nonempty timestamps."""
    times = np.asarray(times)
    if not len(times):
        raise ValueError("Empty sample timestamps")
    right = np.clip(np.searchsorted(times, queries), 0, len(times) - 1)
    left = np.maximum(right - 1, 0)
    return np.where(abs(times[left] - queries) <= abs(times[right] - queries), left, right)


def log_events(text):
    events = []
    pattern = re.compile(r"\[(\d+\.\d+)\]")
    for line in text.splitlines():
        stamp = pattern.search(line)
        if not stamp:
            continue
        label = None
        if "Begin navigating from current location" in line:
            label = "navigate_begin"
        elif "clear entirely the local_costmap" in line:
            label = "local_clear"
        elif "clear entirely the global_costmap" in line:
            label = "global_clear"
        elif "[follow_path]" in line and "Aborting handle" in line:
            label = "follow_path_abort"
        elif "Client requested to cancel" in line:
            label = "cancel"
        elif "Failed to get result for follow_path" in line:
            label = "follow_path_result_error"
        elif "missed deadline to stop" in line:
            label = "stop_deadline"
        if label:
            events.append((float(stamp.group(1)), label))
    return events


def wall_to_sim(wall, wall_start, wall_end, sim_start, sim_end):
    if wall_end <= wall_start or sim_end <= sim_start:
        raise ValueError("Invalid clock anchors")
    return int(sim_start + (wall - wall_start) / (wall_end - wall_start) * (sim_end - sim_start))


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return None
    return dict(count=len(a), min=float(a.min()), median=float(np.median(a)), max=float(a.max()))


def read_bag(db, start, end):
    topics = ("/global_odom", "/cmd_vel_nav", "/wildboar_sim/cmd_vel", "/plan", "/received_global_plan")
    result = {topic: [] for topic in topics}
    with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
        for topic in topics:
            for topic_id, kind in conn.execute("select id,type from topics where name=?", (topic,)):
                cls = get_message(kind)
                for t, blob in conn.execute(
                    "select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp,id",
                    (topic_id, start, end),
                ):
                    msg = deserialize_message(blob, cls)
                    if topic == "/global_odom":
                        if msg.header.frame_id != "map" or msg.child_frame_id != "base_link":
                            raise ValueError("Global odometry must be map -> base_link")
                        p = msg.pose.pose
                        stamp = msg.header.stamp
                        result[topic].append((stamp.sec * 10**9 + stamp.nanosec, p.position.x, p.position.y, yaw(p.orientation)))
                    elif topic in ("/cmd_vel_nav", "/wildboar_sim/cmd_vel"):
                        result[topic].append((t, msg.linear.x, msg.linear.y, msg.angular.z))
                    else:
                        result[topic].append((t, len(msg.poses)))
    return result


def compare_pose(odom, truth, map_offset, goal, max_dt_ns=20_000_000, tolerances=None):
    """Truth is [sim_ns, world_x, world_y, world_yaw]; map = world + offset."""
    odom = np.asarray(odom, dtype=float)
    truth = np.asarray(truth, dtype=float)
    if not len(odom) or not len(truth):
        return {"matched": 0}
    ix = nearest_indices(truth[:, 0], odom[:, 0])
    actual = truth[ix]
    dt = abs(actual[:, 0] - odom[:, 0])
    ok = dt <= max_dt_ns
    if not np.any(ok):
        return {"matched": 0, "unmatched": len(odom)}
    est, actual = odom[ok], actual[ok]
    gt_xy = actual[:, 1:3] + np.asarray(map_offset)
    goal_xy = np.asarray(goal[:2])
    goal_yaw = goal[2]
    wrap = lambda a: np.arctan2(np.sin(a), np.cos(a))
    result = dict(
        matched=int(ok.sum()), unmatched=int((~ok).sum()),
        max_pair_dt_ms=float(dt[ok].max() / 1e6),
        localization_distance_m=stats(np.linalg.norm(est[:, 1:3] - gt_xy, axis=1)),
        localization_yaw_abs_deg=stats(abs(np.degrees(wrap(est[:, 3] - actual[:, 3])))),
        ekf_goal_distance_m=stats(np.linalg.norm(est[:, 1:3] - goal_xy, axis=1)),
        truth_goal_distance_m=stats(np.linalg.norm(gt_xy - goal_xy, axis=1)),
        ekf_goal_yaw_abs_deg=stats(abs(np.degrees(wrap(est[:, 3] - goal_yaw)))),
        truth_goal_yaw_abs_deg=stats(abs(np.degrees(wrap(actual[:, 3] - goal_yaw)))),
    )
    if tolerances is not None:
        xy_tol, yaw_tol = tolerances
        distance = np.linalg.norm(est[:, 1:3] - goal_xy, axis=1)
        angle = abs(wrap(est[:, 3] - goal_yaw))
        inside = distance <= xy_tol
        nearest = int(distance.argmin())
        result["ekf_goal_tolerance"] = dict(
            xy_m=xy_tol, yaw_rad=yaw_tol,
            samples_inside_xy=int(inside.sum()),
            samples_inside_both=int((inside & (angle <= yaw_tol)).sum()),
            min_yaw_error_inside_xy_deg=float(np.degrees(angle[inside].min())) if inside.any() else None,
            yaw_error_at_closest_xy_deg=float(np.degrees(angle[nearest])),
            note="Simultaneous sample test; stateful goal checker may latch XY earlier.",
        )
    return result


def command_summary(rows, after_ns):
    selected = [r for r in rows if after_ns is not None and r[0] >= after_ns]
    moving = [r for r in selected if math.hypot(r[1], r[2]) > 1e-3 or abs(r[3]) > 1e-3]
    return dict(total=len(rows), after_clear=len(selected) if after_ns is not None else None,
                nonzero_after_clear=len(moving) if after_ns is not None else None,
                max_linear_after_clear_mps=max((math.hypot(r[1], r[2]) for r in selected), default=None),
                max_angular_after_clear_rps=max((abs(r[3]) for r in selected), default=None))


def analyze(run):
    nav = run / "navigation"
    result = json.loads(next(run.glob("studio_sessions/*/execution/execution_result.json")).read_text())
    start, end = result["dispatch_ns"], result["terminal_ns"]
    if not 0 < start < end:
        raise ValueError("Invalid execution interval")
    goal = result["goals_map"][0]
    gx, gy = goal["map_x"], goal["map_y"]
    qx, qy, qz, qw = goal["quaternion_xyzw"]
    goal_yaw = yaw(type("Quaternion", (), dict(x=qx, y=qy, z=qz, w=qw)))
    root = ET.parse(run / "world/track.world")
    origin = [float(root.findtext(".//spherical_coordinates/" + k)) for k in ("latitude_deg", "longitude_deg")]
    goals = result["goals_map"]
    enu = project(origin, [[g["latitude"], g["longitude"]] for g in goals])
    mapped = np.array([[g["map_x"], g["map_y"]] for g in goals])
    offset = np.median(mapped - enu, axis=0)
    residual = float(np.linalg.norm(mapped - enu - offset, axis=1).max())
    if residual > 0.05:
        raise ValueError(f"Map/world translation unsupported, residual {residual:.3f} m")
    events = log_events((run / "nav2.log").read_text())
    begins = [t for t, k in events if k == "navigate_begin"]
    cancels = [t for t, k in events if k == "cancel"]
    clear = [t for t, k in events if k == "local_clear"]
    clear_ns = None
    if begins and cancels and clear and begins[0] <= clear[0] <= cancels[0]:
        clear_ns = wall_to_sim(clear[0], begins[0], cancels[0], start, end)
    (db,) = (nav / "bag").glob("*.db3")
    # The first feedback for a subsequent goal bounds the Goal 0 interval.
    goal_end = next((t["observed_ns"] for t in result.get("goal_transitions", [])
                     if t["index"] > 0), end)
    streams = read_bag(db, start, goal_end)
    truth = []
    with (run / "world/poses.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            t = int(r["stamp_ns"])
            if start - 20_000_000 <= t <= end + 20_000_000:
                q = type("Quaternion", (), dict(x=float(r["bqx"]), y=float(r["bqy"]), z=float(r["bqz"]), w=float(r["bqw"])))
                truth.append((t, float(r["bx"]), float(r["by"]), yaw(q)))
    odom = streams["/global_odom"]
    config = yaml.safe_load((nav / "phase3c_nav2.yaml").read_text())
    checker = config["controller_server"]["ros__parameters"]["goal_checker"]
    tolerances = (float(checker["xy_goal_tolerance"]), float(checker["yaw_goal_tolerance"]))
    return dict(run=run.name, status=result.get("status"), completed_goals=result.get("completed_goals"),
                goal_index=0, goal_end_ns=goal_end, goal_map=[gx, gy, goal_yaw], map_translation_m=offset.tolist(),
                map_translation_residual_m=residual, local_clear_sim_ns_estimate=clear_ns,
                clock_alignment="linear interpolation between logged navigation begin and cancel; approximate",
                log_event_counts={k: sum(label == k for _, label in events) for k in
                                  ("navigate_begin", "local_clear", "global_clear", "follow_path_abort", "cancel", "follow_path_result_error", "stop_deadline")},
                pose=compare_pose(odom, truth, offset, [gx, gy, goal_yaw], tolerances=tolerances),
                commands={k: command_summary(streams[k], clear_ns) for k in ("/cmd_vel_nav", "/wildboar_sim/cmd_vel")},
                plan_messages={k: len(streams[k]) for k in ("/plan", "/received_global_plan")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.run), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
