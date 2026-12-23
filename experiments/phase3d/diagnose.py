"""Read-only Phase 3D rosbag2/SQLite analysis. No ROS node, replay or command."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sqlite3
from contextlib import closing
from xml.etree import ElementTree as ET

import numpy as np
import shapely
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .audit import project, xy, read, distances
from .footprint import truth
from .navigation import TOPICS


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))


def pose(p):
    return [p.position.x, p.position.y, yaw(p.orientation)]


def decode(topic, msg, t):
    row = {"receive_ns": t}
    if hasattr(msg, "header"):
        h = msg.header
        row.update(stamp_ns=h.stamp.sec * 10**9 + h.stamp.nanosec, frame=h.frame_id)
    if hasattr(msg, "poses"):
        row["path"] = [pose(p.pose) for p in msg.poses]
        if any(p.header.frame_id not in ("", row["frame"]) for p in msg.poses):
            raise ValueError(f"Mixed frames in {topic}")
    elif hasattr(msg, "twist"):
        row.update(
            pose=pose(msg.pose.pose),
            child=msg.child_frame_id,
            vx=msg.twist.twist.linear.x,
            wz=msg.twist.twist.angular.z,
        )
    elif hasattr(msg, "linear"):
        row.update(vx=msg.linear.x, vy=msg.linear.y, wz=msg.angular.z)
    elif hasattr(msg, "point"):
        row["point"] = [msg.point.x, msg.point.y, msg.point.z]
    elif hasattr(msg, "polygon"):
        row["polygon"] = [[p.x, p.y] for p in msg.polygon.points]
    elif hasattr(msg, "orientation"):
        row.update(yaw=yaw(msg.orientation), wz=msg.angular_velocity.z)
    elif hasattr(msg, "transforms"):
        row["edges"] = [
            [
                tr.header.frame_id,
                tr.child_frame_id,
                tr.header.stamp.sec * 10**9 + tr.header.stamp.nanosec,
            ]
            for tr in msg.transforms
        ]
    elif hasattr(msg, "status"):
        row.update(
            status=msg.status.status,
            lat=msg.latitude if math.isfinite(msg.latitude) else None,
            lon=msg.longitude if math.isfinite(msg.longitude) else None,
        )
    elif hasattr(msg, "info") and hasattr(msg, "data"):
        cells = np.asarray(msg.data)
        row.update(
            occupied=int(np.sum(cells >= 99)),
            unknown=int(np.sum(cells < 0)),
            resolution=msg.info.resolution,
        )
    elif hasattr(msg, "clock"):
        row["stamp_ns"] = msg.clock.sec * 10**9 + msg.clock.nanosec
    return row


def extract(db, out, start, end):
    streams = {}
    quality = {}
    with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
        if conn.execute("pragma quick_check").fetchone() != ("ok",):
            raise ValueError("Invalid bag database")
        for topic, kind in TOPICS.items():
            rows = []
            for n, actual in conn.execute(
                "select id,type from topics where name=?", (topic,)
            ):
                if actual != kind:
                    raise ValueError(f"{topic} has unexpected type {actual}")
                cls = get_message(kind)
                for t, blob in conn.execute(
                    "select timestamp,data from messages where topic_id=? order by id",
                    (n,),
                ):
                    if start <= t <= end or topic == "/tf_static":
                        rows.append(decode(topic, deserialize_message(blob, cls), t))
            streams[topic] = rows
            receive = np.array([r["receive_ns"] for r in rows], dtype=np.int64)
            stamps = np.array(
                [r.get("stamp_ns", r["receive_ns"]) for r in rows], dtype=np.int64
            )
            backwards = int(np.sum((np.diff(receive) < 0) | (np.diff(stamps) < 0)))
            optional = topic.endswith("_updates")
            status = (
                "PASS" if rows and not backwards else ("WARN" if optional else "FAIL")
            )
            if rows:
                if topic in ("/global_odom", "/plan") and any(
                    r["frame"] != "map" for r in rows
                ):
                    status = "FAIL"
                if topic == "/global_odom" and any(
                    r["child"] != "base_link" for r in rows
                ):
                    status = "FAIL"
                if topic.endswith("/fix") and any(
                    r["status"] < 0 or r["lat"] is None or r["lon"] is None
                    for r in rows
                ):
                    status = "FAIL"
                if topic in (
                    "/plan",
                    "/received_global_plan",
                    "/lookahead_collision_arc",
                ) and not any(r["path"] for r in rows):
                    status = "FAIL"
                if topic != "/tf_static" and np.any(stamps <= 0):
                    status = "FAIL"
                with (out / (topic[1:].replace("/", "__") + ".jsonl")).open("x") as f:
                    for r in rows:
                        print(json.dumps(r, allow_nan=False), file=f)
            gaps = np.diff(np.r_[start, receive, end])
            quality[topic] = dict(
                status=status,
                count=len(rows),
                backwards=backwards,
                first_ns=int(receive[0]) if rows else None,
                last_ns=int(receive[-1]) if rows else None,
                rate_hz=len(rows) * 1e9 / (end - start),
                max_receive_gap_s=float(gaps.max() / 1e9),
                max_abs_skew_ms=float(np.abs(stamps - receive).max() / 1e6)
                if rows and "stamp_ns" in rows[0]
                else None,
            )
            if (
                topic in ("/global_odom", "/wildboar_sim/odom", "/clock")
                and gaps.max() > 500000000
            ):
                quality[topic]["status"] = "FAIL"
    return streams, quality


def compare(streams, gt, goals, offset):
    """Match the latest received global path to its terminal goal and directed leg."""
    plans = streams["/plan"]
    rows = []
    cursor = 0
    leg = None
    channels = {
        "/cmd_vel_nav": "nav",
        "/wildboar_sim/cmd_vel": "smooth",
        "/received_global_plan": "local",
    }
    times = {
        key: np.array([r["receive_ns"] for r in streams.get(key, [])])
        for key in channels
    }
    for od in streams["/global_odom"]:
        t = od["stamp_ns"]
        while cursor < len(plans) and plans[cursor]["receive_ns"] <= od["receive_ns"]:
            plan = plans[cursor]
            cursor += 1
            leg = None
            if len(plan["path"]) < 2 or plan["frame"] != "map":
                continue
            path = np.asarray(plan["path"])[:, :2]
            matches = np.flatnonzero(np.linalg.norm(goals - path[-1], axis=1) <= 0.06)
            if len(matches) != 1 or matches[0] == 0:
                continue
            k = int(matches[0])
            a, b = goals[k - 1 : k + 1]
            d = b - a
            normal = np.array([-d[1], d[0]]) / np.linalg.norm(d)
            err = (path - a) @ normal
            leg = (k, a, normal, float(err[abs(err).argmax()]), cursor - 1)
        if leg is None or od["frame"] != "map" or od["child"] != "base_link":
            continue
        k, a, normal, peak, revision = leg
        est = np.array(od["pose"][:2])
        row = dict(
            stamp_ns=t,
            goal=k,
            plan_revision=revision,
            plan_peak_m=peak,
            estimate_xte_m=float((est - a) @ normal),
            truth_xte_m=None,
            localization_m=None,
            yaw_error_rad=None,
            clearance_m=None,
            truth_dt_ns=None,
        )
        row["global_track_distance_m"] = float(distances(est[None, :], path).min())
        row["plan_age_s"] = (od["receive_ns"] - plans[revision]["receive_ns"]) * 1e-9
        row["estimated_yaw_rad"] = od["pose"][2]
        row["leg_yaw_rad"] = math.atan2(-normal[0], normal[1])
        row["estimated_wz"] = od.get("wz")
        for topic, prefix in channels.items():
            n = np.searchsorted(times[topic], od["receive_ns"], side="right") - 1
            r = streams[topic][n] if n >= 0 else None
            age = (od["receive_ns"] - r["receive_ns"]) * 1e-9 if r else None
            row[prefix + "_age_s"] = age
            if age is None or age > 0.5:
                r = None
            if prefix == "local":
                row["local_reference_distance_m"] = None
                if r and len(r["path"]) >= 2 and r["frame"] in ("map", "base_link"):
                    center = est if r["frame"] == "map" else np.zeros(2)
                    row["local_reference_distance_m"] = float(
                        distances(center[None, :], np.array(r["path"])[:, :2]).min()
                    )
            else:
                for key in ("vx", "wz"):
                    row[prefix + "_" + key] = r[key] if r else None
        j = np.searchsorted(gt[:, 0], t)
        sample = min(gt[max(0, j - 1) : j + 1], key=lambda v: abs(v[0] - t))
        if abs(sample[0] - t) <= 10000000:
            actual = sample[1:3] + offset
            row.update(
                truth_xte_m=float((actual - a) @ normal),
                localization_m=float(np.linalg.norm(actual - est)),
                yaw_error_rad=math.remainder(od["pose"][2] - sample[3], math.tau),
                clearance_m=float(sample[4]),
                truth_dt_ns=int(sample[0] - t),
            )
        rows.append(row)
    return rows


def measured(data):
    """Accept an independently measured, identified perimeter in base_link metres."""
    if (
        data.get("frame") != "base_link"
        or data.get("units") != "m"
        or not all(
            isinstance(data.get(k), str) and data[k].strip()
            for k in ("robot_id", "measurement_id")
        )
    ):
        raise ValueError(
            "Measured boundary requires robot_id, measurement_id, base_link and metres"
        )
    points = np.array(data.get("xy"), dtype=float)
    if (
        points.ndim != 2
        or len(points) < 3
        or points.shape[1] != 2
        or not np.isfinite(points).all()
    ):
        raise ValueError("Invalid measured coordinates")
    poly = shapely.Polygon(points)
    if not poly.is_valid or not poly.contains(shapely.Point(0, 0)):
        raise ValueError("Invalid measured perimeter")
    return data


def diagnose(run, out, measured_path=None):
    nav = run / "navigation"
    meta = read(nav / "capture.json")
    for filename, digest in meta["sha256"].items():
        if hashlib.sha256((nav / filename).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Changed input {filename}")
    execution = next(run.glob("studio_sessions/*/execution/execution_result.json"))
    result = read(execution)
    if (
        not result.get("accepted")
        or (execution.parent / "waypoints.yaml").read_bytes()
        != (nav / "waypoints.yaml").read_bytes()
    ):
        raise ValueError("Unaccepted action or changed GPS mission")
    start, end = result["dispatch_ns"], result["terminal_ns"]
    if not 0 < start < end:
        raise ValueError("Invalid dispatch interval")
    (db,) = list((nav / "bag").glob("*.db3"))
    if not (nav / "bag/metadata.yaml").is_file():
        raise ValueError("Incomplete bag")
    out.mkdir(parents=True, exist_ok=False)
    streams, quality = extract(db, out, start, end)
    goals = result["goals_map"]
    mp = np.array([[g["map_x"], g["map_y"]] for g in goals])
    ref = ET.parse(run / "world/track.world")
    origin = [
        float(ref.findtext(".//spherical_coordinates/" + tag))
        for tag in ("latitude_deg", "longitude_deg")
    ]
    route = yaml.safe_load((nav / "waypoints.yaml").read_text())["waypoints"]
    enu = project(origin, xy(route))
    reduced = project(origin, xy(goals))
    if not np.allclose(
        enu[[g["source_indices"][0] for g in goals]], reduced, atol=1e-5, rtol=0
    ):
        raise ValueError("GPS source mismatch")
    offset = np.median(mp - reduced, axis=0)
    residual = float(np.max(np.linalg.norm(mp - reduced - offset, axis=1)))
    np.savetxt(
        out / "gps_enu.csv", enu, delimiter=",", header="east_m,north_m", comments=""
    )
    (out / "dispatch.json").write_text(
        json.dumps(
            {
                k: result[k]
                for k in ("dispatch_ns", "terminal_ns", "goals_map", "goal_transitions")
            },
            indent=2,
        )
    )
    fp = read(nav / "jabali_collision.json")
    if measured_path is not None:
        fp = measured(read(measured_path))
    (out / "footprint.json").write_text(json.dumps(fp, indent=2))
    gt, summary = truth(run, fp, start, end)
    summary["footprint_source"] = "measured_input" if measured_path else "urdf_envelope"
    np.savetxt(
        out / "truth.csv",
        gt,
        delimiter=",",
        header="stamp_ns,east_m,north_m,yaw_rad,gap_m,sdf_plant_index",
        comments="",
        fmt=["%.0f", "%.9f", "%.9f", "%.9f", "%.9f", "%.0f"],
    )
    issues = [k for k, q in quality.items() if q["status"] == "FAIL"]
    edges = {}
    for row in streams["/tf"]:
        for a, b, stamp in row["edges"]:
            edges.setdefault((a, b), []).append(stamp)
    summary["tf_max_gap_s"] = {}
    for edge in (("map", "odom"), ("odom", "base_link")):
        if edge not in edges:
            issues.append("missing TF " + " -> ".join(edge))
        else:
            stamps = np.asarray(edges[edge])
            max_gap = float(np.diff(np.r_[start, stamps, end]).max() / 1e9)
            summary["tf_max_gap_s"][" -> ".join(edge)] = max_gap
            if np.any(np.diff(stamps) < 0) or max_gap > 0.5:
                issues.append("TF timing " + " -> ".join(edge))
    if residual > 0.01:
        issues.append("map axes or scale mismatch")
    if gt[0, 0] - start > 1e7 or end - gt[-1, 0] > 1e7 or summary["max_gap_ms"] > 10:
        issues.append("truth coverage")
    rows = [] if residual > 0.01 else compare(streams, gt, mp, offset)
    if rows:
        with (out / "comparison.csv").open("x") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    if not rows or any(r["truth_dt_ns"] is None for r in rows):
        issues.append("incomplete time association")
    if not any(r["local_reference_distance_m"] is not None for r in rows):
        issues.append("unmatched controller reference")
    missing = sorted(set(range(1, len(goals))) - {r["goal"] for r in rows})
    if missing:
        issues.append(f"unmatched goal legs {missing}")
    if result["status"] != "MISSION_COMPLETE":
        issues.append("mission incomplete")
    summary.update(
        quality=quality,
        issues=issues,
        offset_m=offset.tolist(),
        registration_max_m=residual,
        matched_leg_samples=len(rows),
        total_estimates=len(streams["/global_odom"]),
    )
    (out / "quality.json").write_text(json.dumps(summary, indent=2, allow_nan=False))
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--measured-footprint", type=Path)
    args = parser.parse_args()
    report = diagnose(args.run, args.output, args.measured_footprint)
    print(json.dumps(report, indent=2))
    raise SystemExit(bool(report["issues"]))
