"""Offline causal RGB-D evidence and independent window reconstruction."""
from bisect import bisect_right
from collections import defaultdict
from dataclasses import asdict
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
import tempfile
import time

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from geozigzag.phase2_field_planner import estimate_field_geometry, plan_mission_from_geometry
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts" / "phase2"))
import reconstruct_rgbd_bag as recon

BAGS = ("geozigzag_straight_20261210_125000", "geozigzag_roundtrip_20261210_125159",
        "geozigzag_roundtrip_20261210_125243")
CONFIG = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text())
TOPICS = CONFIG["topics"]
MAX_AGE = 100_000_000


def dump(path, payload):
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def stamp(msg):
    return int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)


def cdr_stamp(prefix):
    assert prefix[:2] == b"\0\1"
    sec, ns = struct.unpack_from("<iI", prefix, 4)
    return sec * 10**9 + ns


def rotation(obj):
    q = obj.orientation if hasattr(obj, "orientation") else obj.rotation
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def tilt(rot):
    return math.degrees(math.acos(float(np.clip(rot[2, 2], -1, 1))))


def xy(tf):
    return [tf.transform.translation.x, tf.transform.translation.y]


def earlier(entries, t, received):
    # The table is sorted by header time. A late delayed measurement cannot be
    # used merely because its header appears earlier in the offline recording.
    i = bisect_right(entries, (t, float("inf")), key=lambda e: e[:2])
    for entry in reversed(entries[:i]):
        if entry[1] <= received:
            return entry
    return None


def build_index(db, topics=TOPICS, body_edge=("odom", "base_footprint")):
    ids = dict(db.execute("select name,id from topics"))

    def messages(topic, query="data"):
        return db.execute(f"select id,timestamp,{query} from messages where topic_id=? order by timestamp,id",
                          (ids[topics[topic]],))

    images = {}
    for topic in ("rgb", "depth", "rgb_info", "depth_info"):
        rows = list(messages(topic, "substr(data,1,12)"))
        images[topic] = {cdr_stamp(raw): (ident, received) for ident, received, raw in rows}
        assert len(rows) == len(images[topic]), f"Duplicate stamp: {topic}"
    camera_edge = ("zed_camera_center", "zed_left_camera_frame")
    static = defaultdict(list)
    dynamic = defaultdict(list)
    for topic, table in (("tf_static", static), ("tf", dynamic)):
        for _, received, raw in messages(topic):
            for tf in deserialize_message(raw, TFMessage).transforms:
                edge = tf.header.frame_id, tf.child_frame_id
                if topic == "tf_static" or edge in {body_edge, camera_edge}:
                    table[edge].append((stamp(tf), received, tf))
    for table in (static, dynamic):
        for entries in table.values():
            entries.sort(key=lambda e: e[:2])
    imu = []
    for _, received, raw in messages("imu"):
        sample = deserialize_message(raw, Imu)
        q = recon._quat_valid_and_normalized(
            [sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w])
        if q is not None and sample.orientation_covariance[0] != -1:
            imu.append((stamp(sample), received, sample))
    imu.sort(key=lambda e: e[:2])
    return images, static, dynamic, imu


def frame(db, t, captures, static, dynamic, imu, *,
          required_edges=("odom->base_footprint", "zed_camera_center->zed_left_camera_frame"),
          compressed=False, projection_pose=None):
    start = time.perf_counter()
    # Pose cutoff uses only packet times associated with the exposure. Future
    # calibration arrival cannot expand the pose horizon.
    received = max(captures[k][t][1] for k in ("rgb", "depth"))
    result = {"stamp_ns": t, "receive_cutoff_ns": received, "pose": None, "records": [], "points": []}

    def finish(state):
        result["status"] = state
        result["frame_seconds"] = time.perf_counter() - start
        return result

    buf = Buffer()
    for edge, entries in static.items():
        fixed = earlier(entries, t, received)
        if fixed is not None:
            buf.set_transform_static(fixed[2], "recorded-static")
    dynamic_used = {}
    for edge, entries in dynamic.items():
        value = earlier(entries, t, received)
        if value is not None and t - value[0] <= MAX_AGE:
            buf.set_transform_static(value[2], "causal-hold")
            dynamic_used["->".join(edge)] = list(value[:2])
    result["dynamic_samples_ns"] = dynamic_used
    if not all(edge in dynamic_used for edge in required_edges):
        return finish("causal_pose_unavailable")
    body = buf.lookup_transform("odom", "base_link", Time())
    result["pose"] = dict(zip(("x_m", "y_m"), xy(body)))
    if any(t not in captures[k] for k in ("rgb_info", "depth_info")):
        return finish("calibration_unavailable")

    def get(topic, cls):
        ident, _ = captures[topic][t]
        raw, = db.execute("select data from messages where id=?", (ident,)).fetchone()
        return deserialize_message(raw, cls)

    rgb_cal = recon.camera_info_record(get("rgb_info", CameraInfo))
    depth_cal = recon.camera_info_record(get("depth_info", CameraInfo))
    if recon.camera_info_pair_difference(rgb_cal, depth_cal) is not None:
        return finish("calibration_mismatch")
    optical = rgb_cal["frame_id"]
    transform = buf.lookup_transform("odom", optical, Time())
    body_tilt = tilt(rotation(body.transform))
    imu_record = earlier(imu, t, received)
    imu_tilt = None
    if imu_record and t - imu_record[0] <= 250_000_000:
        result["imu_sample_ns"] = list(imu_record[:2])
        msg = imu_record[2]
        mount = buf.lookup_transform("base_link", msg.header.frame_id, Time())
        imu_tilt = tilt(rotation(msg) @ rotation(mount.transform).T)
    if max(body_tilt, imu_tilt or 0) > recon.MAX_ATTITUDE_TILT_DEG:
        return finish("attitude_rejected")
    if projection_pose is not None:
        pose = projection_pose(t, body, transform)
        if pose is None:
            return finish("independent_pose_unavailable")
        result["pose"], transform = pose
    if compressed:
        from sensor_msgs.msg import CompressedImage
        from geozigzag.survey_images import raw_rgb
        rgb = raw_rgb(get("rgb", CompressedImage))
    else:
        rgb = get("rgb", Image)
    depth = get("depth", Image)
    # The frozen extractor maps frame_index to a seed. Supplying the immutable
    # header stamp makes the stream independent of the retained indices.
    processed = recon.process_pair(t, rgb, depth, transform, rgb_cal)
    for rank, cluster in enumerate(processed["clusters"]):
        pts = recon.representative_points(cluster["points"])
        if len(pts) < 5:
            continue
        oid = f"{t}-{rank}"
        evidence, endpoint_records = recon.classify_cluster_endpoints(cluster, processed, transform, rgb_cal, oid, t, t)
        result["records"].append({
            "observation_id": oid, "timestamp_ns": t, "coordinate_frame": "odom",
            "direction_deg_local_odom": cluster["direction_deg"],
            "normal_offset_local_odom_m": cluster["normal_offset_local"],
            "span_m": cluster["span_m"], "rmse_m_preliminary": cluster["rmse_m"],
            "endpoint_extrema": cluster["endpoint_observations"],
            "endpoint_classifications": endpoint_records,
            "point_count_full": int(cluster["point_count_full"]),
            "point_count_serialized": len(pts),
        })
        result["points"].append({"observation_id": oid, "timestamp_ns": t,
                                 "points_odom_xyz_m": pts,
                                 "endpoint_evidence": [asdict(item) for item in evidence]})
    return finish("processed")


def extract(bag, out):
    out.mkdir(parents=True, exist_ok=True)
    file, = bag.glob("*.db3")
    start = time.perf_counter()
    with sqlite3.connect(file.as_uri() + "?mode=ro", uri=True) as db:
        captures, static, dynamic, imu = build_index(db)
        times = sorted(captures["rgb"].keys() & captures["depth"].keys())
        manifest = {"db3_sha256": digest(file), "metadata_sha256": digest(bag / "metadata.yaml"),
                    "indexed_pairs": len(times), "index_and_hash_s": time.perf_counter() - start}
        checks = [times[i] for i in (0, len(times)//2, len(times)-1)]
        for t in checks:
            received = max(captures[k][t][1] for k in ("rgb", "depth"))
            def prefix(entries):
                return [e for e in entries if e[0] <= t and e[1] <= received]
            full = frame(db, t, captures, static, dynamic, imu)
            truncated = frame(db, t, {k: {t: v[t]} if t in v else {} for k,v in captures.items()},
                              {k: prefix(v) for k,v in static.items()},
                              {k: prefix(v) for k,v in dynamic.items()}, prefix(imu))
            full.pop("frame_seconds")
            truncated.pop("frame_seconds")
            assert full == truncated, f"Frame {t} changes when future packets are excluded"
        manifest["prefix_equivalence_ns"] = checks
        with (out / "frames.jsonl").open("x") as stream:
            for t in times:
                stream.write(json.dumps(frame(db, t, captures, static, dynamic, imu), allow_nan=False) + "\n")
    manifest["extract_seconds"] = time.perf_counter() - start
    dump(out / "input.json", manifest)


def sparse(frames):
    """Estimate visible parallel lines without treating co-visible lines as repeat frames."""
    obs = [(r, np.asarray(p["points_odom_xyz_m"])[:, :2])
           for f in frames for r, p in zip(f["records"], f["points"])]
    if not obs:
        return {"status": "NO_VISIBLE_PATTERN"}
    best = None
    tol = CONFIG["reconstruction"]["orientation_tolerance_deg"]
    angles = np.array([r["direction_deg_local_odom"] for r, _ in obs])
    lengths = np.array([min(r["span_m"], 3.0) for r, _ in obs])
    for angle in range(180):
        match = np.abs((angles - angle + 90) % 180 - 90) <= tol
        score = float(lengths[match].sum())
        if best is None or score > best[0]:
            best = (score, angle, match)
    _, angle, match = best
    if not match.any():
        return {"status": "NO_VISIBLE_PATTERN"}
    delta = (angles[match] - angle + 90) % 180 - 90
    angle = float((angle + np.median(delta)) % 180)
    a = math.radians(angle)
    axis, normal = np.array([math.sin(a), math.cos(a)]), np.array([math.cos(a), -math.sin(a)])
    entries = []
    for keep, (r, pts) in zip(match, obs):
        if keep:
            entries.append((float(np.median(pts @ normal)), np.asarray(pts @ axis), r["timestamp_ns"]))
    entries.sort(key=lambda e:e[0])
    groups = []
    for entry in entries:
        if not groups or entry[0] - groups[-1][0][0] > .25:
            groups.append([])
        groups[-1].append(entry)
    walls = []
    for group in groups:
        longitudinal = np.concatenate([g[1] for g in group])
        low, high = map(float, np.quantile(longitudinal, [.05, .95]))
        if high-low >= .5:
            walls.append((float(np.median([g[0] for g in group])), low, high,
                          len({g[2] for g in group})))
    # Look for the supported contiguous regular chain; do not merge separate
    # chains across narrow spurious gaps or choose a gap using the reference.
    best_chain = None
    for i, j in itertools.combinations(range(len(walls)), 2):
        subset = walls[i:j+1]
        gaps = np.diff([w[0] for w in subset])
        overlap = min(w[2] for w in subset) - max(w[1] for w in subset)
        if min(gaps) < .65 or overlap < .5 or max(abs(gaps - np.median(gaps))) > .20:
            continue
        key = (len(subset), sum(w[3] for w in subset), overlap)
        if best_chain is None or key > best_chain[0]:
            best_chain = (key, subset, gaps)
    if best_chain is None:
        return {"status": "NO_VISIBLE_PATTERN"}
    _, subset, gaps = best_chain
    midpoint = (min(w[2] for w in subset) + max(w[1] for w in subset)) / 2
    anchor = axis * midpoint + normal * (subset[0][0] + subset[1][0]) / 2
    return {"status": "DIAGNOSTIC_MULTI_GAP" if len(gaps) >= 2 else "DIAGNOSTIC_SINGLE_GAP",
            "direction_deg": angle, "spacing_m": float(np.median(gaps)), "anchor_xy_m": anchor.tolist(),
            "wall_count": len(subset), "gap_mad_m": float(np.median(abs(gaps-np.median(gaps)))) if len(gaps)>1 else None,
            "orientation_mad_deg": float(np.median(abs(delta-np.median(delta)))) if len(delta)>1 else None,
            "wall_unique_frames": [w[3] for w in subset]}


def evaluate_window(frames, output):
    t = time.perf_counter()
    diagnostic = sparse(frames)
    diagnostic_s = time.perf_counter() - t
    t = time.perf_counter()
    records = [r for f in frames for r in f["records"]]
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "observations.jsonl"
        with path.open("w") as stream:
            for f in frames:
                for p in f["points"]:
                    stream.write(json.dumps(p) + "\n")
        poses = [f["pose"] for f in frames if f["pose"]]
        if len(poses) < 2:
            geometry = {"status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
                        "reason": "Fewer than two causal poses; configured minimum travel cannot be established."}
        else:
            geometry = estimate_field_geometry(
                {"observation_records": records, "odom_frame": "odom"},
                config=CONFIG, observations_jsonl=path, odom_poses=poses,
            )
        plan = (plan_mission_from_geometry(geometry["geometry_model"], config=CONFIG)
                if geometry["status"] == "GEOMETRY_READY" else None)
    output.update(geometry=geometry, planner=plan, diagnostic=diagnostic,
                  robust_fit_s=time.perf_counter()-t, diagnostic_fit_s=diagnostic_s,
                  estimated_replay_perception_s=sum(f["frame_seconds"] for f in frames),
                  valid_pairs=sum(f["status"]=="processed" for f in frames),
                  observation_count=len(records),
                  frames_first_ns=frames[0]["stamp_ns"], frames_last_ns=frames[-1]["stamp_ns"])
    return output


def windows(folder):
    frames = [json.loads(line) for line in (folder / "frames.jsonl").read_text().splitlines()]
    n = len(frames)

    def travel_series(start):
        cum = 0.
        prev = None
        sums = []
        for f in frames[start:]:
            p = f["pose"]
            if p is not None:
                v = [p["x_m"], p["y_m"]]
                if prev is not None:
                    cum += math.dist(prev, v)
                prev = v
            sums.append(cum)
        return sums

    matrix = []
    for pct in (0,25,50,75):
        i = (n-1)*pct//100
        travel = travel_series(i)
        requests = [("images", k, k if k <= len(travel) else None) for k in (1,2,5,10,20,50,100)]
        for d in (.25,.5,1,2,3,5):
            k = next((j+1 for j,x in enumerate(travel) if x >= d), None)
            requests.append(("distance", d, k))
        if pct == 0:
            requests.append(("complete", None, n))
        for kind,budget,k in requests:
            out = {"start_percent":pct,"kind":kind,"budget":budget,"n_images":k,
                   "distance_m": travel[k-1] if k else None}
            matrix.append(evaluate_window(frames[i:i+k], out) if k else out | {"status":"UNAVAILABLE_SUFFIX"})
    dump(folder / "windows.json", matrix)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--windows-only", action="store_true")
    args = p.parse_args()
    assert args.bag.name in BAGS
    if not args.windows_only:
        extract(args.bag.resolve(), args.out.resolve())
    windows(args.out)
