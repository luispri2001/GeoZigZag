"""Read-only bag topic ablation and isolated offline depth adapter."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import time

from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage
import yaml

CONFIG = Path("configs/phase2_wildboar2_survey.json")
TOPICS = json.loads(CONFIG.read_text())["topics"]
BAGS = {
    "geozigzag_straight_20261210_125000", "geozigzag_roundtrip_20261210_125159",
    "geozigzag_roundtrip_20261210_125243",
}
VARIANTS = ("no-rgb-stock", "depth-direct", "no-gnss", "no-wheel", "no-zed",
            "no-ekf", "zed-only", "depth-no-wheel")
POSE_FRAMES = {"odom", "map", "earth", "local_enu", "world"}


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def materialize(bag, dst, removed, prune_pose):
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())
    info = meta["rosbag2_bagfile_information"]
    name, = info["relative_file_paths"]
    source_path = bag / name
    start = time.perf_counter()
    dst.mkdir()
    with sqlite3.connect(source_path.as_uri() + "?mode=ro", uri=True) as src, sqlite3.connect(dst / name) as out:
        out.execute("pragma synchronous=off")
        rows = list(src.execute("select * from topics"))
        names = {r[0]: r[1] for r in rows}
        keep = {r[0] for r in rows if r[1] not in removed}
        inventory = {
            names[tid]: {"count": count, "cdr_bytes": size}
            for tid, count, size in src.execute("select topic_id,count(*),sum(length(data)) from messages group by topic_id")
        }
        for r in rows:
            inventory.setdefault(r[1], {"count": 0, "cdr_bytes": 0})["type"] = r[2]
        for sql, in src.execute("select sql from sqlite_master where type='table'"):
            out.execute(sql)
        out.executemany("insert into schema values (?,?)", src.execute("select * from schema"))
        out.executemany("insert into topics values (?,?,?,?,?)", [r for r in rows if r[0] in keep])
        counts, sizes, dropped_edges = Counter(), Counter(), Counter()
        sql_keep = ",".join("?" for _ in keep)
        for ident, tid, ts, raw in src.execute(
            f"select id,topic_id,timestamp,data from messages where topic_id in ({sql_keep}) order by id", sorted(keep)
        ):
            if prune_pose and names[tid] in {TOPICS["tf"], TOPICS["tf_static"]}:
                msg = deserialize_message(raw, TFMessage)
                retained = []
                for tr in msg.transforms:
                    edge = tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/")
                    if any(f in POSE_FRAMES or f.endswith("_odom") for f in edge):
                        dropped_edges[" -> ".join(edge)] += 1
                    else:
                        retained.append(tr)
                if not retained:
                    continue
                if len(retained) != len(msg.transforms):
                    msg.transforms = retained
                    raw = serialize_message(msg)
            out.execute("insert into messages values (?,?,?,?)", (ident, tid, ts, raw))
            counts[names[tid]] += 1
            sizes[names[tid]] += len(raw)
        out.execute("create index timestamp_idx on messages(timestamp ASC)")
        first, last = out.execute("select min(timestamp),max(timestamp) from messages").fetchone()
    info["message_count"] = sum(counts.values())
    info["starting_time"]["nanoseconds_since_epoch"] = first
    info["duration"]["nanoseconds"] = last - first
    info["topics_with_message_count"] = [
        entry for entry in info["topics_with_message_count"] if entry["topic_metadata"]["name"] not in removed
    ]
    for entry in info["topics_with_message_count"]:
        entry["message_count"] = counts[entry["topic_metadata"]["name"]]
    info["files"] = [dict(path=name, starting_time=info["starting_time"],
                          duration=info["duration"], message_count=info["message_count"])]
    (dst / "metadata.yaml").write_text(yaml.safe_dump(meta))
    return {"recorded_topics": inventory, "retained_counts": counts, "retained_cdr_bytes_by_topic": sizes,
            "removed_topics": sorted(removed), "removed_tf_edges": dropped_edges,
            "original_db_bytes": source_path.stat().st_size, "db_bytes": (dst / name).stat().st_size,
            "original_cdr_bytes": sum(x["cdr_bytes"] for x in inventory.values()), "cdr_bytes": sum(sizes.values()),
            "materialization_s": time.perf_counter() - start}


def depth_adapter(out):
    """Reuse frozen projection, calibration and gates with depth as frame driver."""
    src = Path("scripts/phase2/reconstruct_rgbd_bag.py").read_text()
    pairs = [
        ("RGB_INFO_TOPIC, DEPTH_INFO_TOPIC, RGB_TOPIC, DEPTH_TOPIC]", "RGB_INFO_TOPIC, DEPTH_INFO_TOPIC, DEPTH_TOPIC]"),
        ("    rgb = decode_rgb(rgb_msg)\n", "    rgb = np.zeros((depth_msg.height, depth_msg.width, 3), dtype=np.uint8)\n"),
    ]
    for old, new in pairs:
        assert src.count(old) == 1, old
        src = src.replace(old, new)
    start = src.index("    filter_reader_topics(reader, topic_types, [RGB_TOPIC, DEPTH_TOPIC])")
    end = src.index("    depth_type =", start)
    src = src[:start] + "    filter_reader_topics(reader, topic_types, [DEPTH_TOPIC])\n" + src[end:]
    start = src.index("    while reader.has_next():\n        topic, raw, bag_time = reader.read_next()")
    end = src.index("    assert_file_identity", start)
    src = src[:start] + """    if SEGMENTATION_MODE != "height_band":
        raise RuntimeError("Direct depth adapter supports height_band only.")
    while reader.has_next():
        topic, raw, _bag_time = reader.read_next()
        if topic == DEPTH_TOPIC:
            msg = deserialize_message(raw, depth_type)
            # Reuse the identical calibration and pose gates with the depth header.
            # The first argument supplies shape and header metadata, not RGB pixels.
            _consume_pair(depth_index, msg, msg, 0)
            depth_index += 1

""" + src[end:]
    out.write_text(src)
    return hashlib.sha256(out.read_bytes()).hexdigest()


def pipeline(config, bag, out, adapter, zed_primary, gnss_mode):
    from geozigzag import phase2_pipeline as pipeline_module
    original = pipeline_module._run_logged

    def redirect(command, *args, **kwargs):
        if adapter and Path(command[1]).name == "reconstruct_rgbd_bag.py":
            command = [command[0], str(adapter), *command[2:]]
        return original(command, *args, **kwargs)

    if adapter:
        pipeline_module._run_logged = redirect
    if zed_primary:
        os.environ["GEOZIGZAG_ODOM_SOURCE"] = "odom_topic"
        os.environ["GEOZIGZAG_ODOM_ALIGN_TO_TF"] = "0"
    try:
        return pipeline_module.main(["--config", str(config), "--bag", str(bag), "--out", str(out),
                                     "--complete-experimental-mission", "--gnss-mode", gnss_mode])
    finally:
        pipeline_module._run_logged = original


def run(bag, out, variant):
    assert bag.name in BAGS
    out.mkdir(parents=True)
    config = json.loads(CONFIG.read_text())
    removed = set()
    zed_primary = variant in ("no-ekf", "zed-only")
    direct = variant in ("depth-direct", "depth-no-wheel")
    if direct or variant == "no-rgb-stock":
        removed.add(TOPICS["rgb"])
    if variant == "no-gnss":
        removed.update(v for k, v in TOPICS.items() if k.startswith("gnss_"))
    if variant in ("no-wheel", "zed-only", "depth-no-wheel"):
        removed.add(TOPICS["wheel_odom"])
    if variant == "no-zed":
        removed.add(TOPICS["zed_odom"])
    if zed_primary:
        removed.add(TOPICS["odom"])
        config["topics"]["odom"] = TOPICS["zed_odom"]
        config["topics"]["zed_odom"] = "/experiment/unused_duplicate_zed"
    derived = out / "derived"
    input_metrics = materialize(bag, derived, removed, zed_primary)
    cfg = out / "configuration.json"
    save(cfg, config)
    adapter = out / "direct_depth_adapter.py" if direct else None
    if adapter:
        input_metrics["experimental_adapter_sha256"] = depth_adapter(adapter)
    input_metrics["primary_physical_source"] = "zed_odom" if zed_primary else "primary_odom"
    save(out / "input_metrics.json", input_metrics)
    command = ["/usr/bin/time", "-v", "-o", str(out / "time.txt"), sys.executable, __file__,
               "pipeline", str(cfg), str(derived), str(out / "run"), str(adapter or "-"),
               str(int(zed_primary)), "disable" if variant == "no-gnss" else "auto"]
    save(out / "command.json", command)
    with (out / "replay.log").open("w") as log:
        proc = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    (out / "exit_code").write_text(str(proc.returncode))
    shutil.rmtree(derived)
    print(f"{bag.name}/{variant}: {proc.returncode}", flush=True)


if __name__ == "__main__":
    if sys.argv[1:2] == ["pipeline"]:
        cfg, bag, out, adapter, primary, mode = sys.argv[2:]
        sys.exit(pipeline(Path(cfg), Path(bag), Path(out), Path(adapter) if adapter != "-" else None,
                          primary == "1", mode))
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("variant", choices=VARIANTS)
    args = p.parse_args()
    run(args.bag.resolve(), args.out.resolve(), args.variant)
