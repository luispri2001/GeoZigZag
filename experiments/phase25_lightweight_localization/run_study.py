"""Replay a TF compatibility adapter and independent localization candidates."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import time

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage
import yaml

from run import BAGS, CONFIG, TOPICS, depth_adapter, materialize, pipeline, save

BRIDGE = "/experiment/pose_odom"


def add_stream(bag, records):
    meta_path = bag / "metadata.yaml"
    meta = yaml.safe_load(meta_path.read_text())
    info = meta["rosbag2_bagfile_information"]
    name, = info["relative_file_paths"]
    topic = {"name":BRIDGE,"type":"nav_msgs/msg/Odometry",
             "serialization_format":"cdr","offered_qos_profiles":""}
    with sqlite3.connect(bag / name) as conn:
        ident = conn.execute("select max(id)+1 from topics").fetchone()[0]
        conn.execute("insert into topics values (?,?,?,?,?)",
                     (ident, topic["name"], topic["type"], topic["serialization_format"],""))
        conn.executemany("insert into messages(topic_id,timestamp,data) values (?,?,?)",
                         [(ident, received, raw) for received, raw in records])
        first,last,count=conn.execute("select min(timestamp),max(timestamp),count(*) from messages").fetchone()
    info["topics_with_message_count"].append({"topic_metadata":topic,"message_count":len(records)})
    info.update(message_count=count,starting_time={"nanoseconds_since_epoch":first},
                duration={"nanoseconds":last-first})
    info["files"]=[dict(path=name,starting_time=info["starting_time"],
                        duration=info["duration"],message_count=count)]
    meta_path.write_text(yaml.safe_dump(meta))


def tf_bridge(bag):
    file, = bag.glob("*.db3")
    result=[]
    with sqlite3.connect(file.as_uri()+"?mode=ro",uri=True) as db:
        for received,raw in db.execute(
            "select timestamp,data from messages join topics on topics.id=messages.topic_id "
            "where topics.name=? order by timestamp,messages.id",(TOPICS["tf"],)
        ):
            for tr in deserialize_message(raw,TFMessage).transforms:
                if (tr.header.frame_id,tr.child_frame_id)!=("odom","base_footprint"):
                    continue
                msg=Odometry()
                msg.header=tr.header
                msg.child_frame_id=tr.child_frame_id
                p=tr.transform.translation
                msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=p.x,p.y,p.z
                msg.pose.pose.orientation=tr.transform.rotation
                result.append((received,serialize_message(msg)))
    return result


def replay(bag, out, variant):
    assert bag.name in BAGS
    out.mkdir(parents=True)
    derived=out/"derived"
    config=json.loads(CONFIG.read_text())
    removed={TOPICS["odom"],TOPICS["wheel_odom"]}
    external=variant in ("tf-stock","tf-bridge")
    if not external:
        removed.update((TOPICS["rgb"],TOPICS["zed_odom"]))
    metrics=materialize(bag,derived,removed,not external)
    adapter=None
    cmd=[]
    synth_start=time.perf_counter()
    if variant=="tf-bridge":
        poses=tf_bridge(derived)
        assert poses
        add_stream(derived,poses)
        config["topics"]["odom"]=BRIDGE
        metrics["generated_pose_samples"]=len(poses)
    elif not external:
        from independent_pose import rtk_imu_preflight, zed_ground
        if variant=="zed-ground":
            # Pose code uses an explicit ZED-only topic query against the
            # original bag. It never requests TF pose or primary odometry.
            poses, diagnostic=zed_ground(bag,derived)
        else:
            poses, diagnostic=rtk_imu_preflight(derived)
        save(out/"pose_diagnostics.json",diagnostic)
        if not poses:
            save(out/"outcome.json",{"status":"ABSTAINED_INDEPENDENT_POSE_UNAVAILABLE",
                                     "reason":diagnostic["status"],"pose_s":time.perf_counter()-synth_start})
            save(out/"input_metrics.json",metrics)
            shutil.rmtree(derived)
            return
        add_stream(derived,poses)
        config["topics"]["odom"]=BRIDGE
        config["topics"]["zed_odom"]="/experiment/no_secondary_source"
        adapter=out/"depth_adapter.py"
        metrics["depth_adapter_sha256"]=depth_adapter(adapter)
        metrics["generated_pose_samples"]=len(poses)
    metrics["pose_preparation_s"]=time.perf_counter()-synth_start
    metrics["derived_final_db_bytes"]=next(derived.glob("*.db3")).stat().st_size
    save(out/"input_metrics.json",metrics)
    save(out/"configuration.json",config)
    cmd=["/usr/bin/time","-v","-o",str(out/"time.txt"),sys.executable,__file__,"pipeline",
         str(out/"configuration.json"),str(derived),str(out/"run"),str(adapter or "-"),
         str(int(not external))]
    save(out/"command.json",cmd)
    with (out/"replay.log").open("w") as log:
        proc=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
    (out/"exit_code").write_text(str(proc.returncode)+"\n")
    shutil.rmtree(derived)
    print(f"{bag.name} {variant}: {proc.returncode}",flush=True)


if __name__=="__main__":
    if sys.argv[1:2]==["pipeline"]:
        config,bag,out,adapter,native=sys.argv[2:]
        sys.exit(pipeline(Path(config),Path(bag),Path(out),None if adapter=="-" else Path(adapter),
                          native=="1","auto"))
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("variant",choices=("tf-stock","tf-bridge","zed-ground","rtk-imu"))
    args=p.parse_args()
    replay(args.bag.resolve(),args.out.resolve(),args.variant)
