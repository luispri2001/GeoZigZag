"""Audit simulation bags and compare native JPEG against raw frame by frame."""

import json
from pathlib import Path
import sqlite3
import sys
from itertools import zip_longest
from .session import (
    db3_for_bag,
    SIM,
    inspect,
    deserialize_message,
    CompressedImage,
    Image,
    raw_rgb,
)


def records(path):
    with sqlite3.connect(db3_for_bag(path).as_uri() + "?mode=ro", uri=True) as db:
        if db.execute("pragma integrity_check").fetchall() != [("ok",)]:
            raise ValueError("SQLite integrity check failed")
        yield from db.execute(
            "select name,timestamp,data from messages join topics on topic_id=topics.id order by timestamp,messages.id"
        )


def reference(folder):
    from nav_msgs.msg import Odometry
    from experiments.phase23_minimum_acquisition.run import (
        CONFIG,
        estimate_field_geometry,
        plan_mission_from_geometry,
    )

    poses = []
    with sqlite3.connect(
        db3_for_bag(folder / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:
        for (raw,) in db.execute(
            "select data from messages where topic_id=(select id from topics where name=?) order by timestamp,id",
            (SIM["odom"],),
        ):
            pos = deserialize_message(raw, Odometry).pose.pose.position
            poses.append(dict(x_m=pos.x, y_m=pos.y))
    frame = json.loads((folder / "full/frame_processing.json").read_text())
    geom = estimate_field_geometry(
        frame,
        config=CONFIG,
        observations_jsonl=folder / "full/observations.jsonl",
        odom_poses=poses,
    )
    plan = (
        plan_mission_from_geometry(geom["geometry_model"], config=CONFIG)
        if geom["status"] == "GEOMETRY_READY"
        else None
    )
    result = dict(
        kind="full_reader",
        budget="full_reader",
        n_images=frame["counts"]["paired_frames"],
        geometry=geom,
        planner=plan,
    )
    (folder / "reference.json").write_text(json.dumps(result, indent=2))
    print(folder.name, geom["status"], (plan or {}).get("status"))
    return result


def verify(root):
    count = 0
    for (a, t, x), (b, u, y) in zip_longest(
        records(root / "nominal/bag"), records(root / "jpeg/bag")
    ):
        assert t == u
        if a == SIM["rgb"]:
            assert b == a + "/compressed"
            rgb = deserialize_message(x, Image)
            jpeg = raw_rgb(deserialize_message(y, CompressedImage))
            assert rgb.header == jpeg.header and (rgb.width, rgb.height) == (
                jpeg.width,
                jpeg.height,
            )
            count += 1
        else:
            assert a == b and x == y
    assert count > 0
    print(
        count, "JPEG headers, dimensions, receive order and all non-RGB bytes verified"
    )
    print("holdout messages", sum(1 for _ in records(root / "holdout/bag")))

    def read(name, file):
        return json.loads((root / name / "full" / file).read_text())

    for file, keys in [
        (
            "frame_processing.json",
            ["counts", "camera_info_calibration", "endpoint_class_counts"],
        ),
        ("reconstruction_preliminary.json", ["geometry_local_odom"]),
    ]:
        raw, jpeg = [read(name, file) for name in ("nominal", "jpeg")]
        for key in keys:
            assert raw[key] == jpeg[key], key
    print(
        "Equal counts, calibration, endpoint class totals and preliminary local geometry"
    )
    raw, jpeg, holdout = [reference(root / n) for n in ("nominal", "jpeg", "holdout")]
    assert raw["geometry"]["geometry_model"] == jpeg["geometry"]["geometry_model"]
    assert raw["planner"]["mission_candidate"] == jpeg["planner"]["mission_candidate"]
    print("Equal robust geometry and mission candidate")
    (root / "jpeg.json").write_text(json.dumps(inspect(root / "jpeg/bag"), indent=2))


if __name__ == "__main__":
    verify(Path(sys.argv[1]))
