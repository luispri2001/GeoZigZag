"""Extract causal observations with the Phase 2.3 estimator. No world inputs."""

import json
from pathlib import Path
import sqlite3
import sys
from tf2_ros import TransformException
from experiments.phase23_minimum_acquisition import run
from .session import db3_for_bag, discover


def extract(path, output):
    file = db3_for_bag(path)
    with sqlite3.connect(file.as_uri() + "?mode=ro", uri=True) as db, output.open(
        "x"
    ) as stream:
        types = dict(db.execute("select name,type from topics"))
        sim, names, errors = discover(types)
        if errors:
            raise ValueError(errors)
        edge = ("odom", "base_link" if sim else "base_footprint")
        images, static, dynamic, imu = run.build_index(db, names, edge)
        opts = {"required_edges": ("odom->base_link",)} if sim else {}
        for t in sorted(images["rgb"].keys() & images["depth"].keys()):
            try:
                f = run.frame(
                    db,
                    t,
                    images,
                    static,
                    dynamic,
                    imu,
                    compressed=types[names["rgb"]].endswith("CompressedImage"),
                    **opts
                )
            except TransformException as exc:
                f = dict(
                    stamp_ns=t,
                    pose=None,
                    records=[],
                    points=[],
                    frame_seconds=0,
                    status="transform_unavailable",
                    reason=str(exc),
                )
            stream.write(json.dumps(f, allow_nan=False) + "\n")


if __name__ == "__main__":
    extract(Path(sys.argv[1]), Path(sys.argv[2]))
