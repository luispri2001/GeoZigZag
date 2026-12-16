"""Audit simulator wheel geometry and yaw against withheld physics poses."""

import json
import math
from pathlib import Path
import sqlite3
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from experiments.phase26.session import SIM, db3_for_bag
from experiments.phase27.replay import PhysicsPose
from experiments.phase28.localize import wheel_messages, rotation, heading, stamp


def geometry(path):
    robot = ET.parse(path).getroot()
    joint = {j.find("child").attrib["link"]: j for j in robot.findall("joint")}

    def pose(link):
        if link == "base_link":
            return np.zeros(3), Rotation.identity()
        j = joint[link]
        p, r = pose(j.find("parent").attrib["link"])
        origin = j.find("origin")
        x = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        z = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        )
        return p + r.apply(x), r * z

    # Tire collision centres include the axle-to-tire offset.
    tires = {
        el.attrib["name"]: pose(el.attrib["name"])[0].tolist()
        for el in robot.findall("link")
        if el.attrib["name"].endswith("_tire_link")
    }
    plugin = next(
        p for p in robot.findall(".//plugin") if "diff_drive" in p.get("filename", "")
    )
    configured = list(map(float, [p.text for p in plugin.findall("wheel_separation")]))
    y = sorted(p[1] for p in tires.values())
    if not configured or len(y) != 4:
        raise ValueError("Unexpected wheel geometry")
    return dict(
        tire_centers_base_m=tires,
        geometric_track_m=float(np.mean(y[2:]) - np.mean(y[:2])),
        configured_track_m=configured,
    )


def audit(case):
    truth = PhysicsPose(case / "world/poses.csv", (0, 0), 0)
    refs, raw = [], []
    with sqlite3.connect(
        db3_for_bag(case / "bag").as_uri() + "?mode=ro", uri=True
    ) as db:
        for _, msg in wheel_messages(db, SIM["odom"]):
            s = truth.at(stamp(msg))
            if s:
                refs.append(heading(Rotation.from_quat(s[1][3:7]).as_matrix()))
                raw.append(heading(rotation(msg.pose.pose)))
    world, enc = np.unwrap(refs), np.unwrap(raw)
    world -= world[0]
    enc -= enc[0]
    # Fit only the yaw increments over turning intervals of 0.1 s.
    step = 10
    w = world[step:] - world[:-step]
    e = enc[step:] - enc[:-step]
    active = abs(w) > 0.02
    factor = float(np.dot(e[active], w[active]) / np.dot(w[active], w[active]))
    return dict(
        samples=len(world),
        yaw_increment_gain=factor,
        equivalent_track_m=0.227 * factor,
        peak_error_deg=float(np.rad2deg(max(abs(enc - world)))),
        yaw_increment_residual_rad=float(
            np.sqrt(np.mean((e[active] - factor * w[active]) ** 2))
        ),
    )


if __name__ == "__main__":
    print(
        json.dumps(
            {
                "geometry": geometry(sys.argv[1]),
                "runs": {Path(p).name: audit(Path(p)) for p in sys.argv[2:]},
            },
            indent=2,
        )
    )
