"""Isolated simulation-only preflight and scene wiring."""
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET
from pyproj import Geod

GIB = 1024**3


def check_storage(free, seconds):
    # 640x480 RGB8 + Float32 depth, 30 Hz, with 25% container/telemetry headroom.
    estimate = math.ceil(640 * 480 * 7 * 30 * seconds * 1.25)
    if seconds <= 0 or free < 15 * GIB + estimate:
        raise RuntimeError("Insufficient capacity for recording plus 15 GiB reserve")
    return estimate


def verify_axes(points):
    origin, east, north = points
    errors = []
    for target, dx, dy in [(east, 1, 0), (north, 0, 1)]:
        az, _, d = Geod(ellps="WGS84").inv(*origin[::-1], *target[::-1])
        a = math.radians(az)
        errors.append(math.hypot(d * math.sin(a) - dx, d * math.cos(a) - dy))
    if not all(e < .003 for e in errors):
        raise ValueError(f"Incorrect simulated ENU axes: {errors}")
    return max(errors)


def prepare(scenario, output, domain, namespace):
    if (domain, namespace, os.getenv("ROS_LOCALHOST_ONLY")) != (221, "/wildboar_sim", "1"):
        raise ValueError("Isolated Phase 3A domain required")
    if os.environ["GZZ3_SCENE"] == "probe":
        from geozigzag_gazebo.scenario import write_scenario_outputs as generate
    elif os.environ["GZZ3_SCENE"] == "maize":
        from experiments.phase3a.simulation.cornfield import generate
    else:
        raise ValueError("Unknown scene")
    world, truth = generate(scenario, output)
    tree = ET.parse(world)
    root = tree.find("world")
    root.find("spherical_coordinates/heading_deg").text = "180"
    if os.getenv("GZZ3_CONTACTS"):
        lib = Path(os.environ["GZZ3_CONTACTS"]).resolve(strict=True)
        plugin = ET.SubElement(root, "plugin", name="crop_contacts", filename=str(lib))
        ET.SubElement(plugin, "output").text = str(output / "contacts.csv")
    tree.write(world, encoding="unicode")
    return world, truth
