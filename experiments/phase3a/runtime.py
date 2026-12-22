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


_CORNFIELD_ALLOWED_KEYS = frozenset({
    "plant_spacing_m",
    "plant_jitter_m",
    "lateral_jitter_m",
    "missing_plant_ids",
    "row_offsets_m",
    "row_lengths_m",
    "scale_range",
    "stem_radius_m",
    "stem_height_m",
    "canopy_collision_enabled",
})


def load_cornfield_opts(opts_path: str | None) -> dict:
    """Load validated extra kwargs for ``cornfield.generate`` from JSON."""
    import json
    if not opts_path:
        return {}
    raw = json.loads(Path(opts_path).resolve(strict=True).read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("GZZ3_CORNFIELD_OPTS must contain a JSON object")
    unknown = set(raw) - _CORNFIELD_ALLOWED_KEYS
    if unknown:
        raise ValueError(f"Unsupported cornfield options: {sorted(unknown)}")
    opts = dict(raw)
    if "scale_range" in opts and isinstance(opts["scale_range"], list):
        opts["scale_range"] = tuple(opts["scale_range"])
    return opts


def prepare(scenario, output, domain, namespace):
    if (domain, namespace, os.getenv("ROS_LOCALHOST_ONLY")) != (221, "/wildboar_sim", "1"):
        raise ValueError("Isolated Phase 3A domain required")
    opts = {}
    if os.environ["GZZ3_SCENE"] == "probe":
        from geozigzag_gazebo.scenario import write_scenario_outputs as generate
    elif os.environ["GZZ3_SCENE"] == "maize":
        from experiments.phase3a.simulation.cornfield import generate
        opts = load_cornfield_opts(os.getenv("GZZ3_CORNFIELD_OPTS"))
    else:
        raise ValueError("Unknown scene")
    world, truth = generate(scenario, output, **opts)
    tree = ET.parse(world)
    root = tree.find("world")
    root.find("spherical_coordinates/heading_deg").text = "180"
    if os.getenv("GZZ3_CONTACTS"):
        lib = Path(os.environ["GZZ3_CONTACTS"]).resolve(strict=True)
        plugin = ET.SubElement(root, "plugin", name="crop_contacts", filename=str(lib))
        ET.SubElement(plugin, "output").text = str(output / "contacts.csv")
    tree.write(world, encoding="unicode")
    return world, truth


def seal_world(world, truth):
    """Bind new simulation evidence to the exact SDF passed to gzserver."""
    import hashlib
    import json
    manifest = json.loads(truth.read_text())
    if "world_sha256" in manifest:
        manifest.setdefault("generator_world_sha256", manifest["world_sha256"])
    manifest["world_sha256"] = hashlib.sha256(world.read_bytes()).hexdigest()
    truth.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
