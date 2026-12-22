"""Prepare and score a Gazebo stem-collision calibration using falling spheres.

This isolated test world contains exactly one crop stem and two passive probes.
It does not load a robot, ROS, or the canopy collision geometry.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def prepare(scene_dir: Path, output_dir: Path) -> Path:
    scene_dir = scene_dir.resolve()
    output_dir = output_dir.resolve()
    if output_dir.exists() and any(output_dir.iterdir()):
        raise FileExistsError(f"probe output must be new or empty: {output_dir}")
    truth = json.loads((scene_dir / "ground_truth.json").read_text())
    if not truth.get("plants"):
        raise ValueError("ground truth has no plant stem")
    output_dir.mkdir(parents=True, exist_ok=True)
    source = ET.parse(scene_dir / "field.world").getroot()
    world = source.find("world")
    if world is None:
        raise ValueError("field.world has no world element")
    plants = [
        p for p in world.findall("model") if (p.get("name") or "").startswith("plant_")
    ]
    if not plants:
        raise ValueError("field.world has no plant collision models")
    selected = min(truth["plants"], key=lambda p: (p["row"], p["slot"]))
    matches = [p for p in plants if p.get("name") == selected["id"]]
    if len(matches) != 1:
        raise ValueError(f"ground-truth plant lacks one SDF stem: {selected['id']}")
    for model in plants:
        if model is not matches[0]:
            world.remove(model)
    canopy = world.find("model[@name='maize']")
    if canopy is not None:
        world.remove(canopy)
    # Probe one is centered on the measured cylinder. Probe two is offset by
    # 7 cm along world X, where the fixture deliberately has no second stem.
    pose = [float(v) for v in (matches[0].findtext("pose") or "0 0 0 0 0 0").split()]
    if len(pose) != 6:
        raise ValueError("selected stem has an invalid world pose")
    stem_h = float(selected["stem_height_m"])
    sphere_radius = 0.025
    start_z = stem_h + 0.55
    delta = 0.070

    def sphere(name: str, x: float) -> None:
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "false"
        ET.SubElement(model, "pose").text = f"{x:.9f} {pose[1]:.9f} {start_z:.9f} 0 0 0"
        link = ET.SubElement(model, "link", name="body")
        ET.SubElement(link, "gravity").text = "true"
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass").text = "0.02"
        inertia = ET.SubElement(inertial, "inertia")
        moment = 0.4 * 0.02 * sphere_radius**2
        for component in ("ixx", "iyy", "izz"):
            ET.SubElement(inertia, component).text = f"{moment:.9g}"
        for component in ("ixy", "ixz", "iyz"):
            ET.SubElement(inertia, component).text = "0"
        collision = ET.SubElement(link, "collision", name="sphere_collision")
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "sphere")
        ET.SubElement(geometry.find("sphere"), "radius").text = str(sphere_radius)
        visual = ET.SubElement(link, "visual", name="sphere_visual")
        visual_geom = ET.SubElement(visual, "geometry")
        ET.SubElement(visual_geom, "sphere")
        ET.SubElement(visual_geom.find("sphere"), "radius").text = str(sphere_radius)
        surface = ET.SubElement(collision, "surface")
        friction = ET.SubElement(surface, "friction")
        ode = ET.SubElement(friction, "ode")
        ET.SubElement(ode, "mu").text = "0.5"
        ET.SubElement(ode, "mu2").text = "0.5"

    sphere("probe_on_stem", pose[0])
    sphere("probe_bare_soil", pose[0] + delta)
    physics = ET.SubElement(world, "physics", name="stem_probe_ode", type="ode")
    ET.SubElement(physics, "max_step_size").text = "0.001"
    ET.SubElement(physics, "real_time_update_rate").text = "500"
    gravity = ET.SubElement(world, "gravity")
    gravity.text = "0 0 -9.80665"
    ET.indent(source, space="  ")
    out = output_dir / "probe.world"
    ET.ElementTree(source).write(out, encoding="utf-8", xml_declaration=True)
    manifest = {
        "type": "offline isolated Gazebo Classic collision calibration",
        "source_scene": str(scene_dir),
        "stem_id": selected["id"],
        "stem_world_center_m": pose[:3],
        "stem_radius_m": selected["radius_m"],
        "stem_height_m": stem_h,
        "probe_radius_m": sphere_radius,
        "probe_initial_height_m": start_z,
        "bare_probe_offset_east_m": delta,
        "target": "probe_on_stem",
        "negative_control": "probe_bare_soil",
        "world": str(out),
        "observations": "gz model -m NAME -p",
        "criteria": {
            "stem_probe_final_z_m_min": 0.10,
            "bare_probe_final_z_m_max": 0.10,
            "minimum_height_difference_m": 0.12,
        },
        "warning": "Calibration only. No robot, plant leaves, or canopy contacts are tested.",
    }
    (output_dir / "probe.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return out


def pose_samples(text: str, name: str) -> list[float]:
    """Read model name followed by the six raw gz model pose fields."""
    result = []
    for line in text.splitlines():
        fields = line.split()
        if len(fields) == 7 and fields[0] == name:
            value = float(fields[3])
            if math.isfinite(value):
                result.append(value)
    return result


def evaluate(capture: Path, output: Path) -> dict:
    manifest_path = capture.parent / "probe.json"
    manifest = json.loads(manifest_path.read_text())
    text = capture.read_text(errors="replace")
    target = pose_samples(text, manifest["target"])
    control = pose_samples(text, manifest["negative_control"])
    if len(target) < 3 or len(control) < 3:
        raise ValueError(
            f"need >=3 samples each; received stem={len(target)} bare={len(control)}"
        )
    target_z = sorted(target[-5:])[len(target[-5:]) // 2]
    control_z = sorted(control[-5:])[len(control[-5:]) // 2]
    criteria = manifest["criteria"]
    passed = (
        abs(target_z - manifest["stem_height_m"] - manifest["probe_radius_m"]) < 0.002
        and abs(control_z - manifest["probe_radius_m"]) < 0.002
        and target_z >= criteria["stem_probe_final_z_m_min"]
        and control_z <= criteria["bare_probe_final_z_m_max"]
        and target_z - control_z >= criteria["minimum_height_difference_m"]
    )
    result = {
        "source_manifest": str(manifest_path),
        "capture": str(capture),
        "stem_probe_samples": len(target),
        "bare_probe_samples": len(control),
        "stem_probe_final_median_z_m": target_z,
        "bare_probe_final_median_z_m": control_z,
        "height_difference_m": target_z - control_z,
        "criteria": criteria,
        "collision_calibration_pass": passed,
        "interpretation": (
            "stem cylinder blocked sphere and bare control reached soil"
            if passed
            else "contact behavior did not satisfy both controls"
        ),
    }
    with output.open("x") as stream:
        stream.write(json.dumps(result, indent=2) + "\n")
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    make = sub.add_parser("prepare")
    make.add_argument("scene_dir", type=Path)
    make.add_argument("output_dir", type=Path)
    check = sub.add_parser("evaluate")
    check.add_argument(
        "capture",
        type=Path,
        help="name followed by gz model -m NAME -p output",
    )
    check.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    if args.command == "prepare":
        print(prepare(args.scene_dir, args.output_dir))
    else:
        result = evaluate(args.capture, args.output)
        print(json.dumps(result, indent=2))
        return 0 if result["collision_calibration_pass"] else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
