"""Derive smooth terrain and collision geometry for Phase 3B field scenes."""

from __future__ import annotations

import argparse
from bisect import bisect_right
import json
import math
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

LEVELS = ("T0", "T1", "T2", "T3", "T4")
MARGIN_M = 6.0
MAX_TRIANGLES = 750_000


def _smoothstep(value: float) -> float:
    value = min(1.0, max(0.0, value))
    return value * value * (3.0 - 2.0 * value)


def height(scene_dict: dict, level: str, x: float, y: float) -> float:
    """Return deterministic synthetic ground elevation in the field-local frame."""
    if level not in LEVELS:
        raise ValueError(f"Unknown terrain level {level!r}; expected one of {LEVELS}")
    if level == "T0":
        return 0.0
    boundary = scene_dict.get("boundary", [])
    if boundary:
        xmin, xmax = min(p[0] for p in boundary), max(p[0] for p in boundary)
        ymin, ymax = min(p[1] for p in boundary), max(p[1] for p in boundary)
    else:
        length = float(scene_dict.get("length_m", 0.0))
        xmax, xmin = length / 2, -length / 2
        offsets = scene_dict.get("offsets_m", [0.0])
        ymin, ymax = min(offsets), max(offsets)
    if len(boundary) == 4 and ymax > ymin:
        fraction = min(1, max(0, (y - ymin) / (ymax - ymin)))
        xmin = boundary[0][0] * (1 - fraction) + boundary[3][0] * fraction
        xmax = boundary[1][0] * (1 - fraction) + boundary[2][0] * fraction
    # Relief starts flat at each outer boundary and reaches full amplitude at
    # the planted-row extent, leaving the central crop rows at their stated relief.
    half_length = float(scene_dict.get("length_m", xmax - xmin)) / 2
    left_span = max(1e-6, -half_length - xmin)
    right_span = max(1e-6, xmax - half_length)
    left_fade = 1.0 if left_span <= 1e-6 else _smoothstep((x - xmin) / left_span)
    right_fade = 1.0 if right_span <= 1e-6 else _smoothstep((xmax - x) / right_span)
    end_fade = min(left_fade, right_fade)
    if level == "T1":
        return end_fade * (
            0.006
            * math.sin(2 * math.pi * x / 0.41 + 0.4)
            * math.cos(2 * math.pi * y / 0.53 - 0.2)
        )

    offsets = scene_dict.get("offsets_m", [0.0])
    i = max(0, min(len(offsets) - 2, bisect_right(offsets, y) - 1))
    pitch = (
        offsets[i + 1] - offsets[i]
        if len(offsets) > 1
        else scene_dict.get("pitch_m", 0.75)
    )
    phase = 2 * math.pi * (y - offsets[i]) / pitch
    # Taper the outer crest to bare soil beyond the last cultivated row.
    if y < offsets[0] - pitch / 2 or y > offsets[-1] + pitch / 2:
        phase = math.pi
    ridge = 0.05 * (1 + math.cos(phase))  # 10 cm crest-to-trough, crest at each row.
    if level == "T2":
        return end_fade * ridge
    grade = 0.01 * x
    if level == "T3":
        wave = 0.012 * math.sin(2 * math.pi * y / 2.4) * math.cos(2 * math.pi * x / 3.2)
        return grade + end_fade * (ridge + wave)
    if level == "T4":
        micro = (
            0.012
            * math.sin(2 * math.pi * x / 1.7 + 0.6)
            * math.cos(2 * math.pi * y / 1.3)
        )
        broad = (
            0.035 * math.sin(2 * math.pi * x / 7.0) * math.sin(2 * math.pi * y / 5.0)
        )
        return grade + end_fade * (ridge + micro + broad)
    raise AssertionError(level)


def _grid(scene, level):
    boundary = scene["boundary"]
    xmin = min(p[0] for p in boundary) - MARGIN_M
    xmax = max(p[0] for p in boundary) + MARGIN_M
    ymin = min(p[1] for p in boundary) - MARGIN_M
    ymax = max(p[1] for p in boundary) + MARGIN_M
    step = 0.045
    nx, ny = math.ceil((xmax - xmin) / step) + 1, math.ceil((ymax - ymin) / step) + 1
    if (nx - 1) * (ny - 1) * 2 > MAX_TRIANGLES:
        step *= math.sqrt(((nx - 1) * (ny - 1) * 2) / MAX_TRIANGLES)
        nx, ny = (
            math.ceil((xmax - xmin) / step) + 1,
            math.ceil((ymax - ymin) / step) + 1,
        )
    xs = [xmin + (xmax - xmin) * i / (nx - 1) for i in range(nx)]
    ys = [ymin + (ymax - ymin) * j / (ny - 1) for j in range(ny)]
    vertices = [(x, y, height(scene, level, x, y)) for y in ys for x in xs]
    faces = []
    for j in range(ny - 1):
        for i in range(nx - 1):
            a = j * nx + i
            b, d = a + 1, a + nx
            c = d + 1
            faces.extend(((a, b, c), (a, c, d)))  # CCW when viewed from above.
    return vertices, faces, step


def _write_terrain_obj(path, vertices, faces):
    with path.open("w") as stream:
        stream.write("mtllib terrain.mtl\nusemtl soil\n")
        stream.writelines(f"v {x:.7f} {y:.7f} {z:.7f}\n" for x, y, z in vertices)
        stream.writelines(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in faces)
    (path.parent / "terrain.mtl").write_text(
        "newmtl soil\nKa 0.25 0.16 0.08\nKd 0.42 0.29 0.15\nKs 0.03 0.03 0.03\n"
    )
    materials = path.parent / "materials"
    materials.mkdir(exist_ok=True)
    (materials / "terrain.material").write_text(
        "material Phase3B/Terrain\n{ technique { pass { ambient 0.38 0.26 0.14 1 "
        "diffuse 0.48 0.34 0.20 1 } } }\n"
    )


def _rebase_canopy(path, plants, scene, level):
    lines = path.read_text().splitlines()
    vertex_indices = [i for i, line in enumerate(lines) if line.startswith("v ")]
    vertices = [list(map(float, lines[i].split()[1:4])) for i in vertex_indices]
    for plant in plants:
        start, end = plant["vertex_range"]
        dz = height(scene, level, plant["x_m"], plant["y_m"])
        for index in range(start, end):
            vertices[index][2] += dz
        plant["terrain_height_m"] = dz
    for index, value in zip(vertex_indices, vertices):
        lines[index] = "v %.6f %.6f %.6f" % tuple(value)
    path.write_text("\n".join(lines) + "\n")


def _update_world(path, plants, scene, level):
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    soil = world.find("model[@name='soil']")
    if soil is None:
        raise ValueError("Source field.world has no soil model")
    soil.clear()
    soil.set("name", "soil")
    ET.SubElement(soil, "static").text = "true"
    ET.SubElement(
        soil, "pose"
    ).text = f"0 0 0 0 0 {math.radians(float(scene.get('heading_deg', 0))):.12g}"
    link = ET.SubElement(soil, "link", name="terrain")
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=f"terrain_{kind}")
        geometry = ET.SubElement(element, "geometry")
        mesh = ET.SubElement(geometry, "mesh")
        mesh_path = (path.parent / "terrain.obj").resolve().as_uri()
        ET.SubElement(mesh, "uri").text = mesh_path
        ET.SubElement(mesh, "scale").text = "1 1 1"
        if kind == "collision":
            surface = ET.SubElement(element, "surface")
            friction = ET.SubElement(surface, "friction")
            ode = ET.SubElement(friction, "ode")
            mu, mu2 = (0.85, 0.75) if level != "T4" else (0.50, 0.38)
            ET.SubElement(ode, "mu").text = str(mu)
            ET.SubElement(ode, "mu2").text = str(mu2)
            contact = ET.SubElement(surface, "contact")
            ode_contact = ET.SubElement(contact, "ode")
            ET.SubElement(ode_contact, "kp").text = "1000000"
            ET.SubElement(ode_contact, "kd").text = "100"
        else:
            material = ET.SubElement(element, "material")
            script = ET.SubElement(material, "script")
            ET.SubElement(script, "uri").text = (
                (path.parent / "materials").resolve().as_uri()
            )
            ET.SubElement(script, "name").text = "Phase3B/Terrain"

    canopy_path = (path.parent / "canopy.obj").resolve().as_uri()
    crop_model = world.find("model[@name='maize']")
    if crop_model is None:
        raise ValueError("Source field.world has no maize visual model")
    for uri in crop_model.findall(".//visual/geometry/mesh/uri"):
        uri.text = canopy_path
    by_id = {p["id"]: p for p in plants}
    for model in world.findall("model"):
        plant = by_id.get(model.get("name"))
        if plant is None:
            continue
        pose = model.find("pose")
        xyzrpy = [float(v) for v in pose.text.split()]
        xyzrpy[2] += plant["terrain_height_m"]
        pose.text = " ".join(f"{v:.7f}" for v in xyzrpy)
    tree.write(path, encoding="unicode", xml_declaration=True)


def generate(scene_dir, out_dir, level):
    if level not in LEVELS:
        raise ValueError(f"Unknown terrain level {level!r}; expected one of {LEVELS}")
    source, output = Path(scene_dir).resolve(), Path(out_dir).resolve()
    if output.is_relative_to(source) or "terrain" in json.loads(
        (source / "scene.json").read_text()
    ):
        raise ValueError("Derive from an original field into a separate directory")
    if output.exists():
        raise FileExistsError(f"Fresh output path already exists: {output}")
    output.mkdir(parents=True)
    for name in (
        "canopy.obj",
        "canopy.mtl",
        "scene.json",
        "ground_truth.json",
        "field.world",
    ):
        shutil.copy2(source / name, output / name)
    scene_path = output / "scene.json"
    truth_path = output / "ground_truth.json"
    scene = json.loads(scene_path.read_text())
    truth = json.loads(truth_path.read_text())
    plants = truth["plants"]
    vertices, faces, step = _grid(scene, level)
    _write_terrain_obj(output / "terrain.obj", vertices, faces)
    _rebase_canopy(output / "canopy.obj", plants, scene, level)
    scene["terrain"] = {
        "level": level,
        "classification": "synthetic terrain assumption",
        "height_model": "row-aligned cosine ridge with smooth headland fade",
        "ridge_height_m": 0.10 if level in ("T2", "T3", "T4") else 0.0,
        "longitudinal_grade": 0.01 if level in ("T3", "T4") else 0.0,
        "mesh_step_m": step,
        "mesh_triangles": len(faces),
        "margin_m": MARGIN_M,
        "friction_mu": 0.50 if level == "T4" else 0.85,
        "friction_mu2": 0.38 if level == "T4" else 0.75,
    }
    truth["terrain_level"] = level
    scene_path.write_text(json.dumps(scene, indent=2, allow_nan=False) + "\n")
    truth_path.write_text(json.dumps(truth, indent=2, allow_nan=False) + "\n")
    _update_world(output / "field.world", plants, scene, level)
    return scene


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_dir", type=Path)
    parser.add_argument("fresh_out_dir", type=Path)
    parser.add_argument("level", choices=LEVELS)
    args = parser.parse_args(argv)
    print(
        json.dumps(generate(args.scene_dir, args.fresh_out_dir, args.level), indent=2)
    )


if __name__ == "__main__":
    main()
