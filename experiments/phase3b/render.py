"""Render naturalistic Phase 3B field views with Blender 4.x and CPU Cycles.

Usage: python3 -m experiments.phase3b.render SCENE_DIR OUTPUT_DIR
The scene directory must contain scene.json and canopy.obj. Crop vertices are
used in their generated local field coordinates without geometric alteration.
"""

from __future__ import annotations

import argparse
import json
import math
import random
import time
from pathlib import Path

import bpy
from mathutils import Vector


def make_material(name, color, roughness=0.8, metallic=0.0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    return mat


def crop_material(name):
    colors = {
        "leaf0": (0.045, 0.13, 0.022),
        "leaf1": (0.06, 0.19, 0.027),
        "leaf2": (0.085, 0.26, 0.035),
        "leaf3": (0.13, 0.34, 0.052),
        "leaf4": (0.20, 0.42, 0.075),
        "leaf5": (0.29, 0.48, 0.10),
        "vein": (0.43, 0.52, 0.18),
        "stem": (0.22, 0.30, 0.055),
        "husk": (0.28, 0.40, 0.075),
        "silk": (0.60, 0.43, 0.19),
        "tassel": (0.45, 0.34, 0.12),
        "dry": (0.40, 0.29, 0.11),
    }
    mat = make_material(f"Maize | {name}", colors.get(name, colors["leaf2"]), 0.5)
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Subsurface Weight"].default_value = 0.035
    bsdf.inputs["Subsurface Radius"].default_value = (0.35, 0.8, 0.2)
    bsdf.inputs["Coat Weight"].default_value = 0.12
    return mat


def read_obj(path):
    vertices = []
    groups = {}
    current = "leaf2"
    for line in path.read_text(errors="replace").splitlines():
        if line.startswith("# reverse faces"):
            break
        fields = line.strip().split()
        if not fields:
            continue
        if fields[0] == "v":
            vertices.append(tuple(map(float, fields[1:4])))
        elif fields[0] == "usemtl":
            current = fields[1] if len(fields) > 1 else "leaf2"
            groups.setdefault(current, [])
        elif fields[0] == "f":
            face = [int(item.split("/")[0]) - 1 for item in fields[1:]]
            for i in range(1, len(face) - 1):
                groups.setdefault(current, []).append((face[0], face[i], face[i + 1]))
    if not vertices or not any(groups.values()):
        raise ValueError(f"No usable vertices or faces in {path}")
    return vertices, groups


def add_mesh(name, vertices, faces, mat):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.materials.append(mat)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def add_group(name, vertices, faces, mat):
    """Compact each source material group so unused OBJ vertices are not copied."""
    used = sorted({index for face in faces for index in face})
    remap = {old: new for new, old in enumerate(used)}
    compact_vertices = [vertices[index] for index in used]
    compact_faces = [tuple(remap[index] for index in face) for face in faces]
    return add_mesh(f"Canopy | {name}", compact_vertices, compact_faces, mat)


def look_at(camera, point):
    camera.rotation_euler = (
        (Vector(point) - camera.location).to_track_quat("-Z", "Y").to_euler()
    )


def setup_world():
    world = bpy.data.worlds.new("Clear late-summer sky")
    bpy.context.scene.world = world
    world.use_nodes = True
    nodes = world.node_tree.nodes
    nodes.clear()
    output = nodes.new("ShaderNodeOutputWorld")
    sky = nodes.new("ShaderNodeTexSky")
    sky.sky_type = "NISHITA"
    sky.sun_elevation = math.radians(33)
    sky.sun_rotation = math.radians(225)
    sky.air_density = 1.1
    background = nodes.new("ShaderNodeBackground")
    background.inputs["Strength"].default_value = 0.32
    world.node_tree.links.new(sky.outputs["Color"], background.inputs["Color"])
    world.node_tree.links.new(background.outputs[0], output.inputs["Surface"])

    data = bpy.data.lights.new("Warm sun", "SUN")
    data.energy = 2.2
    data.angle = math.radians(10)
    sun = bpy.data.objects.new("Warm sun", data)
    bpy.context.collection.objects.link(sun)
    sun.rotation_euler = (math.radians(27), math.radians(-18), math.radians(-35))


def soil_material():
    mat = make_material("Dry cultivated loam", (0.20, 0.115, 0.052), 0.94)
    nodes = mat.node_tree.nodes
    bsdf = nodes.get("Principled BSDF")
    noise = nodes.new("ShaderNodeTexNoise")
    coords = nodes.new("ShaderNodeTexCoord")
    mat.node_tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
    noise.inputs["Scale"].default_value = 8
    noise.inputs["Detail"].default_value = 4
    noise.inputs["Roughness"].default_value = 0.78
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.2
    ramp.color_ramp.elements[0].color = (0.055, 0.032, 0.014, 1)
    ramp.color_ramp.elements[1].position = 0.8
    ramp.color_ramp.elements[1].color = (0.36, 0.22, 0.095, 1)
    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.23
    bump.inputs["Distance"].default_value = 0.045
    mat.node_tree.links.new(noise.outputs["Fac"], ramp.inputs[0])
    mat.node_tree.links.new(ramp.outputs[0], bsdf.inputs["Base Color"])
    mat.node_tree.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    mat.node_tree.links.new(bump.outputs[0], bsdf.inputs["Normal"])
    return mat


def add_ground_and_horizon(cx, cy, length, width, rng):
    """Continuous soil beneath crops and far enough out to meet the sky cleanly."""
    extent = max(120.0, length * 8.0, width * 24.0)
    ground = soil_material()
    add_mesh(
        "Field soil",
        [
            (cx - extent, cy - extent, 0.0),
            (cx + extent, cy - extent, 0.0),
            (cx + extent, cy + extent, 0.0),
            (cx - extent, cy + extent, 0.0),
        ],
        [(0, 1, 2, 3)],
        ground,
    )
    # Low, distant hedgerow silhouettes rooted at z=0, beyond the cultivated rows.
    leaves = make_material("Distant hedgerow foliage", (0.075, 0.12, 0.045), 1.0)
    for side in (-1, 1):
        y = cy + side * max(35.0, width * 9.0)
        for i in range(36):
            x = cx - extent * 0.42 + i * extent * 0.84 / 35
            height = rng.uniform(2.2, 4.0)
            bpy.ops.mesh.primitive_ico_sphere_add(
                subdivisions=2, radius=1, location=(x, y, height * 0.52)
            )
            obj = bpy.context.object
            obj.name = f"Grounded distant hedgerow {side} {i}"
            obj.scale = (rng.uniform(2.0, 4.5), rng.uniform(2.0, 4.0), height * 0.52)
            obj.data.materials.append(leaves)


def add_litter(cx, cy, length, width, offsets, count, rng):
    mat = make_material("Dry leaf litter", (0.40, 0.29, 0.12), 0.9)
    vertices, faces = [], []
    for _ in range(count):
        x = rng.uniform(cx - length * 0.65, cx + length * 0.65)
        y = rng.uniform(cy - width * 1.25, cy + width * 1.25)
        if any(abs(y - row) < 0.10 for row in offsets):
            continue
        size = rng.uniform(0.025, 0.11)
        half_width = rng.uniform(0.004, 0.012)
        base = len(vertices)
        vertices.extend(
            [
                (x - size / 2, y - half_width, 0.004),
                (x, y + half_width, 0.006),
                (x + size / 2, y - half_width * 0.5, 0.004),
                (x + size * 0.15, y - half_width * 0.4, 0.009),
            ]
        )
        faces.extend(
            [
                (base, base + 1, base + 3),
                (base + 1, base + 2, base + 3),
                (base + 2, base, base + 3),
            ]
        )
    if faces:
        add_mesh("Sparse dry leaf litter", vertices, faces, mat)


def render(scene_dir, out_dir):
    started = time.time()
    source = Path(scene_dir)
    output = Path(out_dir)
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(
            f"Output directory must be empty for a fresh render: {output}"
        )
    output.mkdir(parents=True, exist_ok=True)
    metadata = json.loads((source / "scene.json").read_text())
    vertices, groups = read_obj(source / "canopy.obj")

    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    setup_world()
    for name, faces in groups.items():
        if faces:
            add_group(name, vertices, faces, crop_material(name))

    xs, ys, zs = zip(*vertices)
    length = max(
        float(metadata.get("length_m", max(xs) - min(xs))), max(xs) - min(xs), 1.0
    )
    width = max(max(ys) - min(ys), 1.0)
    height = max(float(metadata.get("height_m", max(zs))), max(zs), 0.5)
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    offsets = sorted(float(value) for value in metadata.get("offsets_m", []))
    if len(offsets) >= 2:
        aisle_y = (offsets[len(offsets) // 2 - 1] + offsets[len(offsets) // 2]) / 2
    else:
        aisle_y = cy
    rng = random.Random(3107)
    add_ground_and_horizon(cx, cy, length, width, rng)
    add_litter(cx, cy, length, width, offsets, int(min(1800, length * width * 2)), rng)

    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 32
    scene.cycles.use_denoising = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = False
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -1.6
    scene.view_settings.look = "AgX - Medium High Contrast"
    camera_data = bpy.data.cameras.new("Survey camera")
    camera = bpy.data.objects.new("Survey camera", camera_data)
    bpy.context.collection.objects.link(camera)
    scene.camera = camera
    camera_data.sensor_fit = "HORIZONTAL"
    camera_data.sensor_width = 36.0

    robot_x = cx - length * 0.27
    forward = min(max(length * 0.3, 1.0), max(length * 0.42, 1.0))
    zed_lens = 36.0 / (2 * math.tan(math.radians(80.0 / 2)))
    aerial_scale = 1.2 * max(length, width * 4 / 3)
    specs = [
        (
            "aerial",
            (cx, cy, max(length, width * 4 / 3) * 1.15 + height),
            (cx, cy, 0),
            aerial_scale,
            1200,
            900,
            "ORTHO",
            0.0,
        ),
        (
            "exterior",
            (cx - length * 0.70, cy - width * 1.15, height * 1.55),
            (cx, cy, height * 0.36),
            42.0,
            1280,
            900,
            "PERSP",
            None,
        ),
        (
            "robot_height",
            (robot_x, aisle_y, 0.20),
            (robot_x + forward, aisle_y, 0.38),
            zed_lens,
            960,
            720,
            "PERSP",
            0.20,
        ),
        (
            "zed_80deg",
            (cx - length * 0.5 - 0.8, aisle_y, 0.20),
            (robot_x + forward, aisle_y, 0.20),
            zed_lens,
            960,
            720,
            "PERSP",
            0.20,
        ),
        (
            "aisle_eye",
            (robot_x, aisle_y, 1.62),
            (robot_x + forward, aisle_y, 1.62),
            35.0,
            1200,
            900,
            "PERSP",
            1.62,
        ),
    ]
    manifest = {
        "renderer": "Blender Cycles CPU",
        "blender": bpy.app.version_string,
        "scene": str(source),
        "stage": metadata.get("stage"),
        "views": [],
        "note": "Simulated images rendered from the generated canopy OBJ.",
    }
    for (
        name,
        position,
        target,
        lens,
        image_width,
        image_height,
        projection,
        camera_height,
    ) in specs:
        camera.location = position
        look_at(camera, target)
        camera_data.lens = lens
        camera_data.type = projection
        if projection == "ORTHO":
            camera_data.ortho_scale = lens
        scene.render.resolution_x = image_width
        scene.render.resolution_y = image_height
        scene.render.filepath = str(output / f"{name}.png")
        bpy.ops.render.render(write_still=True)
        manifest["views"].append(
            {
                "name": name,
                "file": f"{name}.png",
                "resolution": [image_width, image_height],
                "camera_height_m": camera_height,
                "lens_mm": lens,
                "projection": projection,
                "horizontal_fov_deg": 80.0 if name == "zed_80deg" else None,
            }
        )
    manifest["elapsed_s"] = round(time.time() - started, 1)
    (output / "render_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_dir")
    parser.add_argument("output_dir")
    args = parser.parse_args(argv)
    print(json.dumps(render(args.scene_dir, args.output_dir), indent=2))


if __name__ == "__main__":
    main()
