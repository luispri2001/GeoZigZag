"""Prepare isolated static-camera views for Phase 3B Gazebo captures.

This module only writes a derived SDF world. Gazebo must be started by the
experiment runner, which owns host-wide simulator serialization and records
runtime metrics. Camera frame saving is provided by Gazebo Classic's SDF
``camera/save`` element; no ROS node or robot model is required.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def _number(value: object, name: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"scene.{name} must be a number")
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0):
        raise ValueError(
            f"scene.{name} must be finite" + (" and positive" if positive else "")
        )
    return result


def _scene(path: Path) -> dict[str, object]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read scene manifest {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("scene.json must contain a JSON object")
    length = _number(data.get("length_m"), "length_m", positive=True)
    height = _number(data.get("height_m"), "height_m", positive=True)
    heading = _number(data.get("heading_deg"), "heading_deg")
    offsets = data.get("offsets_m")
    if not isinstance(offsets, list) or not offsets:
        raise ValueError("scene.offsets_m must be a non-empty list")
    row_offsets = [_number(v, f"offsets_m[{i}]") for i, v in enumerate(offsets)]
    if row_offsets != sorted(row_offsets) or len(set(row_offsets)) != len(row_offsets):
        raise ValueError("scene.offsets_m must be unique and sorted")
    stage = data.get("stage")
    if not isinstance(stage, str) or not stage.strip():
        raise ValueError("scene.stage must be a non-empty string")
    boundary = data.get("boundary")
    if not isinstance(boundary, list) or len(boundary) < 3:
        raise ValueError("scene.boundary must contain at least three [x, y] points")
    points = []
    for i, point in enumerate(boundary):
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError(f"scene.boundary[{i}] must be an [x, y] pair")
        points.append(
            (
                _number(point[0], f"boundary[{i}].x"),
                _number(point[1], f"boundary[{i}].y"),
            )
        )
    if len(set(points)) < 3:
        raise ValueError("scene.boundary must contain at least three unique points")
    # A non-zero signed area catches degenerate polygons without assuming a
    # particular winding or requiring an optional geometry dependency.
    area2 = sum(
        points[i][0] * points[(i + 1) % len(points)][1]
        - points[(i + 1) % len(points)][0] * points[i][1]
        for i in range(len(points))
    )
    if abs(area2) < 1e-9:
        raise ValueError("scene.boundary must enclose a non-zero area")
    return {
        "length_m": length,
        "height_m": height,
        "heading_deg": heading,
        "offsets_m": row_offsets,
        "stage": stage.strip(),
        "boundary": points,
    }


def _rotate(x: float, y: float, heading_rad: float) -> tuple[float, float]:
    return (
        x * math.cos(heading_rad) - y * math.sin(heading_rad),
        x * math.sin(heading_rad) + y * math.cos(heading_rad),
    )


def _look_rpy(
    origin: tuple[float, float, float], target: tuple[float, float, float]
) -> tuple[float, float, float]:
    dx, dy, dz = (target[i] - origin[i] for i in range(3))
    if math.hypot(dx, dy, dz) <= 1e-6:
        raise ValueError("camera origin and target must differ")
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return 0.0, pitch, yaw


def _world_pose(
    field_pose: tuple[float, float, float],
    heading: float,
    target: tuple[float, float, float] | None = None,
) -> tuple[float, float, float, float, float, float]:
    x, y, z = field_pose
    wx, wy = _rotate(x, y, heading)
    if target is None:
        roll, pitch, yaw = 0.0, 0.0, heading
    else:
        tx, ty = _rotate(target[0], target[1], heading)
        roll, pitch, yaw = _look_rpy((wx, wy, z), (tx, ty, target[2]))
    return wx, wy, z, roll, pitch, yaw


def _camera_specs(scene: dict[str, object]) -> list[dict[str, object]]:
    length = float(scene["length_m"])
    height = float(scene["height_m"])
    offsets = scene["offsets_m"]
    assert isinstance(offsets, list)
    width = max(offsets) - min(offsets) if len(offsets) > 1 else 0.0
    half_width = max(width / 2 + 1.0, max(abs(float(v)) for v in offsets) + 1.0)
    field_h = math.radians(float(scene["heading_deg"]))
    mid_y = (float(offsets[0]) + float(offsets[-1])) / 2
    aisle_y = (
        (float(offsets[0]) + float(offsets[1])) / 2
        if len(offsets) > 1
        else float(offsets[0])
    )
    headland_x = -length / 2 - max(0.8, height * 0.5)
    interior_x = min(max(0.0, -length / 2 + 1.0), length / 2 - 0.5)
    views = [
        (
            "aerial",
            (
                0.0,
                mid_y,
                max(12.0, 1.15 * math.hypot(length, 2 * half_width)),
            ),
            (0.0, mid_y, 0.0),
            math.radians(82.0),
            960,
            720,
        ),
        (
            "exterior",
            (
                -length / 2 - max(2.0, 0.35 * length),
                mid_y,
                max(2.0, height * 1.4),
            ),
            (0.0, mid_y, height * 0.45),
            math.radians(68.0),
            960,
            720,
        ),
        (
            "robot_height",
            (headland_x, mid_y, 0.20),
            (length / 2, mid_y, height * 0.45),
            1.15,
            640,
            480,
        ),
        # ZED-like forward-facing RGB camera, placed just outside the first
        # crop line on the headland and aimed down the row direction.
        (
            "zed_headland",
            (headland_x, mid_y, 0.20),
            (length / 2, mid_y, 0.20),
            math.radians(80.0),
            640,
            480,
        ),
        (
            "interior",
            (interior_x, aisle_y, max(0.35, min(0.8, height * 0.55))),
            (length / 2, aisle_y, max(0.35, min(0.8, height * 0.55))),
            1.15,
            640,
            480,
        ),
    ]
    result = []
    for name, origin, target, hfov, px, py in views:
        pose = _world_pose(origin, field_h, target)
        # world target already follows field z but its xy is rotated; calculate
        # the viewing rotation with both endpoints transformed into world ENU.
        result.append(
            {
                "name": name,
                "origin_field_m": origin,
                "origin_world_m": pose[:3],
                "pose_world": pose,
                "target_field_m": target,
                "horizontal_fov_rad": hfov,
                "image_width_px": px,
                "image_height_px": py,
            }
        )
    return result


def _add_camera(world: ET.Element, view: dict[str, object], image_dir: Path) -> None:
    name = str(view["name"])
    model = ET.SubElement(world, "model", name=f"phase3b_camera_{name}")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = "0 0 0 0 0 0"
    link = ET.SubElement(model, "link", name="camera_link")
    ET.SubElement(link, "gravity").text = "false"
    ET.SubElement(link, "pose").text = " ".join(f"{v:.9f}" for v in view["pose_world"])
    sensor = ET.SubElement(link, "sensor", name=f"{name}_sensor", type="camera")
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "1"
    ET.SubElement(sensor, "visualize").text = "false"
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(
        camera, "horizontal_fov"
    ).text = f"{float(view['horizontal_fov_rad']):.9f}"
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = str(view["image_width_px"])
    ET.SubElement(image, "height").text = str(view["image_height_px"])
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = "0.03"
    ET.SubElement(clip, "far").text = "100"
    save = ET.SubElement(camera, "save", enabled="true")
    ET.SubElement(save, "path").text = str(image_dir.resolve())


def prepare(scene_dir: Path, output_dir: Path) -> Path:
    """Write a derived ``field.world`` and metadata; refuse all overwrite."""
    scene_dir = Path(scene_dir).resolve()
    output_dir = Path(output_dir).resolve()
    world_path = scene_dir / "field.world"
    scene_path = scene_dir / "scene.json"
    if not world_path.is_file() or not scene_path.is_file():
        raise FileNotFoundError(
            "SCENE_DIR must contain both field.world and scene.json"
        )
    if output_dir == scene_dir or output_dir.is_relative_to(scene_dir):
        raise ValueError("OUTPUT_DIR must be separate from SCENE_DIR")
    if output_dir.exists():
        if not output_dir.is_dir() or any(output_dir.iterdir()):
            raise FileExistsError(
                f"OUTPUT_DIR already exists and is not empty: {output_dir}"
            )
    scene = _scene(scene_path)
    try:
        root = ET.parse(world_path).getroot()
    except ET.ParseError as exc:
        raise ValueError(f"invalid SDF world {world_path}: {exc}") from exc
    if root.tag != "sdf" or root.find("world") is None:
        raise ValueError("field.world must be a standalone SDF world")
    world = root.find("world")
    assert world is not None
    if any(
        (model.get("name") or "").startswith("phase3b_camera_")
        for model in world.findall("model")
    ):
        raise ValueError("source world already contains Phase 3B preview cameras")
    if any(
        "robot" in (model.get("name") or "").lower()
        or "wildboar" in (model.get("name") or "").lower()
        for model in world.findall("model")
    ):
        raise ValueError("preview source must not contain a robot model")
    if any(
        "robot" in (include.findtext("uri") or "").lower()
        or "wildboar" in (include.findtext("uri") or "").lower()
        for include in world.findall("include")
    ):
        raise ValueError("preview source must not include a robot model")
    views = _camera_specs(scene)
    output_dir.mkdir(parents=True, exist_ok=True)
    for view in views:
        image_dir = output_dir / "images" / str(view["name"])
        image_dir.mkdir(parents=True, exist_ok=False)
        _add_camera(world, view, image_dir)
    ET.indent(root, space="  ")
    out_world = output_dir / "field.world"
    ET.ElementTree(root).write(out_world, encoding="utf-8", xml_declaration=True)
    source_hash = hashlib.sha256(world_path.read_bytes()).hexdigest()
    derived_hash = hashlib.sha256(out_world.read_bytes()).hexdigest()
    manifest = {
        "schema": "geozigzag.phase3b.preview.v1",
        "source_world": str(world_path),
        "source_world_sha256": source_hash,
        "derived_world_sha256": derived_hash,
        "scene": scene,
        "capture_mode": "gazebo_classic_sdf_camera_save",
        "simulator_start": "external_runner_only",
        "views": views,
        "image_directories": {
            str(v["name"]): str(output_dir / "images" / str(v["name"]))
            for v in views
        },
    }
    (output_dir / "preview.json").write_text(
        json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return out_world


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "scene_dir", type=Path, help="directory containing field.world and scene.json"
    )
    parser.add_argument(
        "output_dir",
        type=Path,
        help="new, dedicated directory for the derived world and images",
    )
    args = parser.parse_args(argv)
    try:
        path = prepare(args.scene_dir, args.output_dir)
    except (OSError, ValueError) as exc:
        print(f"preview: error: {exc}", file=sys.stderr)
        return 2
    print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
