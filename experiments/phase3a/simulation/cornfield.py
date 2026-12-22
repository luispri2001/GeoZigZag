"""Generate individual maize models and a separate, exact scenario manifest.

The RGB-D and navigation nodes receive only the generated world and sensor
topics. ``ground_truth.json`` is an evaluator artifact and must be kept out of
the acquisition and reconstruction process.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import random
from pathlib import Path
from typing import Collection, Sequence
import xml.etree.ElementTree as ET

from geozigzag_gazebo.scenario import (
    ScenarioConfig,
    _ground_truth_point,
    _row_offsets,
    render_world_sdf,
    transform_field_pose,
)


_VARIANTS = (3, 4, 5)
_BASE_MESH_SCALE = 0.25
_DEFAULT_ASSET_ROOT = Path("/home/robotica/easynav_sim_ws/src/simulation_assets")
_MAX_GENERATED_PLANTS = 10_000


def _resolve_models_root(assets_root: Path | None) -> Path:
    if assets_root is not None:
        root = Path(assets_root).expanduser().resolve()
        models = root / "models" if (root / "models").is_dir() else root
        if not all((models / f"corn_{variant}" / "meshes" / "corn.dae").is_file() for variant in _VARIANTS):
            raise FileNotFoundError(f"assets root must contain corn_[345] models: {models}")
        return models

    candidates: list[Path] = []
    if value := os.environ.get("GZZ_SIMULATION_ASSETS"):
        candidates.append(Path(value).expanduser())
    for value in os.environ.get("GAZEBO_MODEL_PATH", "").split(os.pathsep):
        if value:
            candidates.append(Path(value).expanduser())
    candidates.append(_DEFAULT_ASSET_ROOT)
    for candidate in candidates:
        models = candidate / "models" if (candidate / "models").is_dir() else candidate
        if all((models / f"corn_{variant}" / "meshes" / "corn.dae").is_file() for variant in _VARIANTS):
            return models.resolve()
    raise FileNotFoundError(
        "Summit corn_[345] models not found. Set GZZ_SIMULATION_ASSETS or GAZEBO_MODEL_PATH."
    )


def _row_geometry(
    scenario: ScenarioConfig,
    row_offsets_m: Sequence[float] | None,
    row_lengths_m: Sequence[float] | None,
) -> list[tuple[int, float, float]]:
    offsets = tuple(row_offsets_m) if row_offsets_m is not None else tuple(_row_offsets(scenario.rows))
    lengths = tuple(row_lengths_m) if row_lengths_m is not None else (scenario.rows.length_m,) * scenario.rows.count
    if len(offsets) != scenario.rows.count or len(lengths) != scenario.rows.count:
        raise ValueError("row offsets and lengths must contain one value per configured row")
    if any(isinstance(value, bool) or not math.isfinite(value) for value in offsets):
        raise ValueError("row offsets must be finite numbers")
    if any(isinstance(value, bool) or not math.isfinite(value) for value in lengths):
        raise ValueError("row lengths must be finite numbers")
    if any(not math.isfinite(value) or value <= 0 or value >= scenario.field.length_m for value in lengths):
        raise ValueError("row lengths must be positive, finite, and shorter than the field")
    if tuple(sorted(offsets)) != offsets or len(set(offsets)) != len(offsets):
        raise ValueError("row offsets must be unique and ordered from right to left")
    if max(abs(value) for value in offsets) >= scenario.field.width_m / 2:
        raise ValueError("row offsets must fit inside the field width")
    return [(index, float(offset), float(length)) for index, (offset, length) in enumerate(zip(offsets, lengths), start=1)]


def _add_maize_model(
    scenario: ScenarioConfig,
    world: ET.Element,
    *,
    plant_id: str,
    variant: int,
    field_x_m: float,
    field_y_m: float,
    yaw_rad: float,
    scale: float,
    stem_radius_m: float,
    stem_height_m: float,
    canopy_collision_enabled: bool,
) -> tuple[float, float, float]:
    east_m, north_m, world_yaw_rad = transform_field_pose(
        scenario, field_x_m, field_y_m, yaw_rad
    )
    model = ET.SubElement(world, "model", name=plant_id)
    ET.SubElement(model, "static").text = "true"
    pose_z_m = 0.05
    ET.SubElement(model, "pose").text = " ".join(
        f"{value:.9f}" for value in (east_m, north_m, pose_z_m, 0.0, 0.0, world_yaw_rad)
    )
    link = ET.SubElement(model, "link", name="plant")

    collision_names = ("canopy_mesh", "stem") if canopy_collision_enabled else ("stem",)
    for collision_name in collision_names:
        collision = ET.SubElement(link, "collision", name=collision_name)
        geometry = ET.SubElement(collision, "geometry")
        if collision_name == "canopy_mesh":
            mesh = ET.SubElement(geometry, "mesh")
            ET.SubElement(mesh, "uri").text = f"model://corn_{variant}/meshes/corn.dae"
            ET.SubElement(mesh, "scale").text = f"{scale:.9f} {scale:.9f} {scale:.9f}"
            ET.SubElement(collision, "pose").text = "0 0 0 0 0 0"
        else:
            cylinder = ET.SubElement(geometry, "cylinder")
            ET.SubElement(cylinder, "radius").text = f"{stem_radius_m:.6f}"
            ET.SubElement(cylinder, "length").text = f"{stem_height_m:.6f}"
            ET.SubElement(collision, "pose").text = f"0 0 {stem_height_m / 2:.6f} 0 0 0"
        if collision_name == "canopy_mesh":
            # Preserve the Summit maizes2 collision contact settings for an
            # optional mesh-contact comparison. The stem uses Gazebo's default
            # ODE solid response, which passed the first contact check.
            surface = ET.SubElement(collision, "surface")
            contact = ET.SubElement(ET.SubElement(surface, "contact"), "ode")
            ET.SubElement(contact, "kp").text = "0"
            ET.SubElement(contact, "kd").text = "0"
            ET.SubElement(contact, "max_vel").text = "0"
            ET.SubElement(contact, "min_depth").text = "0.002"

    visual = ET.SubElement(link, "visual", name="summit_maize_mesh")
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = f"model://corn_{variant}/meshes/corn.dae"
    ET.SubElement(mesh, "scale").text = f"{scale:.9f} {scale:.9f} {scale:.9f}"
    ET.SubElement(visual, "pose").text = "0 0 0 0 0 0"
    return east_m, north_m, world_yaw_rad


def generate(
    scenario: ScenarioConfig,
    output_dir: Path,
    *,
    assets_root: Path | None = None,
    plant_spacing_m: float = 0.25,
    plant_jitter_m: float = 0.0,
    lateral_jitter_m: float = 0.0,
    missing_plant_ids: Collection[str] = (),
    row_offsets_m: Sequence[float] | None = None,
    row_lengths_m: Sequence[float] | None = None,
    scale_range: tuple[float, float] = (_BASE_MESH_SCALE, _BASE_MESH_SCALE),
    stem_radius_m: float = 0.02,
    stem_height_m: float | None = None,
    canopy_collision_enabled: bool = False,
) -> tuple[Path, Path]:
    """Write a deterministic maize world and its evaluator-only ground truth.

    Row count and regular spacing come from the existing ``ScenarioConfig``.
    Optional row offsets and lengths enable irregular layouts. Plant spacing,
    omissions, jitter, and Summit mesh scale are generated from ``scenario.seed``.
    The simulator's phase 3A spherical heading is fixed to 180 degrees based on
    the independently checked Gazebo ENU/GNSS sign convention.
    """
    if not isinstance(scenario, ScenarioConfig):
        raise TypeError("scenario must be a ScenarioConfig")
    output_dir = Path(output_dir)
    world_path = output_dir / "field.world"
    truth_path = output_dir / "ground_truth.json"
    if world_path.exists() or truth_path.exists():
        raise FileExistsError(f"output exists in {output_dir}; use a fresh run directory")
    models_root = _resolve_models_root(assets_root)
    for name, value in (("plant_spacing_m", plant_spacing_m), ("stem_radius_m", stem_radius_m)):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    for name, value in (("plant_jitter_m", plant_jitter_m), ("lateral_jitter_m", lateral_jitter_m)):
        if isinstance(value, bool) or not math.isfinite(value) or value < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    if plant_jitter_m >= plant_spacing_m / 2:
        raise ValueError("longitudinal jitter must be less than half the plant spacing")
    if len(scale_range) != 2 or any(not math.isfinite(value) or value <= 0 for value in scale_range):
        raise ValueError("scale_range must contain two finite positive values")
    scale_min, scale_max = scale_range
    if scale_min > scale_max:
        raise ValueError("scale_range minimum must not exceed its maximum")
    if lateral_jitter_m >= scenario.rows.spacing_m / 2:
        raise ValueError("lateral jitter must be less than half the nominal row spacing")
    stem_height_m = scenario.rows.height_m if stem_height_m is None else stem_height_m
    if not math.isfinite(stem_height_m) or stem_height_m <= 0:
        raise ValueError("stem_height_m must be finite and positive")
    rows = _row_geometry(scenario, row_offsets_m, row_lengths_m)
    min_row_pitch_m = min(second[1] - first[1] for first, second in zip(rows, rows[1:]))
    if lateral_jitter_m >= min_row_pitch_m / 2:
        raise ValueError("lateral jitter must be less than half the minimum row spacing")
    if plant_spacing_m > min(length for _row_id, _offset, length in rows):
        raise ValueError("plant spacing cannot exceed the shortest row length")
    plant_count = sum(
        math.floor((length - plant_spacing_m) / plant_spacing_m) + 1
        for _row_id, _offset, length in rows
    )
    if plant_count > _MAX_GENERATED_PLANTS:
        raise ValueError(f"requested field exceeds the {_MAX_GENERATED_PLANTS}-plant simulation limit")
    if any(abs(offset) + lateral_jitter_m + stem_radius_m > scenario.field.width_m / 2 for _, offset, _ in rows):
        raise ValueError("row and stem geometry must fit inside field width")
    if not isinstance(canopy_collision_enabled, bool):
        raise ValueError("canopy_collision_enabled must be a boolean")
    omitted = set(missing_plant_ids)
    if any(not isinstance(plant_id, str) for plant_id in omitted):
        raise ValueError("missing_plant_ids must contain strings")
    rng = random.Random(scenario.seed)

    sdf_root = ET.fromstring(render_world_sdf(scenario))
    world = sdf_root.find("world")
    if world is None:
        raise ValueError("existing scenario generator did not emit an SDF world")
    spherical_heading = world.find("spherical_coordinates/heading_deg")
    if spherical_heading is None:
        raise ValueError("existing scenario generator omitted spherical heading")
    spherical_heading.text = "180.0"
    for model in list(world.findall("model")):
        if model.get("name", "").startswith("crop_wall_"):
            world.remove(model)

    plants: list[dict[str, object]] = []
    candidate_ids: set[str] = set()
    missing_sections: list[dict[str, object]] = []
    mesh_hashes = {
        variant: hashlib.sha256((models_root / f"corn_{variant}" / "meshes" / "corn.dae").read_bytes()).hexdigest()
        for variant in _VARIANTS
    }
    for row_id, row_offset_m, row_length_m in rows:
        count = math.floor((row_length_m - plant_spacing_m) / plant_spacing_m) + 1
        start_x_m = -row_length_m / 2 + plant_spacing_m / 2
        row_plants: list[str] = []
        for index in range(1, count + 1):
            plant_id = f"plant_r{row_id:03d}_p{index:04d}"
            candidate_ids.add(plant_id)
            x_m = start_x_m + (index - 1) * plant_spacing_m
            if scenario.rows.gap_m and row_id == scenario.rows.count // 2 + 1 and abs(x_m) < scenario.rows.gap_m / 2:
                continue
            if plant_id in omitted:
                continue
            actual_x_m = x_m + rng.uniform(-plant_jitter_m, plant_jitter_m)
            actual_y_m = row_offset_m + rng.uniform(-lateral_jitter_m, lateral_jitter_m)
            variant = rng.choice(_VARIANTS)
            scale = rng.uniform(scale_min, scale_max)
            yaw_rad = rng.uniform(-math.pi, math.pi)
            east_m, north_m, world_yaw_rad = _add_maize_model(
                scenario,
                world,
                plant_id=plant_id,
                variant=variant,
                field_x_m=actual_x_m,
                field_y_m=actual_y_m,
                yaw_rad=yaw_rad,
                scale=scale,
                stem_radius_m=stem_radius_m,
                stem_height_m=stem_height_m,
                canopy_collision_enabled=canopy_collision_enabled,
            )
            plants.append({
                "plant_id": plant_id,
                "model_name": plant_id,
                "row_id": row_id,
                "plant_index": index,
                "field_xy_m": [actual_x_m, actual_y_m],
                "world_enu_m": [east_m, north_m, 0.05],
                "model_pose_world": [east_m, north_m, 0.05, 0.0, 0.0, world_yaw_rad],
                "wgs84": _ground_truth_point(scenario, actual_x_m, actual_y_m, 0.05)["wgs84"],
                "variant": f"corn_{variant}",
                "mesh_uri": f"model://corn_{variant}/meshes/corn.dae",
                "mesh_sha256": mesh_hashes[variant],
                "scale": scale,
                "stem_collision": {
                    "name": "stem",
                    "shape": "cylinder",
                    "radius_m": stem_radius_m,
                    "height_m": stem_height_m,
                    "center_world_enu_m": [east_m, north_m, 0.05 + stem_height_m / 2],
                    "z_interval_world_m": [0.05, 0.05 + stem_height_m],
                },
                "canopy_collision": ({
                    "name": "canopy_mesh",
                    "shape": "Summit Agriculture COLLADA mesh",
                    "scale": scale,
                    "mesh_sha256": mesh_hashes[variant],
                } if canopy_collision_enabled else None),
            })
            row_plants.append(plant_id)
        if scenario.rows.gap_m and row_id == scenario.rows.count // 2 + 1:
            missing_sections.append({"row_id": row_id, "field_x_m": [-scenario.rows.gap_m / 2, scenario.rows.gap_m / 2]})

    unknown_omissions = omitted - candidate_ids
    if unknown_omissions:
        raise ValueError(f"missing plant IDs are not in the generated layout: {sorted(unknown_omissions)}")
    missing_sections.extend(
        {"row_id": row_id, "explicit_missing_plant_ids": sorted(omitted.intersection(
            f"plant_r{row_id:03d}_p{index:04d}" for index in range(
                1, math.floor((length_m - plant_spacing_m) / plant_spacing_m) + 2
            )
        ))}
        for row_id, _offset, length_m in rows
        if any(plant_id.startswith(f"plant_r{row_id:03d}_") for plant_id in omitted)
    )
    ET.indent(sdf_root, space="  ")
    world_text = ET.tostring(sdf_root, encoding="unicode", xml_declaration=True) + "\n"
    output_dir.mkdir(parents=True, exist_ok=True)
    world_path.write_text(world_text, encoding="utf-8")

    rows_truth = []
    for row_id, offset_m, length_m in rows:
        row_plants = [plant for plant in plants if plant["row_id"] == row_id]
        if row_plants:
            row_plants.sort(key=lambda plant: plant["plant_index"])
            row_start = _ground_truth_point(scenario, *row_plants[0]["field_xy_m"], 0.05)
            row_end = _ground_truth_point(scenario, *row_plants[-1]["field_xy_m"], 0.05)
        else:
            row_start = row_end = None
        theoretical_start = _ground_truth_point(scenario, -length_m / 2, offset_m)
        theoretical_end = _ground_truth_point(scenario, length_m / 2, offset_m)
        rows_truth.append({
            "row_id": row_id,
            "field_offset_m": offset_m,
            "configured_length_m": length_m,
            "start": row_start,
            "end": row_end,
            "theoretical_start": theoretical_start,
            "theoretical_end": theoretical_end,
            "axis_world_enu": [
                math.cos(math.radians(scenario.field.heading_deg)),
                math.sin(math.radians(scenario.field.heading_deg)),
            ],
            "plant_ids": [plant["plant_id"] for plant in row_plants],
        })
    lane_truth = []
    for first, second in zip(rows, rows[1:]):
        lane_truth.append({
            "lane_id": f"lane_r{first[0]:03d}_r{second[0]:03d}",
            "adjacent_row_ids": [first[0], second[0]],
            "center_offset_m": (first[1] + second[1]) / 2,
            "row_spacing_m": abs(second[1] - first[1]),
            "nominal_stem_clear_width_m": abs(second[1] - first[1]) - 2 * stem_radius_m,
            "canopy_clear_width_m": None,
        })
    truth = {
        "schema_version": "geozigzag.phase3a.ground_truth/1.0",
        "evidence_type": "simulated_ground_truth",
        "scenario": scenario.name,
        "seed": scenario.seed,
        "coordinate_conventions": {
            "field_xy_m": "field-local, x along rows, y left, z up",
            "world_enu_m": "east, north, up relative to the field origin",
            "wgs84": "latitude_deg, longitude_deg, elevation_m",
            "yaw_rad": "counter-clockwise from east in world ENU",
            "spherical_heading_deg": 180.0,
        },
        "origin": {
            "latitude_deg": scenario.origin.latitude_deg,
            "longitude_deg": scenario.origin.longitude_deg,
            "elevation_m": scenario.origin.elevation_m,
        },
        "field": {
            "length_m": scenario.field.length_m,
            "width_m": scenario.field.width_m,
            "heading_deg": scenario.field.heading_deg,
            "corners": [
                _ground_truth_point(scenario, x, y)
                for x, y in (
                    (-scenario.field.length_m / 2, -scenario.field.width_m / 2),
                    (scenario.field.length_m / 2, -scenario.field.width_m / 2),
                    (scenario.field.length_m / 2, scenario.field.width_m / 2),
                    (-scenario.field.length_m / 2, scenario.field.width_m / 2),
                )
            ],
        },
        "row_count": len(rows),
        "lane_count": max(0, len(rows) - 1),
        "rows": rows_truth,
        "lanes": lane_truth,
        "plants": plants,
        "missing_plant_ids": sorted(omitted),
        "missing_sections": missing_sections,
        "headlands": {
            "minimum_negative_row_axis_m": (scenario.field.length_m - max(length for _, _, length in rows)) / 2,
            "minimum_positive_row_axis_m": (scenario.field.length_m - max(length for _, _, length in rows)) / 2,
            "field_width_m": scenario.field.width_m,
            "per_row": [
                {
                    "row_id": row_id,
                    "negative_row_axis_m": (scenario.field.length_m - length_m) / 2,
                    "positive_row_axis_m": (scenario.field.length_m - length_m) / 2,
                }
                for row_id, _offset, length_m in rows
            ],
        },
        "collision_model": {
            "plant_model": "one Gazebo model per stable plant ID",
            "stem": "vertical cylinder collision",
            "canopy": "Summit Agriculture corn_3, corn_4, or corn_5 COLLADA mesh; collision enabled per generation option",
            "stem_contact_surface": "Gazebo Classic default ODE solid-cylinder response",
            "canopy_contact_surface": "Summit maizes2.world kp=0, kd=0, max_vel=0, min_depth=0.002 when optional mesh collision is enabled",
            "limitations": [
                "The stem cylinder is a geometric proxy and is not a measured crop stiffness model.",
                "Canopy mesh collision behavior and harmful-contact thresholds require controlled Gazebo contact trials.",
                "canopy_clear_width_m is null until actual mesh extents are resolved in simulator coordinates.",
            ],
        },
    }
    digest = hashlib.sha256(world_path.read_bytes()).hexdigest()
    truth["world_sha256"] = digest
    truth_path.write_text(json.dumps(truth, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    return world_path, truth_path
