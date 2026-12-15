"""Configure and generate a flat crop-row world and its offline ground truth.

Field-local x increases along the rows and y points left of that direction.
The field center is the ENU and WGS84 origin. Positive field heading rotates
the geometry counter-clockwise from east in the horizontal ENU plane.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace
import json
import math
from pathlib import Path
from typing import TypeVar
import xml.etree.ElementTree as ET

import yaml


# Match the field-scale equirectangular projection in geozigzag.geometry.
EARTH_RADIUS_M = 6_378_137.0


def _check_finite(name: str, value: float) -> None:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")


def _check_positive(name: str, value: float) -> None:
    _check_finite(name, value)
    if value <= 0:
        raise ValueError(f"{name} must be positive")


def _check_integer(name: str, value: int, minimum: int) -> None:
    if type(value) is not int or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}")


@dataclass(frozen=True)
class FieldConfig:
    length_m: float = 16.0
    width_m: float = 6.0
    heading_deg: float = 0.0

    def __post_init__(self) -> None:
        _check_positive("field.length_m", self.length_m)
        _check_positive("field.width_m", self.width_m)
        _check_finite("field.heading_deg", self.heading_deg)


@dataclass(frozen=True)
class RowsConfig:
    count: int = 3
    length_m: float = 10.0
    spacing_m: float = 1.0
    height_m: float = 0.5
    thickness_m: float = 0.05
    gap_m: float = 0.0
    offset_m: float = 0.0

    def __post_init__(self) -> None:
        _check_integer("rows.count", self.count, 2)
        for dimension in ("length_m", "spacing_m", "height_m", "thickness_m"):
            _check_positive(f"rows.{dimension}", getattr(self, dimension))
        _check_finite("rows.gap_m", self.gap_m)
        _check_finite("rows.offset_m", self.offset_m)
        if self.count < 3 and self.offset_m:
            raise ValueError("An offset requires an interior row")
        if not 0 <= self.gap_m < self.length_m or not abs(self.offset_m) < (self.spacing_m-self.thickness_m)/2:
            raise ValueError("Invalid central gap or middle row offset")
        if self.thickness_m >= self.spacing_m:
            raise ValueError("rows.thickness_m must be less than rows.spacing_m")


@dataclass(frozen=True)
class OriginConfig:
    latitude_deg: float = 42.6
    longitude_deg: float = -5.57
    elevation_m: float = 840.0

    def __post_init__(self) -> None:
        _check_finite("origin.latitude_deg", self.latitude_deg)
        _check_finite("origin.longitude_deg", self.longitude_deg)
        _check_finite("origin.elevation_m", self.elevation_m)
        if not -90.0 < self.latitude_deg < 90.0 or (
            math.cos(math.radians(self.latitude_deg)) < 1e-12
        ):
            raise ValueError("origin.latitude_deg must be between the poles")
        if not -180.0 <= self.longitude_deg <= 180.0:
            raise ValueError("origin.longitude_deg must be in [-180, 180]")


@dataclass(frozen=True)
class RobotPoseConfig:
    x_m: float
    y_m: float
    z_m: float = 0.0
    yaw_deg: float = 0.0

    def __post_init__(self) -> None:
        for component in ("x_m", "y_m", "z_m", "yaw_deg"):
            _check_finite(f"robot_pose.{component}", getattr(self, component))
        if self.z_m < 0:
            raise ValueError("robot_pose.z_m must be nonnegative")


@dataclass(frozen=True)
class CameraConfig:
    width: int = 640
    height: int = 480
    update_rate_hz: float = 30.0
    horizontal_fov_rad: float = 1.3962634016
    near_clip_m: float = 0.15
    far_clip_m: float = 15.0
    height_m: float = 0.20

    def __post_init__(self) -> None:
        _check_integer("camera.width", self.width, 1)
        _check_integer("camera.height", self.height, 1)
        for parameter in (
            "update_rate_hz", "horizontal_fov_rad", "near_clip_m", "far_clip_m", "height_m"
        ):
            _check_positive(f"camera.{parameter}", getattr(self, parameter))
        if self.horizontal_fov_rad >= math.pi:
            raise ValueError("camera.horizontal_fov_rad must be less than pi")
        if self.far_clip_m <= self.near_clip_m:
            raise ValueError("camera.far_clip_m must be greater than camera.near_clip_m")


@dataclass(frozen=True)
class NoiseConfig:
    gnss_position_stddev_m: float = 0.0
    gnss_velocity_stddev_mps: float = 0.0
    imu_angular_velocity_stddev_rad_s: float = 0.0
    imu_linear_acceleration_stddev_mps2: float = 0.0
    rgb_stddev: float = 0.0
    depth_stddev_m: float = 0.0

    def __post_init__(self) -> None:
        for setting in fields(self):
            value = getattr(self, setting.name)
            _check_finite(f"noise.{setting.name}", value)
            if value < 0:
                raise ValueError(f"noise.{setting.name} must be nonnegative")


@dataclass(frozen=True)
class ScenarioConfig:
    name: str
    seed: int
    field: FieldConfig
    rows: RowsConfig
    origin: OriginConfig
    robot_pose: RobotPoseConfig
    camera: CameraConfig
    noise: NoiseConfig

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("name must be a nonempty string")
        _check_integer("seed", self.seed, 0)
        if self.seed > 2**32 - 1:
            raise ValueError("seed must fit in a Gazebo unsigned 32-bit seed")
        if self.rows.length_m >= self.field.length_m:
            raise ValueError("rows.length_m must leave headlands within field.length_m")
        rows_width = (self.rows.count - 1) * self.rows.spacing_m + self.rows.thickness_m
        if rows_width > self.field.width_m:
            raise ValueError("rows must fit within field.width_m")
        if abs(self.robot_pose.x_m) > self.field.length_m / 2:
            raise ValueError("robot_pose.x_m must be inside the field bounds")
        if abs(self.robot_pose.y_m) > self.field.width_m / 2:
            raise ValueError("robot_pose.y_m must be inside the field bounds")

        _, row_north, _ = transform_field_pose(self, self.field.length_m / 2, 0.0, 0.0)
        _, width_north, _ = transform_field_pose(self, 0.0, self.field.width_m / 2, 0.0)
        latitude_extent = math.degrees((abs(row_north) + abs(width_north)) / EARTH_RADIUS_M)
        if abs(self.origin.latitude_deg) + latitude_extent >= 90.0:
            raise ValueError("the field must stay between the poles")


T = TypeVar("T")


def _load_section(document: dict, name: str, default: T) -> T:
    overrides = document.get(name, {})
    if not isinstance(overrides, dict):
        raise ValueError(f"{name} must be a mapping")
    try:
        return replace(default, **overrides)
    except TypeError as exc:
        raise ValueError(f"Invalid {name} settings: {exc}") from exc


def load_scenario_config(path: Path) -> ScenarioConfig:
    """Load a YAML scenario with optional overrides of the simulation defaults."""
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid scenario YAML in {path}: {exc}") from exc
    if not isinstance(document, dict):
        raise ValueError("Scenario must be a mapping")
    unknown = document.keys() - {setting.name for setting in fields(ScenarioConfig)}
    if unknown:
        raise ValueError(f"Unknown scenario settings: {', '.join(map(str, unknown))}")

    field = _load_section(document, "field", FieldConfig())
    rows = _load_section(document, "rows", RowsConfig())
    default_robot_pose = RobotPoseConfig(
        x_m=-(field.length_m + rows.length_m) / 4,
        y_m=-rows.spacing_m / 2 if rows.count % 2 else 0.0,
    )
    return ScenarioConfig(
        name=document.get("name"),
        seed=document.get("seed", 7),
        field=field,
        rows=rows,
        origin=_load_section(document, "origin", OriginConfig()),
        robot_pose=_load_section(document, "robot_pose", default_robot_pose),
        camera=_load_section(document, "camera", CameraConfig()),
        noise=_load_section(document, "noise", NoiseConfig()),
    )


def transform_field_pose(
    config: ScenarioConfig, x: float, y: float, yaw: float
) -> tuple[float, float, float]:
    """Rotate a field-local pose into world ENU, with angles in radians."""
    heading = math.radians(config.field.heading_deg)
    cos_heading = math.cos(heading)
    sin_heading = math.sin(heading)
    world_yaw = heading + yaw
    return (
        x * cos_heading - y * sin_heading,
        x * sin_heading + y * cos_heading,
        math.atan2(math.sin(world_yaw), math.cos(world_yaw)),
    )


def _row_offsets(rows: RowsConfig) -> list[float]:
    return [(index - (rows.count - 1) / 2) * rows.spacing_m + (rows.offset_m if index == rows.count//2 else 0) for index in range(rows.count)]


def _ground_truth_point(config: ScenarioConfig, x: float, y: float, z: float = 0.0) -> dict:
    east, north, _ = transform_field_pose(config, x, y, 0.0)
    origin = config.origin
    latitude = origin.latitude_deg + math.degrees(north / EARTH_RADIUS_M)
    longitude = origin.longitude_deg + math.degrees(
        east / (EARTH_RADIUS_M * math.cos(math.radians(origin.latitude_deg)))
    )
    if not -180.0 <= longitude <= 180.0:
        longitude = (longitude + 180.0) % 360.0 - 180.0
    return {
        "field_m": [x, y, z],
        "world_enu_m": [east, north, z],
        "wgs84": {
            "latitude_deg": latitude,
            "longitude_deg": longitude,
            "elevation_m": origin.elevation_m + z,
        },
    }


def _rectangle(
    config: ScenarioConfig, x_min: float, x_max: float, half_width: float
) -> list[dict]:
    return [
        _ground_truth_point(config, x, y)
        for x, y in (
            (x_min, -half_width),
            (x_max, -half_width),
            (x_max, half_width),
            (x_min, half_width),
        )
    ]


def _centerline(config: ScenarioConfig, index: int, y: float) -> dict:
    half_row = config.rows.length_m / 2
    return {
        "id": index,
        "start": _ground_truth_point(config, -half_row, y),
        "end": _ground_truth_point(config, half_row, y),
    }


def build_ground_truth(config: ScenarioConfig) -> dict[str, object]:
    """Return exact configured geometry for offline evaluation as JSON data.

    Endpoints are at field level, ordered toward positive field x. The world
    pose yaw is counter-clockwise from east. Geographic azimuth increases
    clockwise from north. WGS84 horizontal coordinates use the field-scale
    equirectangular projection around the configured origin.
    """
    half_length = config.field.length_m / 2
    half_width = config.field.width_m / 2
    half_row = config.rows.length_m / 2
    row_offsets = _row_offsets(config.rows)
    lanes = [
        _centerline(config, index, (left + right) / 2)
        for index, (left, right) in enumerate(zip(row_offsets, row_offsets[1:]), start=1)
    ]
    pose = config.robot_pose
    _, _, field_yaw = transform_field_pose(config, 0.0, 0.0, 0.0)
    _, _, robot_yaw = transform_field_pose(config, pose.x_m, pose.y_m, math.radians(pose.yaw_deg))
    return {
        "schema_version": 1,
        "scenario": config.name,
        "seed": config.seed,
        "parameters": asdict(config),
        "coordinate_conventions": {
            "field_m": "Field-local x along rows, y left, z up, in meters",
            "world_enu_m": "East, north, up in meters from the field center",
            "wgs84": "Latitude and longitude in degrees, elevation in meters",
            "yaw_rad": "World yaw counter-clockwise from east, in radians",
            "azimuth_deg": "Geographic azimuth clockwise from north, in degrees",
        },
        "yaw_rad": field_yaw,
        "azimuth_deg": (90.0 - config.field.heading_deg) % 360.0,
        "row_count": config.rows.count,
        "free_corridor_width_m": config.rows.spacing_m - abs(config.rows.offset_m) - config.rows.thickness_m,
        "origin": asdict(config.origin),
        "field": {
            "length_m": config.field.length_m,
            "width_m": config.field.width_m,
            "corners": _rectangle(config, -half_length, half_length, half_width),
        },
        "missing_sections": [{"row": config.rows.count//2+1,
                              "field_x_m": [-config.rows.gap_m/2, config.rows.gap_m/2]}]
                            if config.rows.gap_m else [],
        "walls": {
            "length_m": config.rows.length_m,
            "height_m": config.rows.height_m,
            "thickness_m": config.rows.thickness_m,
            "spacing_m": config.rows.spacing_m,
        },
        "rows": [_centerline(config, index, y) for index, y in enumerate(row_offsets, start=1)],
        "lanes": lanes,
        "headlands": [
            {
                "side": side,
                "length_m": x_max - x_min,
                "width_m": config.field.width_m,
                "corners": _rectangle(config, x_min, x_max, half_width),
            }
            for side, x_min, x_max in (
                ("negative_x", -half_length, -half_row),
                ("positive_x", half_row, half_length),
            )
        ],
        "robot_pose": {
            **_ground_truth_point(config, pose.x_m, pose.y_m, pose.z_m),
            "yaw_rad": robot_yaw,
            "azimuth_deg": (90.0 - config.field.heading_deg - pose.yaw_deg) % 360.0,
        },
    }


def _add_box(
    world: ET.Element,
    name: str,
    pose: tuple[float, float, float, float, float, float],
    size: tuple[float, float, float],
    color: str,
) -> None:
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, pose))
    link = ET.SubElement(model, "link", name="link")
    collision = ET.SubElement(link, "collision", name="collision")
    visual = ET.SubElement(link, "visual", name="visual")
    for element in (collision, visual):
        box = ET.SubElement(ET.SubElement(element, "geometry"), "box")
        ET.SubElement(box, "size").text = " ".join(map(str, size))
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color


def render_world_sdf(config: ScenarioConfig) -> str:
    """Generate a self-contained Gazebo Classic world without robot plugins."""
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="geozigzag")
    spherical = ET.SubElement(world, "spherical_coordinates")
    ET.SubElement(spherical, "surface_model").text = "EARTH_WGS84"
    ET.SubElement(spherical, "world_frame_orientation").text = "ENU"
    ET.SubElement(spherical, "latitude_deg").text = str(config.origin.latitude_deg)
    ET.SubElement(spherical, "longitude_deg").text = str(config.origin.longitude_deg)
    ET.SubElement(spherical, "elevation").text = str(config.origin.elevation_m)
    ET.SubElement(spherical, "heading_deg").text = "0.0"

    sun = ET.SubElement(world, "light", name="sun", type="directional")
    ET.SubElement(sun, "cast_shadows").text = "true"
    ET.SubElement(sun, "diffuse").text = "0.85 0.85 0.85 1"
    ET.SubElement(sun, "specular").text = "0.15 0.15 0.15 1"
    ET.SubElement(sun, "direction").text = "-0.5 0.1 -0.85"

    _, _, field_yaw = transform_field_pose(config, 0.0, 0.0, 0.0)
    thickness = 0.10
    _add_box(
        world,
        "field",
        (0.0, 0.0, -thickness / 2, 0.0, 0.0, field_yaw),
        (config.field.length_m, config.field.width_m, thickness),
        "0.20 0.44 0.16 1",
    )
    rows = config.rows
    for index, y in enumerate(_row_offsets(rows), start=1):
        gap = rows.gap_m if index == rows.count//2+1 else 0
        length = (rows.length_m-gap)/2 if gap else rows.length_m
        for sign in (-1, 1) if gap else (0,):
            x = sign*(length+gap)/2
            east, north, yaw = transform_field_pose(config, x, y, 0.0)
            suffix = f"_{sign}" if gap else ""
            _add_box(world, f"crop_wall_{index}{suffix}",
                     (east, north, rows.height_m / 2, 0.0, 0.0, yaw),
                     (length, rows.thickness_m, rows.height_m), "1.0 0.36 0.03 1")
    ET.indent(sdf, space="  ")
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True) + "\n"


def write_scenario_outputs(config: ScenarioConfig, output_dir: Path) -> tuple[Path, Path]:
    """Write the world and its separate offline ground-truth file."""
    output_dir.mkdir(parents=True, exist_ok=True)
    world_path = output_dir / "field.world"
    ground_truth_path = output_dir / "ground_truth.json"
    world_path.write_text(render_world_sdf(config), encoding="utf-8")
    ground_truth = json.dumps(build_ground_truth(config), indent=2, allow_nan=False)
    ground_truth_path.write_text(ground_truth + "\n", encoding="utf-8")
    return world_path, ground_truth_path
