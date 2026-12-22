import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from geozigzag_gazebo.scenario import (
    CameraConfig,
    FieldConfig,
    NoiseConfig,
    OriginConfig,
    RobotPoseConfig,
    RowsConfig,
    ScenarioConfig,
)
from experiments.phase3a.simulation.cornfield import generate


ASSETS = Path("/home/robotica/easynav_sim_ws/src/simulation_assets")


def nominal_scenario(seed=53):
    return ScenarioConfig(
        name="phase3a_nominal",
        seed=seed,
        field=FieldConfig(length_m=18.0, width_m=7.0, heading_deg=32.0),
        rows=RowsConfig(count=4, length_m=16.0, spacing_m=1.05),
        origin=OriginConfig(latitude_deg=42.6, longitude_deg=-5.57, elevation_m=840.0),
        robot_pose=RobotPoseConfig(x_m=-7.0, y_m=-1.575, yaw_deg=32.0),
        camera=CameraConfig(),
        noise=NoiseConfig(),
    )


def test_generated_maize_world_has_stable_ids_and_matching_geometry(tmp_path):
    world_path, truth_path = generate(nominal_scenario(), tmp_path, assets_root=ASSETS)

    tree = ET.parse(world_path)
    world = tree.find("world")
    truth = json.loads(truth_path.read_text())
    plants = [model for model in world.findall("model") if model.get("name", "").startswith("plant_")]

    assert len(plants) == 4 * 64
    assert len({plant.get("name") for plant in plants}) == len(plants)
    assert world.find("spherical_coordinates/heading_deg").text == "180.0"
    assert not world.findall("state")

    truth_by_id = {plant["plant_id"]: plant for plant in truth["plants"]}
    assert set(truth_by_id) == {plant.get("name") for plant in plants}
    assert truth["row_count"] == 4
    assert truth["lane_count"] == 3
    assert truth["world_sha256"] == hashlib.sha256(world_path.read_bytes()).hexdigest()

    first = plants[0]
    collisions = first.findall("link/collision")
    assert {collision.get("name") for collision in collisions} == {"stem"}
    mesh_uri = first.findtext("link/collision[@name='canopy_mesh']/geometry/mesh/uri")
    assert mesh_uri is None
    visual_uri = first.findtext("link/visual/geometry/mesh/uri")
    assert visual_uri in {f"model://corn_{variant}/meshes/corn.dae" for variant in (3, 4, 5)}
    assert first.find("link/collision[@name='stem']/geometry/cylinder") is not None
    assert truth_by_id[first.get("name")]["model_name"] == first.get("name")
    assert truth_by_id[first.get("name")]["canopy_collision"] is None
    assert truth_by_id[first.get("name")]["world_enu_m"][2] == pytest.approx(0.05)
    assert truth_by_id[first.get("name")]["wgs84"]["elevation_m"] == pytest.approx(840.05)


def test_generation_is_deterministic_and_omissions_are_explicit(tmp_path):
    omitted_id = "plant_r002_p0003"
    first_dir = tmp_path / "first"
    second_dir = tmp_path / "second"

    first_world, first_truth = generate(
        nominal_scenario(seed=7), first_dir, assets_root=ASSETS,
        plant_spacing_m=0.8, plant_jitter_m=0.04,
        missing_plant_ids={omitted_id}, scale_range=(0.24, 0.26),
    )
    second_world, second_truth = generate(
        nominal_scenario(seed=7), second_dir, assets_root=ASSETS,
        plant_spacing_m=0.8, plant_jitter_m=0.04,
        missing_plant_ids={omitted_id}, scale_range=(0.24, 0.26),
    )

    assert first_world.read_bytes() == second_world.read_bytes()
    assert first_truth.read_bytes() == second_truth.read_bytes()
    truth = json.loads(first_truth.read_text())
    assert omitted_id in truth["missing_plant_ids"]
    assert omitted_id not in {plant["plant_id"] for plant in truth["plants"]}
    assert any(plant["scale"] != 0.25 for plant in truth["plants"])


def test_truth_positions_apply_field_heading_and_wgs84_projection(tmp_path):
    world_path, truth_path = generate(nominal_scenario(seed=11), tmp_path, assets_root=ASSETS)
    first = json.loads(truth_path.read_text())["plants"][0]
    x_m, y_m = first["field_xy_m"]
    east_m, north_m = first["world_enu_m"][:2]

    assert east_m == pytest.approx(x_m * math.cos(math.radians(32)) - y_m * math.sin(math.radians(32)))
    assert north_m == pytest.approx(x_m * math.sin(math.radians(32)) + y_m * math.cos(math.radians(32)))
    assert first["wgs84"]["latitude_deg"] == pytest.approx(
        42.6 + math.degrees(north_m / 6_378_137.0)
    )
    assert ET.parse(world_path).findtext("world/spherical_coordinates/heading_deg") == "180.0"


def test_summit_mesh_collision_can_be_enabled_for_contact_comparison(tmp_path):
    world_path, truth_path = generate(
        nominal_scenario(), tmp_path, assets_root=ASSETS, canopy_collision_enabled=True,
    )
    model = next(
        model for model in ET.parse(world_path).findall("world/model")
        if model.get("name", "").startswith("plant_")
    )

    assert {collision.get("name") for collision in model.findall("link/collision")} == {
        "canopy_mesh", "stem",
    }
    assert model.find("link/collision[@name='stem']/surface") is None
    truth = json.loads(truth_path.read_text())
    assert truth["plants"][0]["canopy_collision"]["shape"] == "Summit Agriculture COLLADA mesh"


def test_row_specific_offsets_and_lengths_are_exported(tmp_path):
    offsets = (-1.6, -0.5, 0.65, 1.8)
    lengths = (15.0, 14.0, 13.0, 16.0)
    _, truth_path = generate(
        nominal_scenario(), tmp_path, assets_root=ASSETS,
        plant_spacing_m=0.8, row_offsets_m=offsets, row_lengths_m=lengths,
    )
    truth = json.loads(truth_path.read_text())

    assert [row["field_offset_m"] for row in truth["rows"]] == list(offsets)
    assert [row["configured_length_m"] for row in truth["rows"]] == list(lengths)
    assert truth["lanes"][0]["nominal_stem_clear_width_m"] == pytest.approx(1.06)
    assert truth["rows"][0]["axis_world_enu"] == pytest.approx([
        math.cos(math.radians(32)), math.sin(math.radians(32)),
    ])


def test_generation_does_not_replace_existing_run_artifacts(tmp_path):
    world_path, _ = generate(nominal_scenario(), tmp_path, assets_root=ASSETS)
    prior = world_path.read_bytes()

    with pytest.raises(FileExistsError, match="output exists"):
        generate(nominal_scenario(seed=99), tmp_path, assets_root=ASSETS)

    assert world_path.read_bytes() == prior


def test_invalid_jitter_or_unavailable_asset_fails_closed(tmp_path):
    with pytest.raises(ValueError, match="jitter"):
        generate(
            nominal_scenario(), tmp_path / "bad-jitter", assets_root=ASSETS,
            plant_spacing_m=0.2, plant_jitter_m=0.1,
        )
    with pytest.raises(FileNotFoundError, match=r"corn_\[345\]"):
        generate(nominal_scenario(), tmp_path / "bad-assets", assets_root=tmp_path / "missing")
