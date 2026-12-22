import json
from math import isclose
from xml.etree import ElementTree as ET

import pytest

from experiments.phase3b.field import Field, generate as generate_field
from experiments.phase3b.terrain import LEVELS, generate, height


def test_terrain_profiles_are_deterministic_and_fade_at_headlands():
    scene = {
        "boundary": [[-5, -2], [5, -2], [5, 2], [-5, 2]],
        "length_m": 8,
        "offsets_m": [-0.75, 0.0, 0.75],
        "pitch_m": 0.75,
    }
    assert height(scene, "T0", 0, 0) == 0
    assert height(scene, "T2", 0, -0.75) == pytest.approx(0.10)
    assert height(scene, "T2", 0, -0.375) == pytest.approx(0.0, abs=1e-12)
    assert height(scene, "T2", -5, 0) == pytest.approx(0.0)
    grade = height(scene, "T3", 1, -0.75) - height(scene, "T3", -1, -0.75)
    assert grade == pytest.approx(0.02)
    assert height(scene, "T4", 1.2, 0.3) != pytest.approx(height(scene, "T3", 1.2, 0.3))
    with pytest.raises(ValueError):
        height(scene, "T5", 0, 0)
    assert set(LEVELS) == {"T0", "T1", "T2", "T3", "T4"}


def test_derived_scene_uses_same_upward_terrain_mesh_for_visual_and_collision(tmp_path):
    source = tmp_path / "source"
    generate_field(Field(rows=2, length_m=2, missing_fraction=0), source)
    output = tmp_path / "derived"
    generated = generate(source, output, "T2")
    root = ET.parse(output / "field.world").getroot()
    soil = root.find(".//model[@name='soil']")
    refs = [node.text for node in soil.findall(".//geometry/mesh/uri")]
    assert len(refs) == 2 and all(value.endswith("/terrain.obj") for value in refs)
    assert float(soil.find("pose").text.split()[-1]) == pytest.approx(0)
    crop_refs = root.find(".//model[@name='maize']").findall(
        ".//visual/geometry/mesh/uri"
    )
    assert len(crop_refs) == 1 and crop_refs[0].text.endswith("/derived/canopy.obj")
    assert generated["terrain"]["mesh_triangles"] <= 750_000
    vertices, faces = [], []
    for line in (output / "terrain.obj").read_text().splitlines():
        if line.startswith("v "):
            vertices.append(tuple(map(float, line.split()[1:])))
        elif line.startswith("f "):
            faces.append(tuple(int(v) - 1 for v in line.split()[1:]))
    assert len(faces) == generated["terrain"]["mesh_triangles"]
    a, b, c = (vertices[i] for i in faces[0])
    cross_z = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    assert cross_z > 0
    truth = json.loads((output / "ground_truth.json").read_text())
    assert all("terrain_height_m" in plant for plant in truth["plants"])
    assert any(not isclose(p["terrain_height_m"], 0) for p in truth["plants"])
    assert (output / "canopy.mtl").exists()
    with pytest.raises(FileExistsError):
        generate(source, output, "T0")


def test_level_specific_friction_and_flat_level(tmp_path):
    source = tmp_path / "source"
    generate_field(Field(rows=2, length_m=1, missing_fraction=0), source)
    t0 = tmp_path / "t0"
    t4 = tmp_path / "t4"
    generate(source, t0, "T0")
    generate(source, t4, "T4")
    flat = json.loads((t0 / "scene.json").read_text())
    rough = json.loads((t4 / "scene.json").read_text())
    assert flat["terrain"]["ridge_height_m"] == 0
    assert rough["terrain"]["friction_mu"] < flat["terrain"]["friction_mu"]
    assert "<mu>0.5</mu>" in (t4 / "field.world").read_text()
    assert "Gazebo/Dirt" not in (t4 / "field.world").read_text()


def test_even_and_irregular_rows_are_on_crests():
    rows = [-1.125, -0.405, 0.385, 1.125]
    scene = dict(offsets_m=rows, length_m=8, boundary=[[-7, -3], [7, 3]])
    for offset in rows:
        assert height(scene, "T2", 0, offset) == pytest.approx(0.10)
    for a, b in zip(rows, rows[1:]):
        assert height(scene, "T2", 0, (a + b) / 2) == pytest.approx(0)


def test_never_derive_inside_source_or_rebase_twice(tmp_path):
    source = tmp_path / "source"
    generate_field(Field(rows=2, length_m=1), source)
    with pytest.raises(ValueError):
        generate(source, source / "nested", "T0")
    output = tmp_path / "flat"
    generate(source, output, "T0")
    with pytest.raises(ValueError):
        generate(output, tmp_path / "twice", "T2")
