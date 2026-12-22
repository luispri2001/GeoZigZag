import json
from xml.etree import ElementTree as ET

import pytest

from experiments.phase3b.field import Field, generate


def test_reproducibility_and_shared_mesh(tmp_path):
    spec = Field(seed=3, rows=3, length_m=2, stage="V6")
    data = generate(spec, tmp_path / "a")
    generate(spec, tmp_path / "b")
    for f in ("canopy.obj", "canopy.mtl", "scene.json", "ground_truth.json"):
        assert (tmp_path / "a" / f).read_bytes() == (tmp_path / "b" / f).read_bytes()
    plants = json.loads((tmp_path / "a/ground_truth.json").read_text())["plants"]
    assert len(plants) == data["emerged"]
    tree = ET.parse(tmp_path / "a/field.world")
    assert len(tree.findall(".//collision/geometry/cylinder")) == len(plants)
    assert len(set(p["height_m"] for p in plants)) > len(plants) // 2
    assert min(p["lowest_leaf_m"] for p in plants) >= 0
    assert data["seeds_ha"] == pytest.approx(90000)
    with pytest.raises(FileExistsError):
        generate(spec, tmp_path / "a")


def test_layout_and_gaps(tmp_path):
    s = Field(
        seed=1,
        rows=3,
        length_m=3,
        pitches_m=[0.75, 0.85],
        gaps=[[1, -0.4, 0.4]],
        missing_fraction=0,
        headland_m=[2, 3],
        skew_m=[0.3, -0.4],
    )
    a = generate(s, tmp_path / "one")
    assert a["offsets_m"] == pytest.approx([-0.8, -0.05, 0.8])
    gt = json.loads((tmp_path / "one/ground_truth.json").read_text())
    assert all(not (-0.4 <= p["x_m"] <= 0.4) for p in gt["plants"] if p["row"] == 1)
    assert a["missing"] > 0
    assert a["boundary"][0][0] != a["boundary"][-1][0]


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(pitches_m=[0.9]),
        dict(length_m=-1),
        dict(missing_fraction=1.1),
        dict(stage="unknown"),
        dict(heading_deg=float("nan")),
    ],
)
def test_bad_input(kwargs):
    with pytest.raises(ValueError):
        Field(**kwargs)


def test_visible_from_both_sides_and_yaw_alignment(tmp_path):
    generate(Field(rows=2, length_m=1, heading_deg=90), tmp_path / "sample")
    obj = (tmp_path / "sample/canopy.obj").read_text()
    faces = {
        tuple(line.split()[1:]) for line in obj.splitlines() if line.startswith("f ")
    }
    assert sum(face[::-1] in faces for face in faces) > 0.85 * len(faces)
    for p in json.loads((tmp_path / "sample/ground_truth.json").read_text())["plants"]:
        assert p["east_m"] == pytest.approx(-p["y_m"])
        assert p["north_m"] == pytest.approx(p["x_m"])
