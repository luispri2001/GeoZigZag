from xml.etree import ElementTree as ET
import pytest
from experiments.phase3b.track import calibration_world
from experiments.phase3b.field import Field, generate


def test_isolated_empty_terrain(tmp_path, monkeypatch):
    generate(Field(length_m=1), tmp_path / "scene")
    with pytest.raises(ValueError):
        calibration_world(tmp_path / "scene", tmp_path / "run", 0, "/wildboar_sim")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("GAZEBO_MASTER_URI", "http://127.0.0.1:11566")
    monkeypatch.setenv("GZZ3_CONTACTS", __file__)
    world = calibration_world(
        tmp_path / "scene", tmp_path / "run", 221, "/wildboar_sim"
    )
    models = ET.parse(world).findall("world/model")
    assert [m.get("name") for m in models] == ["soil"]
    assert models[0].find("link/collision") is not None
