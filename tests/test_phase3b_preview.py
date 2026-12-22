"""Offline contract tests for the Phase 3B camera-world preparation CLI."""

from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from experiments.phase3b.preview import main, prepare


def _scene(tmp_path: Path, *, heading: float = 30.0) -> tuple[Path, Path]:
    source = tmp_path / "scene"
    source.mkdir()
    world = ET.fromstring("""<sdf version='1.6'><world name='field'>
      <physics name='default_physics' type='ode'/>
      <model name='soil'><static>true</static><link name='soil'/></model>
      <model name='plant_r001_p0001'><static>true</static><link name='plant'/></model>
    </world></sdf>""")
    ET.ElementTree(world).write(
        source / "field.world", encoding="utf-8", xml_declaration=True
    )
    (source / "scene.json").write_text(
        json.dumps(
            {
                "length_m": 20.0,
                "offsets_m": [-1.0, 0.0, 1.0],
                "stage": "V6",
                "height_m": 1.2,
                "boundary": [[-10, -2], [10, -2], [10, 2], [-10, 2]],
                "heading_deg": heading,
            }
        ),
        encoding="utf-8",
    )
    return source, source / "field.world"


def test_prepare_adds_five_saved_static_cameras_and_preserves_input(
    tmp_path: Path,
) -> None:
    source, source_world = _scene(tmp_path)
    original = source_world.read_bytes()
    output = tmp_path / "preview"

    derived = prepare(source, output)

    assert source_world.read_bytes() == original
    assert derived == output / "field.world"
    root = ET.parse(derived).getroot()
    models = root.findall("world/model")
    cameras = [
        model
        for model in models
        if (model.get("name") or "").startswith("phase3b_camera_")
    ]
    assert len(cameras) == 5
    assert all(model.findtext("static") == "true" for model in cameras)
    assert {model.get("name") for model in cameras} == {
        "phase3b_camera_aerial",
        "phase3b_camera_exterior",
        "phase3b_camera_robot_height",
        "phase3b_camera_zed_headland",
        "phase3b_camera_interior",
    }
    manifest = json.loads((output / "preview.json").read_text(encoding="utf-8"))
    assert manifest["capture_mode"] == "gazebo_classic_sdf_camera_save"
    assert manifest["source_world_sha256"]
    assert manifest["derived_world_sha256"]
    sensors = [sensor for model in cameras for sensor in model.findall("link/sensor")]
    assert len(sensors) == 5
    assert all(sensor.get("type") == "camera" for sensor in sensors)
    assert all(
        sensor.find("camera/save[@enabled='true']") is not None for sensor in sensors
    )
    zed = next(
        sensor for sensor in sensors if sensor.get("name") == "zed_headland_sensor"
    )
    assert float(zed.findtext("camera/horizontal_fov")) == pytest.approx(
        math.radians(80), abs=1e-8
    )
    zed_pose = next(
        model.findtext("link/pose")
        for model in cameras
        if model.get("name") == "phase3b_camera_zed_headland"
    )
    assert zed_pose is not None
    assert float(zed_pose.split()[2]) == pytest.approx(0.20)
    assert (output / "images" / "aerial").is_dir()
    assert (output / "images" / "zed_headland").is_dir()


def test_heading_rotates_camera_world_position_and_yaw(tmp_path: Path) -> None:
    source, _ = _scene(tmp_path, heading=90.0)
    output = tmp_path / "preview"
    prepare(source, output)
    manifest = json.loads((output / "preview.json").read_text(encoding="utf-8"))
    zed = next(view for view in manifest["views"] if view["name"] == "zed_headland")
    x, y, _z, _roll, _pitch, yaw = zed["pose_world"]
    assert x == pytest.approx(-zed["origin_field_m"][1], abs=1e-8)
    assert y == pytest.approx(zed["origin_field_m"][0], abs=1e-8)
    assert yaw == pytest.approx(math.pi / 2, abs=1e-8)


@pytest.mark.parametrize(
    "patch",
    [
        {"length_m": float("nan")},
        {"offsets_m": [1.0, -1.0]},
        {"offsets_m": [0.0, 0.0]},
        {"boundary": [[0, 0], [1, 1], [2, 2]]},
        {"stage": ""},
    ],
)
def test_invalid_manifest_is_rejected_without_output(
    tmp_path: Path, patch: dict[str, object]
) -> None:
    source, _ = _scene(tmp_path)
    path = source / "scene.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    data.update(patch)
    path.write_text(json.dumps(data), encoding="utf-8")
    output = tmp_path / "preview"
    with pytest.raises(ValueError):
        prepare(source, output)
    assert not output.exists()


def test_refuses_input_or_nonempty_output_directory(tmp_path: Path) -> None:
    source, _ = _scene(tmp_path)
    with pytest.raises(ValueError, match="separate"):
        prepare(source, source)
    output = tmp_path / "existing"
    output.mkdir()
    (output / "keep.txt").write_text("preserve", encoding="utf-8")
    with pytest.raises(FileExistsError):
        prepare(source, output)
    assert (output / "keep.txt").read_text(encoding="utf-8") == "preserve"


def test_rejects_robot_in_source_world(tmp_path: Path) -> None:
    source, world_path = _scene(tmp_path)
    root = ET.parse(world_path).getroot()
    ET.SubElement(root.find("world"), "model", name="wildboar")
    ET.ElementTree(root).write(world_path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(ValueError, match="robot"):
        prepare(source, tmp_path / "preview")


def test_cli_reports_failure_and_success(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    source, _ = _scene(tmp_path)
    output = tmp_path / "preview"
    assert main([str(source), str(output)]) == 0
    assert "field.world" in capsys.readouterr().out
    assert main([str(source), str(output)]) == 2
    assert "already exists" in capsys.readouterr().err
