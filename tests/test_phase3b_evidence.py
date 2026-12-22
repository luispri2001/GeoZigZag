import json
import pytest
from experiments.phase3b.benchmark import _read_stat_values
from experiments.phase3b.probe import evaluate, prepare
from experiments.phase3b.field import Field, generate


def test_gz_csv():
    assert _read_stat_values("0.98, 3.125, 3.225, F") == (3.125, 3.225)


def test_control_must_reach_ground(tmp_path):
    generate(Field(rows=2, length_m=1), tmp_path / "scene")
    out = tmp_path / "probe"
    prepare(tmp_path / "scene", out)
    poses = out / "poses.txt"
    manifest = json.loads((out / "probe.json").read_text())
    for i, control in enumerate([0.025, 0.18]):
        z = manifest["stem_height_m"] + 0.025
        poses.write_text(
            (f"probe_on_stem 0 0 {z} 0 0 0\nprobe_bare_soil 0 0 {control} 0 0 0\n") * 5
        )
        assert evaluate(poses, out / f"{i}.json")["collision_calibration_pass"] == (
            i == 0
        )
    poses.write_text("")
    with pytest.raises(ValueError):
        evaluate(poses, out / "empty.json")


def test_detect_versioned_server(monkeypatch):
    from experiments.phase3b import benchmark

    monkeypatch.setattr(
        benchmark, "_process_exe", lambda pid: "/usr/bin/gzserver-11.10.2"
    )
    assert benchmark._host_gzservers()
