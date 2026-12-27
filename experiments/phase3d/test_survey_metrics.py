"""Synthetic offline checks for survey metrics, including frame and edit separation."""
import csv
import json
import math

import numpy as np
import pytest

from experiments.phase3d.survey_metrics import (
    axis_error, evaluate, fitted_metrics, observed_support, recognition_safety, rotate_xy,
)


def test_axis_and_rotation():
    assert axis_error(math.pi + 0.1) == pytest.approx(0.1)
    assert rotate_xy([[1, 0]], math.pi / 2)[0] == pytest.approx([0, 1])


def test_fitted_geometry_and_unobserved_length():
    scene = {"heading_deg": 0, "length_m": 10, "offsets_m": [-1, 1]}
    decision = {
        "geographic_anchor": {"origin_wgs84": [0, 0], "origin_yaw_enu_rad": 0},
        "final_fit": {"angle_rad": 0, "offsets_m": [-1, 1], "spans_m": [[-3, 3], [-3, 3]],
                      "uncertainty_m": [.02, .03], "bilateral": [True, False],
                      "diagnostics": {"angular_uncertainty_rad": .01}},
    }
    metrics = fitted_metrics(decision, scene, (0, 0))
    assert metrics["lateral_mae_m"] == pytest.approx(0)
    assert metrics["pitch_mae_m"] == pytest.approx(0)
    assert metrics["endpoint_errors_m"] == pytest.approx([2, -2])
    assert metrics["fitted_span_median_m"] == 6
    assert metrics["longitudinal_evidence"] is None
    assert metrics["bilateral_fraction"] == .5
    decision["final_fit"]["offsets_m"] = [-1]
    assert fitted_metrics(decision, scene, (0, 0))["lateral_mae_m"] is None


def test_point_support_uses_frame_and_does_not_claim_visibility(tmp_path):
    scene = {"heading_deg": 0, "length_m": 4, "offsets_m": [-1, 1]}
    anchor = {"origin_wgs84": [0, 0], "origin_yaw_enu_rad": 0}
    path = tmp_path / "view_00.npz"
    np.savez(path, points=[[0, -1, .1], [1, 1, .1], [0, 1, 2]],
             points_frame="first_observation_base_link_FLU_ground_relative")
    result = observed_support([path], anchor, scene, (0, 0), bin_m=1)
    assert result["per_row_fraction"] == pytest.approx([.25, .25])
    assert "not visibility" in result["definition"]
    np.savez(path, points=[[0, -1, .1]], points_frame="unknown")
    with pytest.raises(ValueError, match="Unsupported point frame"):
        observed_support([path], anchor, scene, (0, 0))


def test_recognition_safety_excludes_execution_contacts(tmp_path):
    world = tmp_path / "world"
    world.mkdir()
    scene = tmp_path / "scene"
    scene.mkdir()
    (scene / "ground_truth.json").write_text(json.dumps({"plants": [{"east_m": 1, "north_m": 0, "radius_m": .1}]}))
    (tmp_path / "result.json").write_text(json.dumps({"scene_dir": str(scene)}))
    with (world / "poses.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp_ns", "bx", "by", "bqx", "bqy", "bqz", "bqw"])
        for t in (1, 2, 3):
            w.writerow([t * 10**9, 0, 0, 0, 0, 0, 1])
    with (world / "contacts.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp_ns", "collision1", "collision2"])
        w.writerow([2 * 10**9, "robot", "plant_1"])
        w.writerow([3 * 10**9, "robot", "plant_1"])
    decision = {"history": [{"stamp_s": 1}, {"stamp_s": 2}]}
    footprint = {"xy": [[-.2, -.2], [.2, -.2], [.2, .2], [-.2, .2]]}
    result = recognition_safety(tmp_path, decision, footprint)
    assert result["min_oriented_stem_gap_m"] == pytest.approx(.7)
    assert result["crop_contact_samples"] == 1
    assert result["samples"] == 2


def test_operator_length_does_not_replace_observed_geometry(tmp_path):
    scene = tmp_path / "scene"
    scene.mkdir()
    (scene / "field.world").write_text("<sdf><world/></sdf>")
    (scene / "scene.json").write_text(json.dumps({"heading_deg": 0, "length_m": 10, "offsets_m": [-1, 1]}))
    (scene / "ground_truth.json").write_text('{"plants": []}')
    session = tmp_path / "studio_sessions" / "test"
    (session / "recon").mkdir(parents=True)
    (session / "mission").mkdir()
    decision = {"geographic_anchor": {"origin_wgs84": [42.6, -5.57], "origin_yaw_enu_rad": 0},
                "final_fit": {"angle_rad": 0, "offsets_m": [-1, 1], "spans_m": [[-3, 3], [-3, 3]]}}
    (session / "recon" / "decision.json").write_text(json.dumps(decision))
    (session / "mission" / "mission.json").write_text(json.dumps({"geometry": {"row_length_m": 10}}))
    (tmp_path / "result.json").write_text(json.dumps({"scene_dir": str(scene), "session_id": "test",
                                                     "operator_edits": {"row_length_m": 10}}))
    report = evaluate(tmp_path)
    assert report["observed"]["fitted_span_median_m"] == 6
    assert report["mission_row_length_m"] == 10
    assert report["mission_length_source"] == "operator_edit"
    assert report["input_sha256"]
