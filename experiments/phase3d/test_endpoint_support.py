"""Offline endpoint ablation tests using synthetic archives."""
import json
import os
from pathlib import Path

import numpy as np
import pytest

from experiments.phase3d.endpoint_support import analyze, crop_indices, load_function, load_views


def archive(tmp_path):
    fit = dict(angle_rad=0., spans_m=[[0., 4.], [0., 4.]], offsets_m=[-1., 1.], reliable=True)
    views = []
    history = []
    for i, yaw in enumerate([0., .1, 3.]):
        pose = np.array([i*.1, 0., yaw])
        points = np.array([[4.5, 0., 0.], [4., 1., .2]])
        np.savez(tmp_path / f"view_{i:02d}.npz", points=points, local=points,
                 pose=pose, stamp_s=float(i + 1))
        history.append(dict(view=i + 1, stamp_s=float(i + 1), pose=pose.tolist(), fit=fit))
        views.append(dict(pose=pose))
    path = tmp_path / "decision.json"
    path.write_text(json.dumps(dict(history=history, final_fit=fit,
                                    longitudinal=dict(depth_limit_m=15))))
    return path, views


def test_fixed_and_refit_are_separate(tmp_path):
    path, views = archive(tmp_path)
    assert crop_indices(views, [dict(fit=dict(angle_rad=0.))]*3) == [0, 1]
    fits = []
    def fit(observations):
        fits.append(len(observations))
        return dict(angle_rad=.2, spans_m=[[0., 5.]], offsets_m=[0.], reliable=True)
    def assess(f, observations, depth):
        return dict(status="test", angle=f["angle_rad"], n=len(observations))
    result = analyze(path, assess, fit)
    assert result["fixed_all"]["angle"] == 0
    assert result["refit_all"]["angle"] == .2
    assert result["views"][0]["fixed_without"]["n"] == 2
    assert result["views"][0]["refit_heldout"]["n"] == 1
    assert fits == [2, 1, 1]
    assert not result["views"][2]["crop_fit_selected"]


def test_reject_changed_archive(tmp_path):
    path, _ = archive(tmp_path)
    d = json.loads(path.read_text())
    d["history"][1]["stamp_s"] += .1
    path.write_text(json.dumps(d))
    with pytest.raises(ValueError, match="does not match"):
        load_views(path)


def test_real_assessor_on_synthetic_evidence(tmp_path):
    root = os.environ.get("GEOZIGZAG_MATRIX_ROOT")
    if not root:
        pytest.skip("Set GEOZIGZAG_MATRIX_ROOT to test the consolidation assessor")
    assess = load_function(Path(root) / "geozigzag/longitudinal.py", "assess")
    fit = dict(angle_rad=0., spans_m=[[0., 4.], [0., 4.]], offsets_m=[-1., 1.], reliable=True)
    points = np.array([[4., -1., .2], [4., 1., .2], [5., 0., 0.],
                       [5., .1, 0.], [5., -.1, 0.], [5., .2, 0.]])
    views = [dict(points=points, pose=[0, 0, 0])]
    assert assess(fit, views)["status"] == "indeterminate"
    assert assess(fit, views * 2)["status"] == "confirmed_observed"
