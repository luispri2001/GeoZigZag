import json

from experiments.phase3a.gallery import render


def test_gallery_links_campaign_media_and_holdout(tmp_path):
    runs = tmp_path / "runs"
    scenario = runs / "campaign_v3" / "S08"
    (scenario / "eval").mkdir(parents=True)
    (scenario / "exec").mkdir()
    (scenario / "result.json").write_text(json.dumps({
        "scenario_id": "S08", "label": "holdout seed", "description": "Independent test",
        "heading_deg": 80, "row_count": 3, "row_spacing_m": 1.05,
        "status": "MISSION_COMPLETE", "stages": {"execution": "PASS"},
        "trajectory_metrics": {"completed": True, "waypoints_completed": 42,
                               "waypoints_total": 42, "lateral_rmse_m": .004},
    }))
    (scenario / "exec" / "pov.mp4").write_bytes(b"video")
    (scenario / "eval" / "trajectory.svg").write_text("<svg></svg>")
    output = runs / "index.html"
    assert render(runs, output) == 1
    page = output.read_text()
    assert "S08" in page and "HOLDOUT" in page and "MISSION_COMPLETE" in page
    assert "campaign_v3/S08/exec/pov.mp4" in page
    assert "campaign_v3/S08/eval/trajectory.svg" in page
    assert "1 / 1 missions complete" in page


def test_gallery_reports_no_runs(tmp_path):
    import pytest

    with pytest.raises(ValueError, match="No campaign results"):
        render(tmp_path / "empty", tmp_path / "index.html")


def test_campaign_summary_without_materialized_scenario_directory(tmp_path):
    runs = tmp_path / "runs"
    summary = runs / "campaign_v3"
    summary.mkdir(parents=True)
    (summary / "summary.json").write_text(json.dumps({"scenarios": [{
        "scenario_id": "S09", "label": "holdout perspective", "status": "MISSION_COMPLETE",
        "trajectory_metrics": {"completed": True},
    }]}))
    output = tmp_path / "index.html"
    render(runs, output)
    assert "S09" in output.read_text()
    assert "HOLDOUT" in output.read_text()


def test_gallery_indexes_multiple_roots_and_generalization_holdouts(tmp_path):
    r1, r2 = tmp_path / "r1", tmp_path / "r2"
    (r1 / "continuous" / "C04").mkdir(parents=True)
    (r1 / "continuous" / "C04" / "result.json").write_text(json.dumps({
        "scenario_id": "S01", "status": "MISSION_COMPLETE", "stages": {"execution": "PASS"},
    }))
    (r2 / "continuous" / "G06").mkdir(parents=True)
    (r2 / "continuous" / "G06" / "result.json").write_text(json.dumps({
        "scenario_id": "G06", "status": "MISSION_COMPLETE", "stages": {"execution": "PASS"},
    }))
    out = tmp_path / "gallery" / "index.html"
    assert render(r1, out, extra_roots=[r2]) == 2
    page = out.read_text()
    assert "C04" in page and "G06" in page and "HOLDOUT" in page and "2 / 2 missions complete" in page
