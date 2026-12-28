import json

import pytest

from .baseline_results import digest, export_row, pooled, summarize


def test_pooled_uses_sample_counts():
    assert pooled([], "x") is None
    assert pooled([dict(x=dict(n=0, rmse=None)), dict(x=dict(n=3, rmse=2)),
                   dict(x=dict(n=1, rmse=0))], "x") == pytest.approx(3**.5)


def test_refusal_kept_without_tracking_or_ground_truth(tmp_path):
    path = tmp_path / "result.json"
    path.write_text(json.dumps(dict(status="SAFE_REJECTION", session_id="s", scene_dir="abc",
                                    failure="length", evaluation={})))
    result = summarize(tmp_path)
    row = export_row(result, tmp_path)
    assert row["failure"] == "length"
    assert row["result_sha256"] == digest(path)
    assert "mean_aisle_rmse_m" not in row
    path.write_text("{}")
    with pytest.raises(ValueError, match="Stale cache"):
        export_row(result, tmp_path)


def test_terminal_status_before_teardown_is_not_final(tmp_path, monkeypatch):
    from .baseline_results import main
    run = tmp_path / "survey/e2e/early"
    run.mkdir(parents=True)
    (run / "result.json").write_text(json.dumps(dict(status="RECON_PROVISIONAL_GEOMETRY")))
    monkeypatch.setattr("sys.argv", ["ledger", str(tmp_path), str(tmp_path / "cache"),
                                     str(tmp_path / "out.csv")])
    with pytest.raises(ValueError, match="Unfinished run"):
        main()
    assert not (tmp_path / "cache/early.json").exists()
