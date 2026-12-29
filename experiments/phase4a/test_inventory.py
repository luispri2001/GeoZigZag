"""Small filesystem fixtures for the historical index."""
import json
import zipfile

from experiments.phase4a.inventory import bag_flags, npz_info, run_record, records


def test_view_metadata_without_loading_arrays(tmp_path):
    with zipfile.ZipFile(tmp_path / "view_00.npz", "w") as archive:
        for name in ("rgb.npy", "depth_m.npy", "pose.npy", "points_frame.npy", "local_frame.npy"):
            archive.writestr(name, b"")
    count, rgb, pose, tf = npz_info(tmp_path)
    assert count == 1
    assert rgb == "npz_rgb=True|depth=True"
    assert pose == "npz_pose" and tf == "npz_frames"


def test_replay_preserves_source_and_missing_truth(tmp_path):
    run = tmp_path / "replay"
    run.mkdir()
    (run / "result.json").write_text(json.dumps({
        "scenario_id": "field", "seed": 12, "status": "ERROR", "frozen_source": "/old",
        "operator_edits": {"row_length_m": 18}}))
    record = run_record("3D", run)
    assert record["source"] == "/old"
    assert record["ground_truth"] == "unknown"
    assert "frozen_replay_not_new_acquisition" in record["limitations"]
    assert "operator_edit" in record["limitations"]


def test_empty_archive(tmp_path):
    assert list(records(tmp_path, tmp_path)) == []
    assert bag_flags([]) == ("unknown", "unknown")
