"""Synthetic offline tests for paired navigation analysis."""
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from experiments.phase3d.paired_metrics import (
    analyze, compare, latest, project_segments, reference_peaks, segments, smoothness,
)


def write_json(path, value):
    path.write_text(json.dumps(value))


def write_stream(path, rows):
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def make_run(root, status="MISSION_COMPLETE"):
    root.mkdir()
    a = root / "analysis"
    n = root / "navigation"
    a.mkdir()
    n.mkdir()
    meta = dict(scenario_id="D01", stage="V6", rows=2, length_m=3,
                pitches_m=[1], heading_deg=0, seed=10, missing_fraction=0,
                gaps=[], spawn={}, operator_edits={}, status=status)
    spacing = 1.8 if root.name == "b" else 3.5
    meta.update(session_id="test", frozen_config_commit="abc", frozen_source="archived", spacing_m=spacing)
    write_json(root / "result.json", meta)
    w = [dict(phase="row", action="drive") for _ in range(4)]
    (n / "waypoints.yaml").write_text(yaml.safe_dump(dict(waypoints=w)))
    for folder in ("mission", "execution"):
        d = root / "studio_sessions/test" / folder
        d.mkdir(parents=True)
        (d / "waypoints.yaml").write_bytes((n / "waypoints.yaml").read_bytes())
    write_json(d / "execution_result.json", dict(min_spacing_m=spacing))
    write_json(n / "capture.json", dict(min_spacing_m=spacing, commit="abc", sha256={}))
    write_json(n / "phase3c_nav2.yaml", dict(planner_server=dict(ros__parameters=dict(
        GridBased=dict(w_traversal_cost=0.0 if root.name == "c" else 2.0)))))
    np.savetxt(a / "gps_enu.csv", [[0, 0], [1, 0], [2, 0], [3, 0]],
               delimiter=",", header="east_m,north_m", comments="")
    write_json(a / "quality.json", dict(offset_m=[0, 0], issues=[]))
    goals = [dict(goal_index=i, source_indices=[i], map_x=i, map_y=0) for i in range(4)]
    write_json(a / "dispatch.json", dict(dispatch_ns=1_000_000_000, terminal_ns=2_000_000_000,
                                         goals_map=goals, goal_transitions=[
                                             dict(index=2, observed_ns=1_000_000_000)]))
    np.savetxt(a / "truth.csv", [[1_100_000_000, 1.5, .1, 0, .2, 0],
                                 [1_200_000_000, 1.6, .1, 0, .2, 0]],
               delimiter=",", header="stamp_ns,east_m,north_m,yaw_rad,gap_m,sdf_plant_index", comments="",
               fmt="%.9f")
    od = [dict(receive_ns=t, stamp_ns=t, frame="map", child="base_link",
               pose=[x, .12, 0]) for t, x in [(1_100_000_000, 1.5), (1_200_000_000, 1.6)]]
    write_stream(a / "global_odom.jsonl", od)
    write_stream(a / "plan.jsonl", [dict(receive_ns=1_000_000_000, stamp_ns=1_000_000_000,
                frame="map", path=[[1, 0, 0], [1.5, .1, 0], [2, 0, 0]])])
    write_stream(a / "received_global_plan.jsonl", [dict(receive_ns=1_100_000_000,
                stamp_ns=1_100_000_000, frame="base_link", path=[[0, 0, 0], [.5, -.12, 0]])])
    write_stream(a / "wildboar_sim__cmd_vel.jsonl",
                 [dict(receive_ns=1_100_000_000, wz=.1), dict(receive_ns=1_200_000_000, wz=.2)])
    return root


def test_projection_and_staleness():
    route = np.array([[0, 0], [1, 0], [1, 1]], dtype=float)
    i, t, signed, dist = project_segments([.5, .2], route, [0, 1])
    assert i == 0 and np.isclose(t, .5) and np.isclose(signed, .2) and np.isclose(dist, .2)
    assert latest([{"x": 1}], np.array([10]), 20, 5) is None
    assert reference_peaks([[.5, .2]], route, [0, 1], np.array([0, -1])) == {0: .2}
    assert segments([dict(phase="row", action="drive"), dict(phase="row", action="drive"),
                     dict(phase="headland", action="rotate")], route).tolist() == [0, -1]


def test_analyze_separates_errors_and_exposes_partial_coverage(tmp_path):
    run = make_run(tmp_path / "run", "EXEC_TIMEOUT")
    result, _ = analyze(run)
    row = result["rows"]["0"]
    assert row["estimate_xte_m"]["rmse"] == pytest.approx(.12)
    assert row["truth_xte_m"]["rmse"] == pytest.approx(.1)
    assert row["localization_m"]["rmse"] == pytest.approx(.02)
    assert row["global_plan_peak_m"]["max_abs"] == pytest.approx(.1)
    assert row["local_reference_distance_m"]["n"] == 2
    assert row["observed_edge_bin_fraction"] < 1
    assert "mission not complete" in result["issues"]
    assert result["cmd_smoothness"]["angular_accel_rms"] == pytest.approx(1)


def test_pairing_rejects_different_scenarios_and_duplicate_runs(tmp_path):
    a, b, c = [make_run(tmp_path / x) for x in "abc"]
    manifest = {"D01": dict(A=str(a), B=str(b), C=str(c))}
    assert set(compare(manifest)["D01"]) == set("ABC")
    with pytest.raises(ValueError, match="duplicate"):
        compare({"D01": dict(A=str(a), B=str(a), C=str(c))})
    meta = json.loads((b / "result.json").read_text())
    meta["seed"] = 20
    write_json(b / "result.json", meta)
    with pytest.raises(ValueError, match="incompatible"):
        compare(manifest)


def test_missing_plan_is_not_zero_error(tmp_path):
    run = make_run(tmp_path / "run")
    (run / "analysis/plan.jsonl").unlink()
    result, _ = analyze(run)
    assert result["unassigned_estimates"] == 2
    assert result["rows"]["0"]["truth_xte_m"]["rmse"] is None
    assert "incomplete agricultural edge-bin coverage" in result["issues"]


def test_pairing_rejects_byte_change_and_wrong_arm(tmp_path):
    a, b, c = [make_run(tmp_path / x) for x in "abc"]
    with pytest.raises(ValueError, match="wrong spacing"):
        compare({"D01": dict(A=str(b), B=str(a), C=str(c))})
    with (a / "navigation/waypoints.yaml").open("a") as out:
        out.write("\n")
    with pytest.raises(ValueError, match="Dispatched mission"):
        compare({"D01": dict(A=str(a), B=str(b), C=str(c))})


def test_longitudinal_approach_is_not_cross_track_error():
    args = ([[-.2, 0], [.5, .03]], np.array([[0, 0], [1, 0]]), [0], np.array([0]))
    assert reference_peaks(*args)[0] == pytest.approx(.2)
    assert reference_peaks(*args, lateral=True)[0] == pytest.approx(.03)
