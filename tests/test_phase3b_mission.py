import json
import math
from pathlib import Path

import pytest

from experiments.phase3b.field import Field
from experiments.phase3b.mission import build_aisles, plan_variable_pitch_mission


def test_real_measured_representative_config_valid_and_provenance_explicit():
    cfg_dir = Path("experiments/phase3b/configs")
    spec_data = json.loads((cfg_dir / "real_measured_rep.json").read_text())
    prov = json.loads((cfg_dir / "real_measured_rep_provenance.json").read_text())
    spec = Field(**spec_data)
    assert spec.rows == 4
    assert spec.length_m == pytest.approx(7.0)
    assert list(spec.pitches_m) == pytest.approx([1.0, 1.02, 1.47])
    assert "measured_parameters" in prov
    assert "estimated_or_synthetic_parameters" in prov
    assert "NOT an exact digital twin" in prov["disclaimer"]


def test_variable_pitch_aisles_and_mission_for_real_measured_geometry():
    fit_result = {
        "reliable": True,
        "angle_rad": math.radians(5.0),
        "offsets_m": [-1.745, -0.745, 0.275, 1.745],
        "spans_m": [[1.8, 8.8]] * 4,
        "bilateral": [True, True, True, True],
    }
    aisles = build_aisles(fit_result)
    assert len(aisles) == 3
    assert [a["width_m"] for a in aisles] == pytest.approx([1.00, 1.02, 1.47], abs=1e-6)
    assert [a["center_q_m"] for a in aisles] == pytest.approx([-1.245, -0.235, 1.010], abs=1e-6)
    assert all(a["navigable"] for a in aisles)
    assert aisles[2]["wall_clearance_m"] == pytest.approx(0.435, abs=1e-6)

    plan = plan_variable_pitch_mission(
        fit_result,
        live_pose_in_survey=(0.1, -1.8, math.radians(-85.0)),
    )
    assert plan["status"] == "PLANNED"
    assert plan["ground_truth_used"] is False
    assert plan["navigable_aisle_count"] == 3
    assert plan["ordered_aisle_indices"] == [0, 1, 2]
    assert plan["headland_rotation_certification"]["certified"] is True
    assert plan["headland_rotation_certification"]["ground_truth_used"] is False
    assert plan["headland_rotation_certification"]["all_rotates_certified"] is True
    assert plan["headland_rotation_certification"]["bound_m"] == pytest.approx(0.060)
    # Every drive step is <= 0.50 m + numerical tolerance.
    wps = plan["waypoints_live"]
    for a, b in zip(wps, wps[1:]):
        if b["action"] == "drive":
            assert math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]) <= 0.501


def test_narrow_unnavigable_aisle_is_skipped_and_unreliable_abstains():
    # Aisle 0 is 0.68 m (clearance 0.04 m < 0.06 m -> skipped); aisle 1 is 1.25 m -> navigable.
    fit_result = {
        "reliable": True,
        "angle_rad": 0.0,
        "offsets_m": [-0.96, -0.28, 0.97],
        "spans_m": [[1.5, 6.5]] * 3,
    }
    plan = plan_variable_pitch_mission(fit_result)
    assert plan["status"] == "PLANNED"
    assert plan["navigable_aisle_count"] == 1
    assert plan["ordered_aisle_indices"] == [1]

    abstained = plan_variable_pitch_mission(dict(fit_result, reliable=False, reason="low support"))
    assert abstained["status"] == "ABSTAINED"
    assert abstained["waypoints_live"] == []


def test_outer_headland_approach_avoids_180_deg_in_place_reversal():
    fit_result = {
        "reliable": True,
        "angle_rad": 0.0,
        "offsets_m": [-1.745, -0.745, 0.275, 1.745],
        "spans_m": [[1.5, 8.5]] * 4,
    }
    # Robot ended at s=-0.3 m (1.8 m clear before crop start=1.5), while s_near=-0.95 (headland=2.45).
    plan = plan_variable_pitch_mission(
        fit_result,
        live_pose_in_survey=(-0.3, 0.8, 0.0),
        headland_m=2.45,
    )
    assert plan["status"] == "PLANNED"
    prev_yaw = 0.0
    for w in plan["waypoints_live"]:
        if w["action"] == "rotate":
            turn = abs(math.remainder(w["yaw_rad"] - prev_yaw, math.tau))
            assert turn <= math.radians(110.0), f"Excessive turn {math.degrees(turn):.1f} deg at WP{w['sequence']}"
        prev_yaw = w["yaw_rad"]
