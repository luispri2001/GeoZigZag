"""Cross-layer invariants and fail-closed synthetic decisions."""
import ast
from dataclasses import replace
import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np
import pytest

from experiments.phase3b.active_safety import check
from experiments.phase4b1.test_longitudinal import fold, evidence
from experiments.phase4b1.test_risk import example
from experiments.phase4b1.test_audit_transverse import make_views
from experiments.phase4b1.bridge import diagnostic_plan
from geozigzag.recon_prob import belief
from geozigzag.recon_prob.decision import decide
from geozigzag.recon_prob.mission_risk import analytical_bound, evaluate_mission_risk
from geozigzag.recon_prob.obs_adapter import PoseEstimate, adapt, alignment, rotate, LOCAL, SURVEY
from geozigzag.recon_prob.policy import CandidatePose, checked_forward
from geozigzag.recon_prob.transverse import update_transverse_belief, conservative_transverse_fallback

ANCHOR = dict(datum="WGS84", frame="ENU", origin_wgs84=[42., -5.], origin_yaw_enu_rad=0.)
FIT = dict(offsets_m=[0., 1.], angle_rad=0., spans_m=[[0., 10.]]*2)


def test_blind_imports_and_arguments():
    for path in Path(belief.__file__).parent.glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.ImportFrom):
                assert not any(word in (node.module or "") for word in
                               ("gazebo", "ground_truth", "rclpy", "experiments"))
            if isinstance(node, ast.Import):
                assert all(a.name in ("numpy", "math") for a in node.names)
            if isinstance(node, ast.arg):
                assert node.arg not in ("true_length", "true_stems", "wgs84_truth")


def cloud(angle=0., frame=LOCAL, shift=0.):
    xyz = np.array([[x, y+.5, .15] for y in [0., 1.] for x in [2.01, 2.02, 3.03, 3.04]])
    pose = PoseEstimate(*rotate([0., -.5], angle), angle, 1.)
    survey = xyz.copy()
    survey[:, :2] = rotate(xyz[:, :2]+[0., -.5], angle)+shift
    return adapt(0, pose, xyz, survey, angle, [0., 1.], local_frame=frame,
                 points_frame=SURVEY, valid_depth=np.ones(len(xyz), bool))


def test_frames_and_range_not_last_return():
    with pytest.raises(ValueError):
        cloud(frame=SURVEY)
    with pytest.raises(ValueError):
        cloud(shift=.1)
    first, second = cloud(), cloud(.71)
    for a, b in zip(first.row_summaries, second.row_summaries):
        assert a.u_vis_max_m > 14 > a.last_crop_m
        assert not a.u_ground_pts
        np.testing.assert_allclose(a.u_crop_pts, b.u_crop_pts)
    assert alignment(first.pose, ANCHOR, ANCHOR["origin_wgs84"], 0.) > .01
    with pytest.raises(ValueError):
        alignment(first.pose, ANCHOR, ANCHOR["origin_wgs84"], math.pi)


def test_state_roundtrip_and_rotation():
    reports = []
    for angle in (0., .71):
        obj = belief.Belief(dict(FIT, angle_rad=angle))
        obj.append(cloud(angle))
        restored = belief.Belief.from_dict(json.loads(json.dumps(obj.to_dict(), allow_nan=False)))
        np.testing.assert_allclose(obj.transverse.cov_theta_y, restored.transverse.cov_theta_y)
        np.testing.assert_allclose(obj.ends[0].log_post, restored.ends[0].log_post)
        with pytest.raises(ValueError):
            obj.append(cloud(angle))
        reports.append(evaluate_mission_risk(restored.geometry(), example()[1]))
    assert reports[0].p_fail_joint_mc == pytest.approx(reports[1].p_fail_joint_mc, abs=1e-6)


def fixture():
    t = update_transverse_belief(make_views([-1, 1]*4, offsets=(0., 1.)), FIT)
    ends = [fold([evidence(i, j, d, 10. if d == 1 else 0.) for i in range(4)],
                 row=j, direction=d) for d in (1, -1) for j in range(2)]
    g, m = example()
    return dict(transverse=t, endpoints=ends, risk=evaluate_mission_risk(g, m), ready=True,
                edges_closed=True, outer_omission=0., alignment_m=0., terrain_ok=True)


def test_commit_modes_and_analytical():
    args = fixture()
    assert decide(**args).reason == "ABSTAIN_UNCALIBRATED"
    provisional = decide(**args, provisional=True)
    assert provisional.action == "COMMIT" and not provisional.hardware_authorized
    assert provisional.mode == "experimental_uncalibrated"
    assert analytical_bound(*example()) == args["risk"].p_fail_analytical_sum
    for changes in (dict(edges_closed=False), dict(outer_omission=None),
                    dict(alignment_m=.011), dict(terrain_ok=False), dict(ready=False),
                    dict(endpoints=args["endpoints"][:-1]),
                    dict(transverse=conservative_transverse_fallback(FIT))):
        assert decide(**{**args, **changes}, provisional=True).action == "ABSTAIN"


def test_contradiction_and_mc_noise():
    args = fixture()
    r = args["risk"]
    args["risk"] = replace(r, hazard_prob_mc={"unknown": .01875})
    assert decide(**args, provisional=True).action == "ABSTAIN"
    args["endpoints"][0].contradiction_score = 4.
    assert decide(**args, provisional=True).reason == "ABSTAIN_CONTRADICTION"


def test_budget_blocked_motion_and_return():
    args = dict(fixture(), ready=False, remaining_m=2., remaining_s=4.)
    c = CandidatePose("a", ("transverse",), 0., 1., 1., 2., 2., True, True)
    failed = checked_forward(c, np.empty((0, 3)), check)
    for candidate in (failed, replace(c, return_checked=False), replace(c, travel_cost_m=1.1),
                      replace(c, return_s=3.), replace(c, incidence_rad=math.radians(41))):
        assert decide(**args, candidates=[candidate]).reason == "ABSTAIN_NO_SAFE_ACTION"
    args["candidates"] = [replace(c, action_id=str(i)) for i in range(16)]
    start = perf_counter()
    args["risk"] = evaluate_mission_risk(*example())
    assert decide(**args).action == "CONTINUE_RECONNAISSANCE"
    assert perf_counter()-start < .060
    args["remaining_m"] = 0.
    assert decide(**args).reason == "ABSTAIN_BUDGET_EXHAUSTED"
    assert decide(**args, safe_return=True).action == "RETURN"


def test_planner_success_is_not_geometric_validity():
    fit = dict(FIT, offsets_m=[0., .68])
    mission, plan = diagnostic_plan(ANCHOR, fit, 0.)
    assert plan["waypoints"]
    g, _ = example()
    g = replace(g, row_y_m=np.array(fit["offsets_m"]))
    report = evaluate_mission_risk(g, mission)
    assert report.hazard_prob_mc["narrow_aisle"] == 1.
    assert report.conditional_geometry_mc == 1.


def test_unknown_without_positive_occlusion_evidence():
    obj = belief.Belief(FIT)
    obj.append(cloud())
    assert obj.ends[0].epistemic_state == "UNKNOWN_REGION"
    assert obj.ends[0].n_eff_ground_views == 0


def test_fifty_empty_views_leave_posterior_unchanged():
    b = fold([evidence(0, ground=False)])
    from geozigzag.recon_prob.longitudinal import update_belief
    prior = b
    for i in range(1, 51):
        b = update_belief(b, replace(evidence(i), u_crop_pts=(), u_ground_pts=()))
    np.testing.assert_array_equal(b.log_post, prior.log_post)
    assert b.log_tail == prior.log_tail


def test_head_on_returns_inform_center_without_inventing_a_side():
    xyz = np.array([[x, 0., .15] for x in [2.01, 2.02, 3.03, 3.04]])
    v = adapt(0, PoseEstimate(0., 0., 0., 0.), xyz, xyz, 0., [0., 1.],
              local_frame=LOCAL, points_frame=SURVEY, valid_depth=np.ones(4, bool))
    b = belief.Belief(FIT)
    b.append(v)
    assert b.transverse is not None
    assert b.transverse.sides_seen_per_row[0] == (0, 0)
    assert b.transverse.cov_theta_y[1, 1] < b.transverse.cov_theta_y[2, 2]


def test_verified_open_headland_and_precision_escalation():
    from geozigzag.recon_prob.mission_risk import screen_mission
    g, m = example()
    m = replace(m, bounds_uv_m=None)
    assert not screen_mission(g, m).evidence_complete
    m = replace(m, open_headland_verified=True)
    assert screen_mission(g, m).evidence_complete
    assert screen_mission(g, m).p_fail_joint_mc == 0.
    assert screen_mission(replace(g, outer_omission_prob=.02), m).n_mc == 4096


def test_closed_wide_exterior_requires_calibration_and_low_confounding():
    args = fixture()
    t = args["transverse"]
    t.diagnostics.update(calibrated=True, theta_bias_slope_correlation=.1)
    t.sides_seen_per_row[0] = (0, 3)
    assert decide(**args, provisional=True).action == "ABSTAIN"
    assert decide(**args, prospective=True).action == "COMMIT"
    t.diagnostics["theta_bias_slope_correlation"] = .9
    assert decide(**args, prospective=True).action == "ABSTAIN"
