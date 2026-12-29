"""Small synthetic checks for offline mission sensitivity."""
import math

import numpy as np
import pytest

from experiments.phase4a.mission_sensitivity import planner_input, score
from geozigzag.geometry import xy_to_ll
from geozigzag.robot_coverage import generate_robot_coverage


@pytest.fixture
def geometry():
    return dict(geographic_anchor=dict(origin_wgs84=[42.6, -5.57]),
                row_psi_enu_rad=0., s_start_m=0., s_end_m=7.,
                row_offsets_m=[-1.1, 0., 1.2],
                aisles=[dict(aisle_index=i, enabled=True) for i in range(2)])


@pytest.fixture
def options():
    return dict(headland_m=1.15, clearance_m=.3, row_exit_margin_m=.85,
                point_spacing_m=.5, robot_kind="skid_steer", start_corner="sw")


def test_pitch_keeps_midpoint_and_changes_adjacent_gaps(geometry, options):
    a = planner_input(geometry, options)
    b = planner_input(geometry, options, "pitch_m", .1)
    assert a["row_spacing_m"] + .1 == pytest.approx(b["row_spacing_m"])
    assert geometry["row_offsets_m"] == [-1.1, 0., 1.2]
    assert len(b["lane_anchors"]) == 2


def test_invalid_factor_rejected(geometry, options):
    with pytest.raises(ValueError):
        planner_input(geometry, options, "unknown", 1.)


def test_scoring_and_planner_are_separate(geometry, options):
    plan = generate_robot_coverage(**planner_input(geometry, options))
    # Synthetic truth in the same east/north frame, centred at the origin.
    # Moving truth only changes the score, while the planner receives no truth.
    scene = dict(heading_deg=0., length_m=7., offsets_m=[-1.1, 0., 1.2],
                 boundary=[[-7., -4.], [7., -4.], [7., 4.], [-7., 4.]])
    truth = dict(plants=[dict(east_m=0., north_m=0., radius_m=.01)])
    result = score(plan, scene, truth, [42.6, -5.57])
    assert result["enabled_aisles"] == 2
    assert 0 <= result["coverage_fraction"] <= 1 + 1e-8
    assert result["min_stem_gap_m"] > 0
    moved = dict(plants=[dict(east_m=0., north_m=.55, radius_m=.01)])
    assert score(plan, scene, moved, [42.6, -5.57])["crop_intersections"] == 1


def test_geometric_rotation_does_not_change_pitch(geometry, options):
    a = planner_input(geometry, options)
    b = planner_input(geometry, options, "orientation_deg", 3.)
    assert a["row_spacing_m"] == b["row_spacing_m"]
    assert b["row_direction_deg"] == pytest.approx(a["row_direction_deg"] - 3.)
