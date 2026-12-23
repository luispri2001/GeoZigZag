"""Unit tests for Phase 3C geographic reconstruction bridge & variable-pitch GPS mission planning."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import tempfile

import pytest
import yaml

from geozigzag.auto_recon import (
    apply_geometry_edits,
    bearing_deg_to_enu_rad,
    build_geographic_reconstruction,
    enu_xy_to_survey,
    enu_yaw_to_bearing_deg,
    plan_gps_mission_from_recon,
    row_sq_to_wgs84,
    survey_angle_to_enu_rad,
    survey_xy_to_enu,
    survey_xy_to_wgs84,
)
from geozigzag.geometry import ll_to_xy, normalize_angle


def _sample_decision(
    *,
    origin_wgs84=(42.613215, -5.560842),
    origin_yaw_deg=18.0,
    angle_deg=-4.0,
    offsets_m=(-1.545, -0.537, 0.500, 1.956),
    spans_m=((2.07, 8.91), (2.06, 8.75), (1.89, 8.80), (2.11, 8.98)),
    last_pose=(0.15, -1.85, 0.05),
) -> dict:
    oyaw = math.radians(origin_yaw_deg)
    anchor = {
        "datum": "WGS84",
        "frame": "ENU",
        "origin_wgs84": list(origin_wgs84),
        "origin_yaw_enu_rad": oyaw,
        "pose_source": "gnss_imu",
    }
    return {
        "status": "provisional_geometry",
        "longitudinal": {"status":"confirmed_observed","reason":"Synthetic terminal evidence"},
        "reason": "stable bilateral observed support and confirmed outer edges",
        "observations": 7,
        "travel_m": 6.4,
        "elapsed_wall_s": 42.1,
        "geographic_anchor": anchor,
        "final_fit": {
            "angle_rad": math.radians(angle_deg),
            "offsets_m": list(offsets_m),
            "pitches_m": [b - a for a, b in zip(offsets_m, offsets_m[1:])],
            "spans_m": [list(sp) for sp in spans_m],
            "uncertainty_m": [0.01] * len(offsets_m),
            "support": [6] * len(offsets_m),
            "bilateral": [True] * (len(offsets_m) - 1) + [False],
            "reliable": True,
        },
        "history": [
            {"view": 1, "pose": [0.0, 0.0, 0.0], "pose_wgs84": list(origin_wgs84)},
            {
                "view": 2,
                "pose": list(last_pose),
                "pose_wgs84": survey_xy_to_wgs84(last_pose[0], last_pose[1], anchor),
                "yaw_enu_rad": normalize_angle(oyaw + last_pose[2]),
            },
        ],
    }


@pytest.mark.parametrize("yaw_deg", [0.0, 22.0, 90.0, -37.0, -145.0, 179.5])
def test_survey_enu_wgs84_roundtrip_submillimeter(yaw_deg: float):
    origin = (42.613215, -5.560842)
    oyaw = math.radians(yaw_deg)
    anchor = {"origin_wgs84": list(origin), "origin_yaw_enu_rad": oyaw}
    for x_s, y_s in [(0.0, 0.0), (5.2, -1.75), (-3.1, 4.4), (12.0, 3.25)]:
        e, n = survey_xy_to_enu(x_s, y_s, oyaw)
        rx, ry = enu_xy_to_survey(e, n, oyaw)
        assert math.hypot(rx - x_s, ry - y_s) < 1e-12

        lat, lon = survey_xy_to_wgs84(x_s, y_s, anchor)
        e2, n2 = ll_to_xy(lat, lon, origin[0], origin[1])
        assert math.hypot(e2 - e, n2 - n) < 1e-4


@pytest.mark.parametrize("psi_deg", [0.0, 22.0, 45.0, 90.0, 127.0, -37.0, -90.0, -145.0])
def test_enu_yaw_and_geozigzag_bearing_conventions(psi_deg: float):
    psi = math.radians(psi_deg)
    bearing = enu_yaw_to_bearing_deg(psi)
    assert 0.0 <= bearing < 180.0
    # Verify robot_coverage along-row unit vector u = (sin(bearing), cos(bearing)) is parallel to (cos(psi), sin(psi))
    br = math.radians(bearing)
    u = (math.sin(br), math.cos(br))
    d = (math.cos(psi), math.sin(psi))
    dot = abs(u[0] * d[0] + u[1] * d[1])
    assert dot == pytest.approx(1.0, abs=1e-12)
    # Roundtrip with reference preserves sign without flipping 180 deg.
    recovered = bearing_deg_to_enu_rad(bearing, reference_psi_rad=psi)
    assert abs(normalize_angle(recovered - psi)) < 1e-12


def test_irregular_e04_geographic_reconstruction_and_gps_mission_export():
    decision = _sample_decision()
    recon_geo = build_geographic_reconstruction(decision)
    assert recon_geo["ground_truth_used"] is False
    assert recon_geo["total_rows"] == 4
    assert len(recon_geo["aisles"]) == 3
    assert recon_geo["pitches_m"] == pytest.approx([1.008, 1.037, 1.456], abs=1e-3)
    assert all(a["navigable"] and a["enabled"] for a in recon_geo["aisles"])

    with tempfile.TemporaryDirectory() as tmp:
        mission = plan_gps_mission_from_recon(
            recon_geo,
            point_spacing_m=0.5,
            headland_m=1.15,
            clearance_m=0.30,
            row_exit_margin_m=0.85,
            robot_kind="skid_steer",
            start_corner="auto",
            export_dir=tmp,
        )
        cov = mission["coverage"]
        assert cov["rows"] == 3
        assert len(cov["waypoints"]) >= 40
        assert cov["metrics"]["minimum_wall_clearance_m"] >= 0.49
        # Check exact variable inter-aisle spacings in WGS84 plan (normal direction is opposite to survey q):
        # midpoints of [-1.545, -0.537, 0.500, 1.956] -> [-1.041, -0.0185, 1.228] -> gaps [1.0225, 1.2465]
        assert sorted(cov["metrics"]["lane_spacings_m"]) == pytest.approx([1.0225, 1.2465], abs=2e-3)

        # Verify first waypoint is close to the robot's post-recon position (near headland, nearest aisle)
        wp0 = cov["waypoints"][0]
        r_lat, r_lon = recon_geo["robot_pose_wgs84"]
        dx, dy = ll_to_xy(wp0["latitude"], wp0["longitude"], r_lat, r_lon)
        assert math.hypot(dx, dy) < 2.2

        # Verify every row waypoint aligns with its reconstructed aisle centerline (< 5 mm)
        origin = recon_geo["geographic_anchor"]["origin_wgs84"]
        psi = recon_geo["row_psi_enu_rad"]
        nx, ny = -math.sin(psi), math.cos(psi)
        aisle_qs = [a["center_q_m"] for a in recon_geo["aisles"]]
        for wp in cov["waypoints"]:
            if wp["phase"] == "row":
                e, n = ll_to_xy(wp["latitude"], wp["longitude"], origin[0], origin[1])
                q = e * nx + n * ny
                assert min(abs(q - aq) for aq in aisle_qs) < 0.005

        # Verify standard GeoZigZag + Wildboar logged_waypoint_follower.py export bundle
        out_dir = Path(tmp)
        for fname in ("waypoints.yaml", "waypoints.csv", "route.geojson", "mission.waypoints"):
            assert (out_dir / fname).is_file()
            assert fname in mission["exported_files"]
        doc = yaml.safe_load((out_dir / "waypoints.yaml").read_text(encoding="utf-8"))
        assert len(doc["waypoints"]) == len(cov["waypoints"])
        for wp in doc["waypoints"]:
            assert -85.0 <= wp["latitude"] <= 85.0
            assert -180.0 <= wp["longitude"] <= 180.0
            assert math.isfinite(wp["yaw"])
            q = wp["orientation"]
            assert math.isclose(q["qx"] ** 2 + q["qy"] ** 2 + q["qz"] ** 2 + q["qw"] ** 2, 1.0, abs_tol=1e-9)
        with (out_dir / "waypoints.csv").open(encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        assert len(rows) == len(cov["waypoints"])
        gj = json.loads((out_dir / "route.geojson").read_text(encoding="utf-8"))
        assert gj["type"] == "FeatureCollection"
        wpl_lines = (out_dir / "mission.waypoints").read_text(encoding="utf-8").splitlines()
        assert wpl_lines[0] == "QGC WPL 110"


def test_unseen_5row_tilted_field_and_operator_geometry_edits():
    decision = _sample_decision(
        origin_yaw_deg=-37.0,
        angle_deg=1.5,
        offsets_m=(-2.20, -1.25, 0.07, 1.11, 2.29),  # pitches [0.95, 1.32, 1.04, 1.18] m
        spans_m=((2.0, 9.5),) * 5,
    )
    recon_geo = build_geographic_reconstruction(decision)
    assert len(recon_geo["aisles"]) == 4
    assert recon_geo["pitches_m"] == pytest.approx([0.95, 1.32, 1.04, 1.18], abs=1e-3)

    # Operator tweaks bearing, length, one pitch, and disables aisle 1
    edited = apply_geometry_edits(
        recon_geo,
        {
            "row_direction_deg": (recon_geo["row_direction_deg"] + 2.0) % 180.0,
            "row_length_m": 8.0,
            "pitches_m": [0.98, 1.30, 1.05, 1.20],
            "disabled_aisles": [1],
        },
    )
    assert edited["edited"] is True
    assert edited["row_length_m"] == pytest.approx(8.0, abs=1e-3)
    assert edited["pitches_m"] == pytest.approx([0.98, 1.30, 1.05, 1.20], abs=1e-3)
    # Original detected values stay untouched
    assert edited["detected"]["pitches_m"] == pytest.approx([0.95, 1.32, 1.04, 1.18], abs=1e-3)
    assert [a["enabled"] for a in edited["aisles"]] == [True, False, True, True]

    mission = plan_gps_mission_from_recon(recon_geo, edits={"disabled_aisles": [1]})
    assert mission["coverage"]["rows"] == 3


def test_missing_geographic_anchor_rejected():
    bad = _sample_decision()
    bad["geographic_anchor"] = None
    with pytest.raises(ValueError, match="geographic_anchor"):
        build_geographic_reconstruction(bad)
