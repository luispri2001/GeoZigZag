"""Neon interface contracts."""

import pytest

from experiments.phase29.guidance import guidance


def test_common_span_failure_has_actionable_evidence():
    fit = dict(
        valid_pairs=14,
        geometry=dict(
            status="ABSTAINED_INSUFFICIENT_COMMON_SUPPORT",
            diagnostics=dict(
                common_span_m=0.5,
                longest_contiguous_observed_span_m=0.49,
                min_contiguous_common_span_m=0.8,
                walls=[
                    dict(wall_index=0, s_interval_m=[0.0, 1.0], unique_frame_count=3),
                    dict(wall_index=1, s_interval_m=[0.5, 2.0], unique_frame_count=4),
                ],
            ),
        ),
    )
    out = guidance(fit, {"reconstruction": {"minimum_common_span_m": 0.8}})
    assert (
        out["status"] == "MORE_LONGITUDINAL_EVIDENCE"
        and out["observation"]["view"] == "along_row"
    )
    assert out["evidence"]["limiting_walls"] == {
        "latest_start": [1],
        "earliest_end": [0],
    }
    assert out["evidence"]["common_span_deficit_m"] == pytest.approx(0.3)
    assert out["shadow"] is True and out["mission_approved"] is False
    assert "waypoints" not in out


def test_geometry_ready_requires_constraint_review():
    out = guidance(
        dict(geometry=dict(status="GEOMETRY_READY", geometry_model={"wall_count": 4})),
        {},
    )
    assert out["status"] == "REVIEW_MISSION_CONSTRAINTS"
    assert out["observation"]["view"] is None and not out["mission_approved"]


def test_unsupported_and_missing_inputs():
    assert (
        guidance(dict(valid_pairs=0, geometry={"status": "NO_MATCHED_FRAMES"}), {})[
            "status"
        ]
        == "CHECK_SENSOR_INPUTS"
    )
    assert (
        guidance(dict(status="OTHER_GATE"), {})["status"] == "REVIEW_GEOMETRIC_EVIDENCE"
    )
    with pytest.raises(ValueError):
        guidance({}, {})
