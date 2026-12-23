"""Offline regression checks. Never create ROS nodes."""

from types import SimpleNamespace as NS
import pytest
import numpy as np
from experiments.phase3d.audit import clearance
from geozigzag.geometry import xy_to_ll
from geozigzag import nav2_gps_executor as nav


def test_sweep_between_samples_includes_stem_radius():
    assert clearance(
        np.array([[-1.0, 0.0], [1.0, 0.0]]), np.array([[0.0, 0.31]]), np.array([0.02])
    )[0] == pytest.approx(-0.01)


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0), (1, 0.1), (2, 0)],
        [(0, 0), (0.01, 0), (0.01, 1)],
        [(0, 0), (1, 0), (0.99, 0), (2, 0)],
    ],
)
def test_keep_shallow_bends_and_short_corners(points):
    raw = []
    for x, y in points:
        lat, lon = xy_to_ll(x, y, 42.6, -5.57)
        raw.append(dict(latitude=lat, longitude=lon, yaw=0))
    assert [g["source_indices"] for g in nav.prepare_nav2_gps_goals(raw)] == [
        [i] for i in range(len(points))
    ]


def test_freshness_requires_both_clocks_and_valid_position():
    from geozigzag.motion_health import fresh, valid_fix

    assert fresh((10**9, 1.0), 1100000000, 1.2)
    for stamp, now, wall in [
        (0, 0, 1),
        (10**9, 3 * 10**9, 1),
        (10**9, 10**9, 4),
        (3 * 10**9, 10**9, 1),
    ]:
        assert not fresh((stamp, 1.0), now, wall)
    for status, lat in [(-1, 42.0), (0, 91.0), (0, float("nan"))]:
        assert not valid_fix(NS(status=NS(status=status), latitude=lat, longitude=0.0))


def test_rejection_and_partial_success():
    with pytest.raises(RuntimeError, match="rejected"):
        nav._dispatch(NS(followWaypoints=lambda poses: False), [1])
    fake = NS(result_future=NS(result=lambda: NS(result=NS(missed_waypoints=[3]))))
    with pytest.raises(RuntimeError, match="missed.*3"):
        nav._check_waypoint_result(fake)


def test_cancel_requires_terminal_state():
    fake = NS(
        cancelTask=lambda: None,
        isTaskComplete=lambda: False,
        getResult=lambda: "CANCELED",
    )
    assert not nav._cancel_confirmed(fake, "CANCELED", timeout_s=0)
    fake.isTaskComplete = lambda: True
    assert nav._cancel_confirmed(fake, "CANCELED")


def test_phase3c_evaluator_sweep_matches_independent_reference():
    from experiments.phase3c.eval_phase3c import _stem_clearance
    path = np.array([[-1., 0.], [1., 0.], [1., 0.]])
    centers = np.array([[0., .31], [1., .32]])
    radii = np.array([.02, .04])
    assert _stem_clearance(path, centers, radii) == pytest.approx(clearance(path, centers, radii)[0])
    assert _stem_clearance(path[:1], centers, radii) == pytest.approx(np.hypot(1, .31) - .32)


def test_preview_preserves_individual_row_spans_and_flu_axes():
    from experiments.phase3b.active import _project_rows_wgs84
    from experiments.phase3d.audit import project
    origin = [42.6, -5.57]
    anchor = dict(origin_wgs84=origin, origin_yaw_enu_rad=np.pi/2)
    fit = dict(angle_rad=0, offsets_m=[-1., 1.], spans_m=[[0., 4.], [1., 5.]])
    points = _project_rows_wgs84(fit, anchor)
    assert np.allclose(project(origin, np.reshape(points, (-1, 2))),
                       [[1, 0], [1, 4], [-1, 1], [-1, 5]], atol=1e-5)
