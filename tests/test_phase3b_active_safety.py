import json

import numpy as np

from experiments.phase3b.active_safety import (
    ROBOT_FOOTPRINT_RADIUS_M,
    SWEPT_RADIUS_M,
    check,
)


def ground_grid(distance=0.4, step=0.025):
    xs = np.arange(-0.2, distance + SWEPT_RADIUS_M + 0.2, step)
    ys = np.arange(-SWEPT_RADIUS_M - 0.2, SWEPT_RADIUS_M + 0.2, step)
    xx, yy = np.meshgrid(xs, ys)
    return np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size)))


def test_dense_observed_ground_allows_short_move_and_is_json_safe():
    result = check(ground_grid(), 0.4)
    assert result["safe"] is True
    assert result["reason"] == "observed_swept_volume_clear"
    assert result["diagnostics"]["support_fraction"] == 1.0
    json.dumps(result, allow_nan=False)


def test_obstacle_in_new_swept_volume_rejects_move():
    cloud = np.vstack((ground_grid(), [0.55, 0.0, 0.25]))
    result = check(cloud, 0.4)
    assert result["safe"] is False
    assert result["reason"] == "obstacle_in_swept_volume"
    assert result["diagnostics"]["obstacle_returns"] == 1


def test_unsupported_ground_patch_rejects_move():
    cloud = ground_grid()
    patch = (cloud[:, 0] > 0.38) & (cloud[:, 0] < 0.72) & (cloud[:, 1] > -0.20) & (cloud[:, 1] < 0.20)
    result = check(cloud[~patch], 0.4)
    assert result["safe"] is False
    assert result["reason"] == "insufficient_ground_support"
    assert result["diagnostics"]["unsupported_samples"] > 0


def test_initial_footprint_is_assumed_safe_but_margin_is_checked():
    # A potential return wholly inside the current footprint is exempt.
    result = check(np.array([[0.10, 0.0, 0.3]]), 0.4)
    assert result["reason"] == "insufficient_ground_support"
    # Any obstacle just outside that assumed safe initial area is blocking.
    result = check(np.array([[ROBOT_FOOTPRINT_RADIUS_M + 0.01, 0.0, 0.3]]), 0.4)
    assert result["reason"] == "obstacle_in_swept_volume"


def test_invalid_distance_or_cloud_fails_closed():
    assert check(ground_grid(), 0)["reason"] == "invalid_distance"
    assert check(ground_grid(), float("nan"))["safe"] is False
    assert check(np.array([1.0, 2.0, 3.0]), 0.4)["reason"] == "invalid_point_cloud"
    assert check(np.full((4, 3), np.nan), 0.4)["reason"] == "no_valid_returns"


def test_obstacle_outside_swept_corridor_does_not_block():
    cloud = np.vstack((ground_grid(), [0.55, SWEPT_RADIUS_M + 0.08, 0.3]))
    result = check(cloud, 0.4)
    assert result["safe"] is True


def test_frustum_aware_ground_check_allows_real_camera_blind_zone_but_blocks_obstacles():
    # Wildboar ZED sees flat soil starting at x >= 0.50 m inside its horizontal FOV.
    xs = np.arange(0.50, 2.0, 0.03)
    ys = np.arange(-1.5, 1.5, 0.03)
    xx, yy = np.meshgrid(xs, ys)
    ground = np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size)))
    ok = check(ground, 0.65, min_observable_x_m=0.52, fov_half_tan=0.78)
    assert ok["safe"] is True
    # An obstacle outside initial 0.30 m footprint still blocks even if x < 0.52 m.
    blocked = check(
        np.vstack((ground, [0.42, 0.0, 0.25])),
        0.65,
        min_observable_x_m=0.52,
        fov_half_tan=0.78,
    )
    assert blocked["safe"] is False
    assert blocked["reason"] == "obstacle_in_swept_volume"
