import numpy as np
import pytest

from experiments.phase4a.uncertainty import balance, bootstrap, block_bootstrap, heldout, regression_se, row_views


def test_balance_sides_and_missing():
    assert balance([0., 0., 0., 2.], [-1, -1, -1, 1]) == 1.
    assert balance([1., 3.], [1, 1]) == 2.
    assert np.isnan(balance([], []))


def test_cluster_resampling_reproducible_and_requires_support():
    values, sides = [0., 1., 2., 3.], [-1, 1, -1, 1]
    a = bootstrap(values, sides, np.random.default_rng(42))
    b = bootstrap(values, sides, np.random.default_rng(42))
    assert a == b and a > 0
    assert bootstrap([1.], [1], np.random.default_rng(1)) is None
    assert block_bootstrap(values, sides, [0, 1, 2, 3], np.random.default_rng(1)) >= 0
    assert block_bootstrap(values, sides, [0, 1, 1, 2], np.random.default_rng(1)) is None


def test_regression_rank_and_intercept():
    assert regression_se([1., 2., 3.], [1, 1, 1]) is None
    assert regression_se([-1., 1., -1., 1.], [-1, 1, -1, 1]) == pytest.approx(0.)


def test_heldout_groups_repeated_worlds():
    rows = [dict(world=w, method="operational_heuristic", estimate_m=0.,
                 error_m=e, lower_m=0., upper_m=0., width_m=0., covered=False)
            for w, e in [("A", 99.), ("A", 100.), ("B", 2.), ("C", 3.)]]
    assert heldout(rows) == []
    result = heldout(rows, level=.5)
    assert result[0]["upper_m"] == 3.
    assert result[1]["upper_m"] == 3.
    assert result[0]["n_calibration_groups"] == 2


def test_row_association_and_angle_use_sensor_frame():
    p = np.array([[0., 1., .2], [1., 1., .2], [2., 1., .2],
                  [0., 4., .2], [1., 4., .2]])
    obs, angles = row_views(dict(angle_rad=0., offsets_m=[1., 4.]),
                            [dict(points=p, pose=[0., 0., 0.])])
    assert len(obs[0]) == 1 and not obs[1]
    assert obs[0][0][2] == -1
    assert angles[0][1] == pytest.approx(0.)

def test_seed_holdout_excludes_distinct_world_with_same_seed():
    rows = [dict(world=w, seed=s, method="operational_heuristic", estimate_m=0.,
                 error_m=e, lower_m=0., upper_m=0., width_m=0., covered=False)
            for w, s, e in [("A", 1, 100.), ("B", 1, 90.), ("C", 2, 2.), ("D", 3, 3.)]]
    result = heldout(rows, level=.5, group="seed")
    assert result[0]["upper_m"] == 3.
    assert result[1]["upper_m"] == 3.
