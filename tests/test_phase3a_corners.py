import math
import pytest
from experiments.phase3a.corners import local_boundary


def test_rotated_antenna_offset():
    # ENU y points along the robot x-axis, antenna 0.1 m ahead.
    corners = [[0, 0], [0, 4], [-2, 4], [-2, 0]]
    assert local_boundary(corners, [0, 0], math.pi / 2)[2] == pytest.approx([4, 2])


def test_insufficient_corners():
    with pytest.raises(ValueError):
        local_boundary([[0, 0], [1, 0]], [0, 0], 0)
