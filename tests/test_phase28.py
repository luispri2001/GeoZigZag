"""Regression checks for the experimental localizer."""

import numpy as np
import pytest

pytest.importorskip("rclpy")
from experiments.phase28.localize import PlanarEKF, Sample, at


def test_causal_pose_selection():
    poses = [
        Sample(10_000_000, 20_000_000, (0, 0), 0),
        Sample(20_000_000, 50_000_000, (1, 0), 0),
    ]
    stamps = [s.stamp for s in poses]
    assert at(poses, stamps, 30_000_000, 30_000_000) == poses[0]
    assert at(poses, stamps, 15_000_000, 60_000_000) == poses[0]
    assert at(poses, stamps, 30_000_000, 60_000_000) == poses[1]
    assert at(poses, stamps, 200_000_000, 300_000_000) is None


def test_yaw_innovation_wraps_and_covariance_stays_psd():
    ekf = PlanarEKF(0, 0, np.pi - 0.01)
    ekf.observe(2, -np.pi + 0.01, 0.001)
    assert abs(abs(ekf.x[2]) - np.pi) < 0.02
    for _ in range(50):
        ekf.observe(3, 0.5, 0.01)
        ekf.observe(4, 0.25, 0.0025)
        ekf.predict(0.01)
    assert np.allclose(ekf.p, ekf.p.T) and min(np.linalg.eigvalsh(ekf.p)) > 0.0
    assert ekf.x[0] < -0.2
