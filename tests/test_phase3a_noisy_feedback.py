import math

import numpy as np
import pytest
from pyproj import Geod

from experiments.phase3a.noisy_feedback import estimate_causal


def _fix_at_east(stamp_ns, east_m, north_m=0.0):
    geod = Geod(ellps="WGS84")
    distance = math.hypot(east_m, north_m)
    azimuth = math.degrees(math.atan2(east_m, north_m))
    lon, lat, _ = geod.fwd(-5.57, 42.6, azimuth, distance)
    return stamp_ns, lat, lon


def _run(fix_easts, *, speeds=None, max_age=250_000_000):
    stamps = [i * 100_000_000 for i in range(len(fix_easts))]
    fixes = [_fix_at_east(t, x) for t, x in zip(stamps, fix_easts)]
    imus = [(t, np.eye(3)) for t in range(0, stamps[-1] + 100_000_000, 10_000_000)]
    speeds = speeds or [0.0] * (len(stamps) + 1)
    odoms = [(i * 100_000_000, float(v), 0.0) for i, v in enumerate(speeds)]
    return estimate_causal(
        {"lat_lon": [42.6, -5.57], "offset": [0.0, 0.0], "yaw": 0.0},
        fixes, imus, odoms, np.eye(3), np.zeros(3), max_fix_age_ns=max_age,
    )


def test_recent_fix_median_rejects_single_large_gnss_outlier():
    rows = _run([1.0, 1.001, 1.002, 1.003, 1.20])
    assert rows[-1]["x"] == pytest.approx(1.002, abs=0.001)
    assert rows[-1]["fixes_used"] == 5


def test_wheel_propagation_is_causal_and_bounded():
    rows = _run([0.0], speeds=[1.0, 1.0])
    assert rows[-1]["x"] == pytest.approx(0.1, abs=1e-5)
    assert rows[-1]["y"] == pytest.approx(0.0, abs=1e-8)


def test_fails_closed_when_latest_gnss_fix_is_stale():
    fixes = [_fix_at_east(0, 0.0)]
    imus = [(t, np.eye(3)) for t in range(0, 700_000_000, 10_000_000)]
    odoms = [(t, 0.0, 0.0) for t in range(0, 700_000_000, 100_000_000)]
    rows = estimate_causal({"lat_lon": [42.6, -5.57], "offset": [0, 0], "yaw": 0},
                           fixes, imus, odoms, np.eye(3), np.zeros(3))
    assert rows[-1]["stamp_ns"] == 200_000_000


def test_rejects_nonmonotonic_sensor_streams():
    fixes = [_fix_at_east(0, 0.0), _fix_at_east(0, 0.1)]
    with pytest.raises(ValueError, match="strictly increasing"):
        estimate_causal({"lat_lon": [42.6, -5.57], "offset": [0, 0], "yaw": 0},
                        fixes, [(0, np.eye(3)), (10, np.eye(3))],
                        [(0, 0.0, 0.0), (10, 0.0, 0.0)], np.eye(3), np.zeros(3))
