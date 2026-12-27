from collections import deque
from types import SimpleNamespace as NS

import pytest

from experiments.phase3b import active_sensor as module


def fix(stamp, wall=10.0, frame="gps", latitude=42.0, status=0):
    msg = NS(header=NS(frame_id=frame), status=NS(status=status),
             latitude=latitude, longitude=-5.0)
    return stamp, wall, msg


def imu(stamp=10_000_000_000, wall=10.0, frame="imu", w=1.0):
    return stamp, wall, NS(header=NS(frame_id=frame),
                           orientation=NS(x=0.0, y=0.0, z=0.0, w=w))


def test_fresh_coherent_inputs():
    fixes = [fix(9_900_000_000), fix(10_000_000_000)]
    assert module.geographic_inputs_ready(fixes, [imu()], 10_000_000_000, 10.0)[0]


@pytest.mark.parametrize(("fixes", "inertial", "now", "wall", "reason"), [
    ([fix(1)], [imu()], 0, 10.0, "waiting_for_ros_clock"),
    ([fix(9_900_000_000, status=-1), fix(10_000_000_000)], [imu()],
     10_000_000_000, 10.0, "waiting_for_two_valid_gnss_fixes"),
    ([fix(9_900_000_000, latitude=91), fix(10_000_000_000)], [imu()],
     10_000_000_000, 10.0, "waiting_for_two_valid_gnss_fixes"),
    ([fix(10_000_000_000), fix(10_000_000_000)], [imu()],
     10_000_000_000, 10.0, "waiting_for_coherent_gnss_samples"),
    ([fix(9_900_000_000), fix(10_000_000_000, frame="")], [imu()],
     10_000_000_000, 10.0, "gnss_frame_id_missing"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu(frame="")],
     10_000_000_000, 10.0, "imu_frame_id_missing"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu()],
     11_000_000_000, 10.0, "gnss_stamp_not_recent"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu()],
     10_000_000_000, 12.0, "gnss_receive_not_recent"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu(w=0.0)],
     10_000_000_000, 10.0, "invalid_imu_orientation"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu(w=float("nan"))],
     10_000_000_000, 10.0, "invalid_imu_orientation"),
    ([fix(9_900_000_000), fix(10_000_000_000)], [imu(stamp=9_700_000_000)],
     10_000_000_000, 10.0, "gnss_imu_timestamp_skew"),
])
def test_rejects_unusable_inputs(fixes, inertial, now, wall, reason):
    assert module.geographic_inputs_ready(fixes, inertial, now, wall) == (False, reason)


def fake_sensor(monkeypatch, delay, tf_available=True):
    clock = [0.0]
    sensor = NS(_gnss=deque(), _imu=deque(), _topics={"gnss": "gps", "imu": "imu"},
                _gnss_origin_ll=None, geographic_anchor=None)
    sensor.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    sensor._nearest_before = module.Sensor._nearest_before

    def mount(frame):
        if not tf_available:
            raise ValueError("missing transform")

    def pose(stamp, msg):
        sensor._gnss_origin_ll = (42.0, -5.0)
        return (0.0, 0.0, 0.3)

    def spin(node, timeout_sec):
        clock[0] += 0.05
        if clock[0] >= delay:
            sensor._gnss = deque([fix(9_900_000_000, clock[0]), fix(10_000_000_000, clock[0])])
            sensor._imu = deque([imu(wall=clock[0])])

    sensor._ensure_imu_mount = mount
    sensor._gnss_imu_global_pose = pose
    monkeypatch.setattr(module, "time", NS(monotonic=lambda: clock[0]))
    monkeypatch.setattr(module.rclpy, "spin_once", spin)
    return sensor, clock


@pytest.mark.parametrize("delay", [0.0, 0.3, 3.0])
def test_cold_start_waits_for_geographic_anchor(monkeypatch, delay):
    sensor, clock = fake_sensor(monkeypatch, delay)
    reports = []
    assert module.Sensor.wait_for_geographic_anchor(
        sensor, timeout_s=5.0, on_wait=lambda reason, remaining: reports.append((reason, remaining))
    )
    assert clock[0] >= delay
    assert sensor._pose_mode == "gnss_imu"
    assert sensor.geographic_anchor["frame"] == "ENU"
    assert sensor.geographic_anchor["origin_wgs84"] == pytest.approx([42.0, -5.0])
    if delay >= 0.3:
        assert reports[0][0] == "waiting_for_two_valid_gnss_fixes"


def test_missing_transform_times_out_without_anchor(monkeypatch):
    sensor, _ = fake_sensor(monkeypatch, 0.0, tf_available=False)
    reports = []
    assert not module.Sensor.wait_for_geographic_anchor(
        sensor, timeout_s=1.0, on_wait=lambda reason, remaining: reports.append(reason)
    )
    assert sensor.geographic_anchor is None
    assert any("missing transform" in reason for reason in reports)


def test_cancel_wait_does_not_lock_anchor(monkeypatch):
    sensor, clock = fake_sensor(monkeypatch, 3.0)
    assert not module.Sensor.wait_for_geographic_anchor(
        sensor, timeout_s=5.0, is_cancelled=lambda: clock[0] >= 0.2
    )
    assert sensor.geographic_anchor is None
