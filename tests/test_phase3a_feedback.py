import math
import pytest
from experiments.phase3a.feedback import measured_xy, check_isolation


def test_sensor_registration():
    origin = dict(lat_lon=[42.6,-5.57], offset=[0,1], yaw=math.pi/2)
    assert measured_xy(origin, 42.6,-5.57) == pytest.approx([-1.,0.],abs=1e-8)


def test_refuse_non_simulation():
    with pytest.raises(RuntimeError):
        check_isolation({"ROS_DOMAIN_ID":"221"})
