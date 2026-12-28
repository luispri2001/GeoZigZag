import math

import pytest

from geozigzag.geometry import xy_to_ll
from geozigzag.nav2_gps_executor import verify_map_alignment


def mission(angle=0, scale=1):
    output = []
    for x, y in [(0, 0), (3, 0), (4, 1), (0, 1)]:
        lat, lon = xy_to_ll(x, y, 42.6, -5.57)
        output.append(dict(latitude=lat, longitude=lon,
                           map_x=7 + scale*(x*math.cos(angle)-y*math.sin(angle)),
                           map_y=-3 + scale*(y*math.cos(angle)+x*math.sin(angle))))
    return output


def test_translation_is_allowed():
    assert verify_map_alignment(mission()) < .00001


@pytest.mark.parametrize("goals", [mission(.675), mission(1.448), mission(scale=1.02), mission()[:1]])
def test_wrong_map_rejected(goals):
    with pytest.raises(ValueError, match="ENU"):
        verify_map_alignment(goals)


def test_one_corrupt_target_rejects_mission():
    goals = mission()
    goals[2]["map_x"] += .04
    with pytest.raises(ValueError, match="ENU"):
        verify_map_alignment(goals)
