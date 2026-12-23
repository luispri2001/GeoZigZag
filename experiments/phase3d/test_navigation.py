import numpy as np
import pytest
from experiments.phase3d.footprint import gaps, model


def test_offset_and_rotated_footprint(tmp_path):
    xml = b"""<robot><link name="base_link"/><link name="body"/>
    <joint type="fixed"><parent link="base_link"/><child link="body"/>
    <origin xyz=".1 0 0"/></joint><link name="dummy"/></robot>"""
    body = b'<link name="body"><collision><geometry><box size=".4 .2 .1"/></geometry></collision></link>'
    fp = model(xml.replace(b'<link name="body"/>', body), tmp_path)
    gap, idx = gaps(
        np.array([[0, 0, 0], [0, 0, np.pi / 2]]),
        np.array([[0, 0.29]]),
        np.array([0.01]),
        fp["xy"],
    )
    assert gap == pytest.approx([0.18, -0.02])
    assert list(idx) == [0, 0]


def test_record_contract():
    from experiments.phase3d.navigation import record_args, TOPICS

    args = record_args("bag")
    assert "--use-sim-time" in args and "-a" not in args
    assert {
        "/plan",
        "/received_global_plan",
        "/lookahead_collision_arc",
        "/global_odom",
        "/wildboar_sim/odom",
        "/cmd_vel_nav",
        "/wildboar_sim/cmd_vel",
        "/tf",
    } <= set(args)
    assert all("truth" not in topic and "gazebo" not in topic for topic in TOPICS)
