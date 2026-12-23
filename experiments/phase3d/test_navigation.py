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
