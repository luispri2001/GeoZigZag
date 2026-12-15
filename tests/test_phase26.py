"""Offline research regressions. Requires the ROS survey environment."""

import pytest

pytest.importorskip("rclpy")
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage, Image
from rclpy.serialization import serialize_message, deserialize_message
from geozigzag.survey_images import raw_rgb, select_rgb
from experiments.phase26.session import discover, SIM, TYPES
from experiments.phase26.compare import decision


def test_native_transport():
    ok, encoded = cv2.imencode(
        ".jpg",
        np.full((12, 20, 3), (10, 40, 180), np.uint8),
        [cv2.IMWRITE_JPEG_QUALITY, 90],
    )
    assert ok
    msg = CompressedImage(format="rgb8; jpeg compressed bgr8", data=encoded.tobytes())
    msg.header.frame_id = "optical"
    msg.header.stamp.nanosec = 987123456
    image = raw_rgb(deserialize_message(serialize_message(msg), CompressedImage))
    assert image.header == msg.header and (image.width, image.height, image.step) == (
        20,
        12,
        60,
    )
    assert image.encoding == "bgr8" and abs(image.data[2] - 180) < 4
    assert raw_rgb(image) is image
    msg.data = msg.data[:-4]
    with pytest.raises(ValueError):
        raw_rgb(msg)


def test_discovery():
    types = {SIM[k]: v for k, v in TYPES.items()}
    assert discover(types)[2] == []
    types[SIM["rgb"] + "/compressed"] = "sensor_msgs/msg/CompressedImage"
    assert select_rgb(types, SIM["rgb"]) == SIM["rgb"]
    del types[SIM["rgb"]]
    assert discover(types)[1]["rgb"].endswith("/compressed")
    del types["/tf_static"]
    assert discover(types)[2]


def test_shadow():
    model = dict(
        row_direction_deg=90,
        row_spacing_m=1,
        row_anchor_xy_odom_m=[0, 0],
        walls=[dict(unique_frame_count=2)] * 3,
        wall_count=3,
        spacings_m=[1, 1],
        spacing_corroborated_multi_gap=True,
    )
    w = dict(
        valid_pairs=8, geometry=dict(status="GEOMETRY_READY", geometry_model=model)
    )
    a = dict(w, span=1, center=[0, 0], cells=["a"], frames_first_ns=1, frames_last_ns=8)
    b = dict(a, center=[2, 0], cells=["b"], frames_first_ns=9, frames_last_ns=16)

    def check(block, constraints=None):
        return decision([w] * 3, [a, block], (8, 12), constraints or {})

    assert decision([], [], (8, 12), {})["status"] == "SENSORS"
    assert check(dict(b, cells=["a"]))["status"] == "VIEWPOINT"
    assert check(dict(b, frames_first_ns=8))["status"] == "VIEWPOINT"
    assert check(b)["status"] == "CONSTRAINTS"
    assert (
        check(
            dict(
                b,
                geometry=dict(
                    w["geometry"], geometry_model=dict(model, row_direction_deg=99)
                ),
            )
        )["status"]
        == "GEOMETRY"
    )
    result = check(b, dict(boundary=True, ends=True, headlands=True))
    assert (
        result["status"] == "SUFFICIENT_EXPERIMENTAL" and not result["mission_approved"]
    )
