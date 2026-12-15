"""Normalize JPEG RGB transport at the reader boundary only."""


def select_rgb(types, configured):
    compressed = configured + "/compressed"
    if (
        configured not in types
        and types.get(compressed) == "sensor_msgs/msg/CompressedImage"
    ):
        return compressed
    alias = "/wildboar_sim/zed_node/image_raw/compressed"
    if (
        configured == "/wildboar_sim/camera/rgb/image_rect_color"
        and configured not in types
        and types.get(alias) == "sensor_msgs/msg/CompressedImage"
    ):
        return alias
    return configured


def raw_rgb(message):
    from sensor_msgs.msg import CompressedImage, Image

    if not isinstance(message, CompressedImage):
        return message
    import cv2
    import numpy as np

    fmt = message.format.lower().split(";")[-1].strip().split()
    if fmt and fmt[0] not in ("jpeg", "jpg"):
        raise ValueError("Expected JPEG RGB transport")
    if (
        bytes(message.data[:2]) != b"\xff\xd8"
        or bytes(message.data[-2:]) != b"\xff\xd9"
    ):
        raise ValueError("Invalid or truncated JPEG")
    pixels = cv2.imdecode(
        np.frombuffer(message.data, np.uint8),
        cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION,
    )
    if pixels is None:
        raise ValueError("Unreadable JPEG")
    h, w = pixels.shape[:2]
    return Image(
        header=message.header,
        height=h,
        width=w,
        encoding="bgr8",
        step=3 * w,
        data=pixels.tobytes(),
    )
