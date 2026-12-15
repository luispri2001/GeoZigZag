"""Create a native JPEG Q90 test bag from simulation only."""

import sys
from pathlib import Path
import cv2
import rosbag2_py as bag
from sensor_msgs.msg import CompressedImage, Image
from rclpy.serialization import deserialize_message, serialize_message
from experiments.phase23_minimum_acquisition.run import recon

from .session import SIM


def convert(source, dest):
    reader = recon.make_reader(source)
    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(uri=str(dest), storage_id="sqlite3"),
        bag.ConverterOptions("cdr", "cdr"),
    )
    for topic in reader.get_all_topics_and_types():
        if topic.name == SIM["rgb"]:
            topic.name += "/compressed"
            topic.type = "sensor_msgs/msg/CompressedImage"
        writer.create_topic(topic)
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name == SIM["rgb"]:
            msg = deserialize_message(data, Image)
            rgb = recon.decode_rgb(msg)
            ok, data = cv2.imencode(
                ".jpg", rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]
            )
            if not ok:
                raise ValueError("JPEG encoding failed")
            data = serialize_message(
                CompressedImage(
                    header=msg.header,
                    format="rgb8; jpeg compressed bgr8",
                    data=data.tobytes(),
                )
            )
            name += "/compressed"
        writer.write(name, data, stamp)


if __name__ == "__main__":
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
