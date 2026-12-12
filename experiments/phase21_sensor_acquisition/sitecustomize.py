"""Decode experimental Image envelopes only in explicitly opted-in replay processes."""
import os

if os.environ.get("GEOZIGZAG_EXPERIMENT_CODEC") == "1":
    import rclpy.serialization
    from evaluate import decode_image

    original_deserialize = rclpy.serialization.deserialize_message

    def deserialize(raw, cls):
        msg = original_deserialize(raw, cls)
        if cls.__name__ == "Image" and msg.encoding.startswith("gz_exp_"):
            decode_image(msg)
        return msg

    rclpy.serialization.deserialize_message = deserialize
