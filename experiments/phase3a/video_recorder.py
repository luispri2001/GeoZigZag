"""Lightweight read-only ROS 2 camera video recorder for Gazebo executions.

Subscribes only to RGB image frames and encodes H.264 MP4 on the fly via ffmpeg
so execution runs remain compact on disk. Never publishes commands.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import subprocess as sp
import sys

import cv2
import numpy as np


def _decode_bgr(msg) -> np.ndarray | None:
    enc = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    step = int(msg.step)
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        row_bytes = w * 3
        if step < row_bytes or buf.size < h * step:
            return None
        arr = np.ndarray((h, w, 3), dtype=np.uint8, buffer=buf, strides=(step, 3, 1))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if enc == "rgb8" else arr.copy()
    if enc in ("rgba8", "bgra8"):
        row_bytes = w * 4
        if step < row_bytes or buf.size < h * step:
            return None
        arr = np.ndarray((h, w, 4), dtype=np.uint8, buffer=buf, strides=(step, 4, 1))
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR)
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/wildboar_sim/camera/rgb/image_rect_color")
    parser.add_argument("--out-mp4", required=True, type=Path)
    parser.add_argument("--key-dir", type=Path)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--key-interval-s", type=float, default=25.0)
    parser.add_argument("--max-keys", type=int, default=8)
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    out_mp4 = args.out_mp4.resolve()
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    key_dir = args.key_dir.resolve() if args.key_dir else None
    if key_dir:
        key_dir.mkdir(parents=True, exist_ok=True)

    stop_flag = {"stop": False}

    def _handle_stop(_signum, _frame):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _handle_stop)
    signal.signal(signal.SIGTERM, _handle_stop)

    rclpy.init(args=None)

    class VideoRecorder(Node):
        def __init__(self) -> None:
            super().__init__("phase3a_video_recorder")
            self.ff: sp.Popen | None = None
            self.dims: tuple[int, int] | None = None
            self.frame_count = 0
            self.timestamps = out_mp4.with_suffix(".timestamps_ns").open("x", buffering=1)
            self.last_stamp_ns = -1
            self.last_key_ns = -1
            self.saved_keys = 0
            self.last_frame: np.ndarray | None = None
            self.period_ns = int(round(1e9 / max(1.0, args.fps)))
            self.key_period_ns = int(round(max(1.0, args.key_interval_s) * 1e9))
            self.create_subscription(Image, args.topic, self._on_image, qos_profile_sensor_data)

        def _ensure_ffmpeg(self, w: int, h: int) -> None:
            if self.ff is not None:
                return
            cmd = [
                "ffmpeg", "-y", "-loglevel", "error",
                "-f", "rawvideo", "-vcodec", "rawvideo",
                "-s", f"{w}x{h}", "-pix_fmt", "bgr24",
                "-r", f"{args.fps:.2f}", "-i", "-",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", "26",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(out_mp4),
            ]
            self.ff = sp.Popen(cmd, stdin=sp.PIPE, stdout=sp.DEVNULL, stderr=sys.stderr)
            self.dims = (w, h)

        def _on_image(self, msg: Image) -> None:
            if stop_flag["stop"]:
                return
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if self.last_stamp_ns >= 0 and stamp_ns > 0 and stamp_ns - self.last_stamp_ns < self.period_ns:
                return
            bgr = _decode_bgr(msg)
            if bgr is None:
                return
            h, w = bgr.shape[:2]
            if self.dims is not None and (w, h) != self.dims:
                return
            # Ensure even dimensions for yuv420p
            if w % 2 or h % 2:
                bgr = bgr[: h - (h % 2), : w - (w % 2)]
                h, w = bgr.shape[:2]
            self._ensure_ffmpeg(w, h)
            assert self.ff is not None and self.ff.stdin is not None
            overlay = bgr.copy()
            if stamp_ns > 0:
                cv2.putText(
                    overlay, f"sim t={stamp_ns/1e9:6.2f}s", (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA,
                )
            try:
                self.ff.stdin.write(overlay.tobytes())
            except BrokenPipeError:
                stop_flag["stop"] = True
                return
            self.timestamps.write(f"{stamp_ns}\n")
            self.last_stamp_ns = stamp_ns
            self.frame_count += 1
            self.last_frame = overlay
            if key_dir and self.saved_keys < args.max_keys:
                if self.last_key_ns < 0 or (stamp_ns - self.last_key_ns >= self.key_period_ns):
                    out_png = key_dir / f"key_{self.saved_keys:02d}_{stamp_ns//1_000_000:07d}ms.png"
                    cv2.imwrite(str(out_png), overlay)
                    self.last_key_ns = stamp_ns
                    self.saved_keys += 1

        def close(self) -> None:
            self.timestamps.close()
            if key_dir and self.last_frame is not None:
                cv2.imwrite(str(key_dir / "key_last.png"), self.last_frame)
            if self.ff is not None:
                try:
                    if self.ff.stdin:
                        self.ff.stdin.close()
                except Exception:
                    pass
                try:
                    self.ff.wait(timeout=15)
                except sp.TimeoutExpired:
                    self.ff.kill()
                    self.ff.wait(timeout=5)
                self.ff = None

    node = VideoRecorder()
    try:
        while rclpy.ok() and not stop_flag["stop"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        print(f"video_recorder frames={node.frame_count} out={out_mp4}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
