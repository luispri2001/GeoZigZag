"""Reevaluate limited acquisition budgets with pinned experimental extraction."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import types

import cv2
import numpy as np

P23 = "8c5c7393ad87f154fb9862a8a4b38b8c7110bda6"
P23_PATH = "experiments/phase23_minimum_acquisition/run.py"
P23_SHA256 = "8ec37579bb90a580578e32611b7cbb80b66e0778456c96ed318e70fa8b20fae2"
MODES = ("raw", "jpeg90", "depth")


def frozen():
    content = subprocess.check_output(["git", "show", f"{P23}:{P23_PATH}"])
    assert hashlib.sha256(content).hexdigest() == P23_SHA256
    module = types.ModuleType("frozen_p23")
    module.__file__ = __file__
    exec(compile(content, f"{P23}:{P23_PATH}", "exec"), module.__dict__)
    return module


def combine(bag, output, mode):
    p23 = frozen()
    assert bag.name in p23.BAGS
    cv2.setNumThreads(1)
    original_decode = p23.recon.decode_rgb
    codec_bytes = []
    if mode == "jpeg90":
        def jpeg_decode(msg):
            rgb = original_decode(msg)
            ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                    [cv2.IMWRITE_JPEG_QUALITY, 90])
            assert ok
            codec_bytes.append((p23.stamp(msg), int(len(jpeg)), int(len(msg.data))))
            return cv2.cvtColor(cv2.imdecode(jpeg, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
        p23.recon.decode_rgb = jpeg_decode
    elif mode == "depth":
        # No access to RGB image data or their stamps. The depth header
        # supplies the frame anchor; RGB intrinsics remain a calibration gate.
        p23.TOPICS["rgb"] = p23.TOPICS["depth"]
        p23.recon.decode_rgb = lambda msg: np.zeros((msg.height,msg.width,3), np.uint8)
    try:
        p23.extract(bag, output)
        p23.windows(output)
    finally:
        p23.recon.decode_rgb = original_decode

    if codec_bytes:
        # Prefix-equivalence checks also encode samples; count one per exposure.
        codec_bytes = list({row[0]:row for row in codec_bytes}.values())
    p23.dump(output/"codec.json", {
        "mode":mode, "encoded_payloads":codec_bytes, "wheel_topic_consumed":False,
        "gnss_consumed":False, "pose_source":"recorded_primary_tf",
    })
    path = output/"windows.json"
    windows = json.loads(path.read_text())
    selected = [row for row in windows if row["kind"]=="complete"
                or (row["kind"]=="images" and row["budget"] in (5,100))
                or (row["kind"]=="distance" and row["budget"] in (.5,3))]
    p23.dump(output/"selected.json",selected)


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("bag",type=Path)
    cmd.add_argument("output",type=Path)
    cmd.add_argument("mode",choices=MODES)
    args=cmd.parse_args()
    combine(args.bag.resolve(),args.output.resolve(),args.mode)
