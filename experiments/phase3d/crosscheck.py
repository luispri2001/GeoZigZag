"""Cross-check frame counts, timestamp proximity and aisle tracking offline."""

import argparse
import json
from pathlib import Path
import subprocess
import numpy as np


def crosscheck(root, case):
    scene = root / "scenes" / ("base_" + case)
    run = root / "e2e" / case
    cfg = json.loads((scene / "scene.json").read_text())
    decision = json.loads(
        next(run.glob("studio_sessions/*/recon/decision.json")).read_text()
    )
    frames = np.loadtxt(run / "pov.timestamps_ns", dtype=np.int64)
    assert np.all(np.diff(frames) > 0)
    counts = {}
    for stream in ("pov", "topdown", "combined"):
        counts[stream] = int(
            subprocess.check_output(
                [
                    "ffprobe",
                    "-v",
                    "error",
                    "-select_streams",
                    "v:0",
                    "-count_packets",
                    "-show_entries",
                    "stream=nb_read_packets",
                    "-of",
                    "csv=p=0",
                    str(run / (stream + ".mp4")),
                ]
            )
        )
    assert set(counts.values()) == {len(frames)}
    with (run / "world/poses.csv").open() as fp:
        next(fp)
        poses = np.loadtxt(
            (line for line in fp if line.endswith("\n") and line.count(",") == 14),
            delimiter=",",
            usecols=(0, 1, 2),
        )
    t = poses[:, 0].astype(np.int64)
    assert np.all(np.diff(t) > 0)
    idx = np.searchsorted(t, frames)
    error = np.minimum(
        abs(t[idx.clip(max=len(t) - 1)] - frames),
        abs(t[(idx - 1).clip(min=0)] - frames),
    )
    x, y = poses[t >= (decision["history"][-1]["stamp_s"] + 1) * 1e9, 1:3].T
    a = np.deg2rad(cfg["heading_deg"])
    s = x * np.cos(a) + y * np.sin(a)
    q = y * np.cos(a) - x * np.sin(a)
    offsets = sorted(cfg["offsets_m"])
    rms = []
    for lo, hi in zip(offsets, offsets[1:]):
        residual = (
            q[(abs(s) <= cfg["length_m"] / 2) & (q >= lo) & (q <= hi)] - (lo + hi) / 2
        )
        rms.append(float(np.sqrt(np.mean(residual**2))))
    return dict(
        case=case,
        packets=counts,
        max_time_delta_ms=float(error.max() / 1e6),
        aisle_rmse_m=rms,
        mean_rmse_m=float(np.mean(rms)),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    root = parser.parse_args().archive
    if not __debug__:
        parser.error("Replay requires enabled assertions")
    for line in Path(__file__).with_name("evidence.jsonl").read_text().splitlines():
        print(json.dumps(crosscheck(root, json.loads(line)["case"]), allow_nan=False))
