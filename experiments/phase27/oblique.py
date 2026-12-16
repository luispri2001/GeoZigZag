"""Descriptive sensitivity to admitting the stationary initial survey prefix."""

import json
import math
from pathlib import Path
import sys

from experiments.phase23_minimum_acquisition.run import evaluate_window


def compare(case):
    sources = {}
    for label in ("tf", "oracle"):
        with (case / (label + ".jsonl")).open() as stream:
            sources[label] = [json.loads(line) for line in stream]
    oracle = sources["oracle"]
    if not oracle:
        return {"status": "NO_COMMON_FRAMES"}
    start = list(oracle[0]["pose"].values())
    cutoff = next(
        (
            i
            for i, f in enumerate(oracle)
            if math.dist(start, list(f["pose"].values())) >= 0.10
        ),
        None,
    )
    if cutoff is None or cutoff == 0:
        return {"status": "NO_IDENTIFIABLE_PREFIX"}
    outputs = {}
    for label, frames in sources.items():
        subset = frames[cutoff:]
        distance = sum(
            math.dist(list(a["pose"].values()), list(b["pose"].values()))
            for a, b in zip(subset, subset[1:])
        )
        w = evaluate_window(subset, dict(n_images=len(subset), distance_m=distance))
        model = w["geometry"].get("geometry_model") or {}
        full = (
            json.loads((case / (label + ".fit.json")).read_text())["geometry"].get(
                "geometry_model"
            )
            or {}
        )
        keys = (
            "row_direction_deg",
            "row_spacing_m",
            "wall_count",
            "row_anchor_xy_odom_m",
        )
        outputs[label] = dict(
            dropped_pairs=cutoff,
            preserved_pairs=len(subset),
            full={k: full.get(k) for k in keys},
            moving={k: model.get(k) for k in keys},
            status=w["geometry"]["status"],
        )
    return outputs


if __name__ == "__main__":
    print(json.dumps({Path(p).name: compare(Path(p)) for p in sys.argv[1:]}, indent=2))
