"""Shadow decisions use only current and earlier evidence. No ROS publishers."""

import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from experiments.adaptive_acquisition_poc import evaluate as poc
from experiments.phase23_minimum_acquisition.run import evaluate_window, digest


def positions(frames):
    return [
        (f["pose"]["x_m"], f["pose"]["y_m"])
        for f in frames
        if f["pose"] and f["records"]
    ]


def decision(prefixes, blocks, size, constraints):
    missing = [k for k in ("boundary", "ends", "headlands") if not constraints.get(k)]
    state = dict(missing=missing, shadow=True, mission_approved=False)

    def finish(code, reason):
        return dict(state, status=code, reason=reason)

    if not prefixes or not prefixes[-1].get("valid_pairs"):
        return finish(
            "SENSORS", "Check time-aligned pose, camera calibration and depth."
        )
    recent = prefixes[-3:]
    if len(recent) < 3 or not all(poc.eligible(w)[0] for w in recent):
        return finish(
            "PATTERN", "Observe three walls and two gaps across successive views."
        )
    if len(blocks) < 2:
        return finish("VIEWPOINT", "Collect another spatially distinct block.")
    a, b = blocks[-2:]
    if not all(poc.eligible(w)[0] for w in (a, b)):
        return finish("PATTERN", "Confirm multiple gaps in each separate block.")
    if (
        a["frames_last_ns"] >= b["frames_first_ns"]
        or min(a["span"], b["span"]) < 0.5
        or math.dist(a["center"], b["center"]) < 0.5
        or set(a["cells"]) & set(b["cells"])
    ):
        return finish(
            "VIEWPOINT", "Move to new ground with at least 0.5 m support per block."
        )
    key = "%gx%gm" % size
    checks = [
        poc.transition(poc.geometry(y), poc.geometry(x))
        for x, y in [*zip(recent, recent[1:]), (a, b), (a, recent[-1]), (b, recent[-1])]
    ]
    state["max_change_m"] = max(c["projected_change_by_field_m"][key] for c in checks)
    state["block_delta"] = {k: v for k, v in checks[2].items() if "delta" in k}
    if not all(
        c["parameter_limits_pass"] and c["projected_limit_pass_by_field"][key]
        for c in checks
    ):
        return finish(
            "GEOMETRY",
            "Verify direction, spacing and row identity over a longer baseline.",
        )
    if missing:
        return finish("CONSTRAINTS", "Confirm boundary, row ends and clear headlands.")
    return finish(
        "SUFFICIENT_EXPERIMENTAL", "Shadow signal only. Check the planner separately."
    )


def fit(frames, kind, budget, distance):
    return evaluate_window(
        frames,
        dict(kind=kind, budget=budget, n_images=len(frames), distance_m=distance),
    )


def compare(folder, out, archived):
    start = time.perf_counter()
    source = folder / "frames.jsonl"
    frames = [json.loads(line) for line in source.read_text().splitlines()]
    if not frames:
        raise ValueError("No matching RGB-D timestamps. Check the inspection report.")
    old = poc.ordered_windows(folder)[0] if archived else None
    prefix, blocks, trace = [], [], []
    last = None
    distance = 0.0
    begin = 0
    steps = iter(poc.DISTANCE_STAGES)
    target = next(steps)
    for i, f in enumerate(frames, 1):
        if f["pose"]:
            xy = (f["pose"]["x_m"], f["pose"]["y_m"])
            if last is not None:
                distance += math.dist(last, xy)
            last = xy
        if distance < target and i < len(frames):
            continue
        terminal = i == len(frames)
        budget = None if terminal else target
        if old:
            w = next(w for w in old if w["budget"] == budget)
            assert w["n_images"] == i and w["frames_last_ns"] == f["stamp_ns"]
        else:
            w = fit(
                frames[:i], "complete" if terminal else "distance", budget, distance
            )
        prefix.append(w)
        pts = positions(frames[begin:i])
        if pts and math.dist(pts[0], pts[-1]) >= 0.5:
            block = fit(frames[begin:i], "block", None, math.dist(pts[0], pts[-1]))
            block.update(
                span=block["distance_m"],
                center=np.mean(pts, axis=0).tolist(),
                cells=sorted(
                    {str((math.floor(x * 4), math.floor(y * 4))) for x, y in pts}
                ),
            )
            blocks.append(block)
            begin = i
        cases = {}
        for size in poc.FIELD_SIZES:
            baseline = poc.run_size_case(folder.name, folder.name, size, prefix)
            cases["%gx%gm" % size] = dict(
                original=baseline["status"], **decision(prefix, blocks, size, {})
            )
        trace.append(
            dict(
                poc.stage_evidence(w),
                seconds=(f["stamp_ns"] - frames[0]["stamp_ns"]) / 1e9,
                blocks=len(blocks),
                cases=cases,
                fit_s=w["robust_fit_s"],
                perception_s=w["estimated_replay_perception_s"],
            )
        )
        target = next(steps, math.inf)
    # Evaluation only, after all decisions.
    ref = poc.geometry(prefix[-1])
    for row, w in zip(trace, prefix):
        if ref and poc.geometry(w):
            row["terminal_delta"] = poc.transition(poc.geometry(w), ref)
    readiness = json.loads((out / (folder.name + ".json")).read_text())
    if archived and readiness["sha256"] != poc.EXPECTED[folder.name]["db3_sha256"]:
        raise ValueError("Development recording hash mismatch")
    payload = dict(
        name=folder.name,
        readiness=readiness,
        frames_sha256=digest(source),
        trace=trace,
        blocks=[
            dict(
                poc.stage_evidence(b),
                center=b["center"],
                span=b["span"],
                first=b["frames_first_ns"],
                last=b["frames_last_ns"],
            )
            for b in blocks
        ],
        elapsed_s=time.perf_counter() - start,
    )
    (out / (folder.name + ".trace.json")).write_text(
        json.dumps(payload, indent=2, allow_nan=False)
    )
    if not archived:
        (out / (folder.name + ".windows.json")).write_text(
            json.dumps(prefix, allow_nan=False)
        )


if __name__ == "__main__":
    if len(sys.argv) == 2:
        path = Path(sys.argv[1]).resolve()
        compare(path, path.parent, False)
        sys.exit()
    root, out = map(Path, sys.argv[1:])
    for name in [*poc.EXPECTED, "nominal", "holdout"]:
        compare(
            (root if name in poc.EXPECTED else out) / name, out, name in poc.EXPECTED
        )
