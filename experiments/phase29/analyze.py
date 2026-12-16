"""Evaluate complementary stages and held-out control prefixes offline."""

import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import re

import cv2
import matplotlib.pyplot as plt
import numpy as np

from experiments.phase23_minimum_acquisition.run import CONFIG, evaluate_window
from experiments.phase27.score import score
from experiments.phase28.holdout import run_case
from experiments.phase28.replay import dump
from .guidance import guidance

DELTA = (0.25, 0.5, 1.0, 1.5, 2.0)
COLORS = ["#276b55", "#3b64a0", "#ad591d", "#993b76"]


class Progress:
    def __init__(self, path):
        self.items = json.loads((path / "pose_stream.json").read_text())
        self.stamps = [p["stamp_ns"] for p in self.items]
        self.xy = np.array([(p["x_m"], p["y_m"]) for p in self.items])
        self.travel = np.r_[
            0, np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))
        ]
        self.frames = [json.loads(line) for line in (path / "frames.jsonl").open()]

    def distance(self, t):
        i = max(0, bisect_right(self.stamps, t) - 1)
        return float(self.travel[i])

    @property
    def first(self):
        return self.frames[0]["stamp_ns"]

    @property
    def last(self):
        return self.frames[-1]["stamp_ns"]

    def after_distance(self, origin, budget):
        i = np.searchsorted(self.travel, self.distance(origin) + budget)
        return (
            self.stamps[i]
            if i < len(self.stamps) and self.stamps[i] <= self.last
            else None
        )


def markers(path):
    events = {}
    for text in (path / "drive.log").read_text().splitlines():
        m = re.search(r"Observation marker (\d+) (\w+)$", text)
        if m:
            stamp, label = m.groups()
            events[label] = int(stamp)
    required = ("transverse_complete", "along_station", "along_complete")
    if any(k not in events for k in required) or list(
        map(events.get, required)
    ) != sorted(map(events.get, required)):
        raise ValueError(f"Missing or unordered markers in {path}")
    return events


def stages(progress, case):
    events = markers(case)
    prefix_ns = events["transverse_complete"] + 1_000_000_000
    orient_ns = events["along_station"] + 1_500_000_000
    return (
        prefix_ns,
        orient_ns,
        [
            ("transverse", prefix_ns),
            ("facing_only", orient_ns),
            *[(f"along_{d:g}m", progress.after_distance(orient_ns, d)) for d in DELTA],
            ("complete", progress.last),
        ],
    )


def fit(progress, name, stamp, output, orient=None):
    if stamp is None or stamp > progress.last:
        return dict(stage=name, status="UNAVAILABLE")
    selected = [f for f in progress.frames if f["stamp_ns"] <= stamp]
    if not selected:
        return dict(stage=name, status="UNAVAILABLE")
    last = selected[-1]["stamp_ns"]
    distance = progress.distance(last) - progress.distance(progress.first)
    result = evaluate_window(
        selected, dict(budget=name, n_images=len(selected), distance_m=distance)
    )
    dump(output / (name + ".fit.json"), result)
    advice = guidance(result, CONFIG)
    dump(output / (name + ".guidance.json"), advice)
    g = result["geometry"]
    model = g.get("geometry_model") or {}
    d = g.get("diagnostics") or {}
    return dict(
        stage=name,
        status=g["status"],
        reason=g.get("reason"),
        pairs=len(selected),
        distance_m=distance,
        along_m=(
            None
            if orient is None
            else max(0.0, progress.distance(last) - progress.distance(orient))
        ),
        elapsed_s=(last - progress.first) / 1e9,
        common_m=d.get("common_span_m", model.get("common_observed_coverage_span_m")),
        contiguous_m=d.get(
            "longest_contiguous_observed_span_m",
            model.get("longest_contiguous_observed_span_m"),
        ),
        walls=len(d.get("walls", model.get("walls", []))),
        guidance=advice["status"],
    )


def analyze(root, reference_bag, reference_results, out):
    reference = Progress(reference_results)
    rows = []
    geometry = []
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained")
    eval_fig, eval_ax = plt.subplots()
    for case_name, ax in zip(("exterior", "central"), axes):
        case = root / case_name
        result = out / case_name
        if not (result / "frames.jsonl").exists():
            run_case(case, result)
        p = Progress(result)
        _, orient, ordered = stages(p, case)
        fits = [fit(p, name, t, result, orient) for name, t in ordered]
        for row in fits:
            rows.append(dict(case=case_name, analysis="frozen_checkpoint", **row))
        # Exploratory timing within the turn, separate from the frozen checkpoints.
        scan_dir = result / "turn_scan"
        scan_dir.mkdir(exist_ok=True)
        for t in range(ordered[0][1] + 500_000_000, orient + 1, 500_000_000):
            name = f"turn_{(t-ordered[0][1])/1e9:g}s"
            r = fit(p, name, t, scan_dir)
            rows.append(dict(case=case_name, analysis="exploratory_turn", **r))
        first = next((r for r in fits if r["status"] == "GEOMETRY_READY"), None)
        focus = first or fits[-1]
        control = out / ("control_" + case_name)
        control.mkdir(exist_ok=True)
        for k, t in (
            (
                "matched_travel",
                reference.after_distance(reference.first, focus["distance_m"]),
            ),
            ("matched_time", reference.first + round(focus["elapsed_s"] * 1e9)),
        ):
            r = fit(reference, k, t, control)
            rows.append(dict(case="reference_for_" + case_name, **r))
        stages_scored = tuple(
            (r["stage"], COLORS[i % len(COLORS)])
            for i, r in enumerate(fits)
            if r["status"] != "UNAVAILABLE"
        )
        geometry.extend(score(case, result, eval_ax, stages_scored))
        geometry.extend(
            score(
                reference_bag,
                control,
                eval_ax,
                tuple(
                    (k, COLORS[i])
                    for i, k in enumerate(("matched_travel", "matched_time"))
                    if (control / (k + ".fit.json")).exists()
                ),
            )
        )
        eval_ax.clear()
        selected = {
            "transverse": COLORS[0],
            "facing_only": COLORS[1],
            focus["stage"]: COLORS[2],
        }
        score(
            case,
            result,
            ax,
            tuple(
                (k, v)
                for k, v in selected.items()
                if (result / (k + ".fit.json")).exists()
            ),
        )
        # Both selected stage fits were saved before loading geometry for the plot.
        spawn = json.loads((case / "world/ground_truth.json").read_text())[
            "parameters"
        ]["robot_pose"]
        offset = np.array([spawn["x_m"], spawn["y_m"]])
        ax.plot(*(p.xy + offset).T, color="#222222", label="Acquisition")
        ax.set_title(
            f"{case_name} | first ready: {focus['stage'] if first else 'none'}"
        )
        ax.legend(fontsize=7)
    plt.close(eval_fig)
    fig.savefig(out / "overlay.png", dpi=160)
    history, support_axis = plt.subplots(figsize=(8, 4), layout="constrained")
    threshold = CONFIG["reconstruction"]["minimum_common_span_m"]
    support_axis.axhline(
        threshold, color="#666666", ls=":", label=f"Support gate ({threshold:.2f} m)"
    )
    for case_name, color in zip(("exterior", "central"), COLORS):
        prefix = next(
            r for r in rows if r["case"] == case_name and r["stage"] == "transverse"
        )
        scan = [
            r
            for r in rows
            if r["case"] == case_name and r.get("analysis") == "exploratory_turn"
        ]
        observed = [prefix, *scan]
        support_axis.plot(
            [r["elapsed_s"] - prefix["elapsed_s"] for r in observed],
            [r["contiguous_m"] for r in observed],
            label=case_name,
            color=color,
            marker=".",
        )
    support_axis.set(
        xlabel="Time since transverse cutoff (s)",
        ylabel="Common contiguous support (m)",
        title="New support during the turn toward the rows",
    )
    support_axis.legend(loc="lower right")
    history.savefig(out / "support.png", dpi=160)
    dump(out / "stages.json", rows)
    dump(out / "geometry.json", geometry)
    for name, data in (("stages", rows), ("geometry", geometry)):
        with (out / (name + ".csv")).open("w") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=list(dict.fromkeys(k for row in data for k in row))
            )
            writer.writeheader()
            writer.writerows(data)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    parser = argparse.ArgumentParser()
    for key in ("capture_root", "reference_bag", "reference_results", "out"):
        parser.add_argument(key, type=Path)
    a = parser.parse_args()
    analyze(a.capture_root, a.reference_bag, a.reference_results, a.out)
