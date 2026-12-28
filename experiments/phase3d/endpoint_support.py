"""Offline endpoint-support ablation on archived sensor views.

Run with --checkout pointing to the consolidation checkout. The real
assess and row fitter are loaded from that checkout without starting ROS.
Fixed-fit ablations remove evidence only. Refit ablations additionally rerun
the original row fitter on the original final crop-facing selection minus the
omitted view. Held-out assessment is diagnostic and has no independent new
sensor acquisition. No ground truth is read.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
from pathlib import Path

import numpy as np


def load_function(path, name):
    spec = importlib.util.spec_from_file_location("endpoint_dependency_" + name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return getattr(module, name)


def load_views(decision_path):
    decision = json.loads(decision_path.read_text())
    history = decision["history"]
    files = sorted(decision_path.parent.glob("view_*.npz"))
    if len(files) != len(history) or not files:
        raise ValueError("View count differs from decision history")
    views = []
    for i, (file, entry) in enumerate(zip(files, history)):
        if file.name != f"view_{i:02d}.npz" or entry["view"] != i + 1:
            raise ValueError("Non-contiguous view indices")
        with np.load(file, allow_pickle=False) as data:
            view = {k: data[k].copy() for k in ("points", "local", "pose", "stamp_s")}
        view["stamp_s"] = float(view["stamp_s"])
        if abs(view["stamp_s"] - entry["stamp_s"]) > 1e-6 or not np.allclose(
            view["pose"], entry["pose"], atol=1e-6, rtol=0
        ):
            raise ValueError(f"View {i} does not match history")
        views.append(view)
    return decision, views


def crop_indices(views, history):
    # Reconstruct the heading immediately before the final fit, as active.py does.
    prior = float(history[-2]["fit"].get("angle_rad", 0)) if len(history) > 1 else 0.
    selected = [i for i, v in enumerate(views)
                if abs(math.remainder(float(v["pose"][2]) - prior, math.tau)) <= .75]
    return selected if len(selected) >= 2 else list(range(len(views)))


def analyze(decision_path, assess, fit=None):
    decision, views = load_views(decision_path)
    fixed = decision["final_fit"]
    depth = float(decision.get("longitudinal", {}).get("depth_limit_m", 15))
    if not fixed.get("spans_m") or not fixed.get("offsets_m"):
        raise ValueError("No fitted rows to assess")
    selected = crop_indices(views, decision["history"])

    def refit(indices):
        if fit is None:
            return None
        try:
            return fit([dict(points=views[i]["local"], pose=views[i]["pose"],
                             stamp_s=views[i]["stamp_s"]) for i in indices])
        except ValueError as exc:
            return dict(reliable=False, reason=str(exc))

    def result(f, subset):
        if not f or not f.get("spans_m") or not f.get("offsets_m"):
            return dict(status="unavailable", reason=(f or {}).get("reason", "No fitted rows"))
        return assess(f, subset, depth)

    full = result(fixed, views)
    refitted = refit(selected)
    rows = []
    for i, view in enumerate(views):
        remaining = [v for j, v in enumerate(views) if j != i]
        item = dict(view=i, stamp_s=view["stamp_s"], crop_fit_selected=i in selected,
                    fixed_single=result(fixed, [view]),
                    fixed_without=result(fixed, remaining))
        if fit is not None:
            f = refit([j for j in selected if j != i]) if i in selected else refitted
            item["refit_without"] = result(f, remaining)
            item["refit_heldout"] = result(f, [view])
            item["refit_reliable"] = bool(f and f.get("reliable"))
            item["refit_angle_rad"] = f.get("angle_rad") if f else None
        rows.append(item)
    return dict(decision=str(decision_path), saved=decision.get("longitudinal"),
                fixed_all=full, refit_all=result(refitted, views) if fit else None,
                crop_fit_indices=selected, views=rows)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("decision", type=Path)
    p.add_argument("--checkout", type=Path, required=True)
    p.add_argument("--refit", action="store_true")
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    assess = load_function(args.checkout / "geozigzag/longitudinal.py", "assess")
    fit = load_function(args.checkout / "experiments/phase3b/active_fit.py", "fit") if args.refit else None
    output = json.dumps(analyze(args.decision, assess, fit), indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x") as f:
            f.write(output)
    else:
        print(output, end="")
