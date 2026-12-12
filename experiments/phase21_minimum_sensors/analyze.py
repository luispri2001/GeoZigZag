"""Compare archived ablations with full-data references and plot valid overlays."""
import argparse
import csv
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "phase21_sensor_acquisition"))
from analyze import NAMES, PASS, delta, extract, read

BAGS = ("geozigzag_straight_20261210_125000", "geozigzag_roundtrip_20261210_125159",
        "geozigzag_roundtrip_20261210_125243")
VARIANTS = ("original", "no-rgb-stock", "depth-direct", "no-gnss", "no-wheel",
            "no-zed", "no-ekf", "zed-only", "depth-no-wheel")


def comparable(a, b):
    return (a["coordinate_frame"] == b["coordinate_frame"] and a["origin"] == b["origin"]
            and (a["origin"] is not None or a["source"] == b["source"]))


def compare(candidate, baseline):
    if candidate["status"] == "FAILED":
        return ["stock reader refused missing RGB"]
    if candidate["status"] == PASS and not comparable(candidate, baseline):
        # Metric spacing and counts are frame invariant; north bearing and absolute
        # positioning do not follow from a local coordinate frame.
        candidate["spacing_delta_m"] = abs(candidate["row_spacing_m"] - baseline["row_spacing_m"])
        return ["local plan only; geographic pose not comparable"]
    return delta(candidate, baseline)


def collect(root, reference):
    rows = []
    for bag in BAGS:
        base = extract(reference / "runs" / bag / "original")
        for variant in VARIANTS:
            run = ((reference if variant == "original" else root) / "runs" / bag / variant)
            if variant == "original":
                row = base
            elif (run / "exit_code").exists():
                row = extract(run)
            else:
                continue
            row["bag_id"] = bag
            case = read(run / "input_metrics.json")
            row["physical_source"] = (
                case.get("primary_physical_source", "primary_odom") if row["source"] == "primary_odom"
                else row["source"] or ("primary_odom (local TF)" if variant == "no-gnss" else None)
            )
            row["exit_code"] = int((run / "exit_code").read_text()) if (run / "exit_code").exists() else 0
            row["screening_failures"] = compare(row, base)
            if case.get("db_bytes"):
                row["storage_saving_pct"] = 100 * (1 - case["db_bytes"] / base["db_bytes"])
            rows.append(row)
    return rows


def figures(rows, root):
    available = {r["variant"] for r in rows}
    variants = [v for v in VARIANTS if v in available]
    names = [NAMES[b[-6:]] for b in BAGS]
    lookup = {(r["bag"], r["variant"]): r for r in rows}
    fig, axes = plt.subplots(2, 2, figsize=(15, 9), layout="constrained")
    metrics = [("seconds", "Wall time (s)"), ("row_spacing_m", "Row spacing (m)"),
               ("route_hausdorff_m", "Route deviation in common frame (m)"),
               ("storage_saving_pct", "SQLite saving (%)")]
    for ax, (key, label) in zip(axes.flat, metrics):
        for i, bag in enumerate(names):
            vals = [(lookup.get((bag, v)) or {}).get(key) for v in variants]
            ax.bar(np.arange(len(variants)) + (i - 1) * .25, [np.nan if x is None else x for x in vals], width=.24, label=bag)
        ax.set_xticks(range(len(variants)), variants, rotation=35, ha="right")
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=.25)
    axes[0, 0].legend()
    fig.savefig(root / "sensor_tradeoffs.png", dpi=150)
    plt.close(fig)
    fig, axes = plt.subplots(1, 3, figsize=(15, 6), layout="constrained")
    for ax, name in zip(axes, names):
        ref = lookup[name, "original"]
        # Draw the reference last, using a dotted line so coincident routes are visible.
        for variant in ("depth-direct", "no-wheel", "no-zed", "depth-no-wheel", "original"):
            row = lookup.get((name, variant))
            if not row or not row["route"] or not comparable(ref, row):
                continue
            line, = ax.plot(*np.array(row["route"]).T, label=variant,
                            linestyle=":" if variant == "original" else "-", alpha=.8)
            for wall in row["walls"]:
                ax.plot(*np.array(wall).T, linestyle="--", color=line.get_color(), alpha=.55)
        ax.set(title=name, xlabel="East (m)", ylabel="North (m)", aspect="equal")
        ax.legend()
    fig.savefig(root / "sensor_wall_route_overlays.png", dpi=150)
    plt.close(fig)


def write(root, rows):
    (root / "comparisons.json").write_text(json.dumps(rows, indent=2, allow_nan=False))
    flat = [{k: v for k, v in r.items() if not isinstance(v, (list, dict))}
            | {"comparative_findings": " / ".join(r["screening_failures"])} for r in rows]
    with (root / "comparisons.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted({k for r in flat for k in r}))
        writer.writeheader()
        writer.writerows(flat)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("reference", type=Path)
    args = p.parse_args()
    outputs = collect(args.root, args.reference)
    write(args.root, outputs)
    figures(outputs, args.root)
