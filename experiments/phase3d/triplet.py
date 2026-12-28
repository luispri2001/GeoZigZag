"""Summarize one D-NAV triplet, including the complete action intervals."""
import argparse
import json
from pathlib import Path

from .clearance_campaign import audit_one
from .paired_metrics import compare


def summarize(root, code, output):
    runs = {}
    for arm in "ABC":
        (run,) = root.glob(f"e2e/{code}_*_DNAV_{code}_{arm}")
        runs[arm] = run
    scenario = runs["A"].name.split("_DNAV_")[0]
    reports = compare({scenario: runs})[scenario]
    for arm, run in runs.items():
        report = reports[arm]
        meta = json.loads((run / "result.json").read_text())
        if not (run / "navigation/phase3c_nav2.yaml").is_file():
            raise ValueError("Missing captured parameters")
        report["clearances"] = audit_one(code, run, root)
        report["aisles"] = meta["evaluation"]["nav2_tracking"]
        report["run"] = str(run)
    output.mkdir(parents=True, exist_ok=False)
    (output / "triplet.json").write_text(json.dumps(reports, indent=2, allow_nan=False))
    (output / "manifest.json").write_text(json.dumps({scenario: {k: str(v) for k,v in runs.items()}}, indent=2))
    return reports


def plot(reports, code, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    metrics = [("global_lateral_peak_m", "max_abs", "Global plan | peak"),
               ("local_lateral_peak_m", "max_abs", "Local reference | peak"),
               ("truth_xte_m", "rmse", "Recorded motion | RMSE"),
               ("localization_m", "rmse", "EKF vs truth | RMSE")]
    fig, axes = plt.subplots(2, 2, figsize=(10, 6), layout="constrained")
    for ax, (key, stat, title) in zip(axes.flat, metrics):
        for i, (arm, report) in enumerate(reports.items()):
            rows = list(report["rows"].values())
            pos = np.arange(1, len(rows) + 1)
            data = [r[key][stat] for r in rows]
            ax.bar(pos + (i-1)*.23, [100*x if x is not None else np.nan for x in data],
                   width=.22, label=arm, color=("#175474", "#cc752b", "#31826c")[i])
            for j, point in enumerate(data):
                if point is None:
                    ax.text(pos[j]+(i-1)*.23, 0, "NA", ha="center", va="bottom", fontsize=8)
        ax.set_xticks(pos)
        ax.set_title(title, loc="left")
        ax.set_ylabel("cm")
        ax.set_xlabel("Aisle")
        ax.grid(axis="y", alpha=.2)
    axes[0, 0].legend(ncol=3, fontsize=8)
    fig.suptitle(f"{code} | Simulation    A  3.5 m / 2.0     B  1.8 m / 2.0     C  3.5 m / 0.0")
    fig.savefig(output / "comparison.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("code", choices=["D01", "D02", "D06"])
    p.add_argument("output", type=Path)
    args = p.parse_args()
    reports = summarize(args.root, args.code, args.output)
    plot(reports, args.code, args.output)
