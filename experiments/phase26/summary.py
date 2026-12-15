"""Descriptive comparisons, one cell per recording and synthetic size."""

import csv
import json
from pathlib import Path
import sys
import matplotlib.pyplot as plt

root = Path(sys.argv[1])
rows = []
for path in sorted(root.glob("*.trace.json")):
    data = json.loads(path.read_text())
    for key in data["trace"][0]["cases"]:
        stages = data["trace"]
        stop = next(
            (r for r in stages if r["cases"][key]["original"] == "STOP_EXPERIMENTAL"),
            None,
        )
        shadow = next(
            (
                r
                for r in stages
                if r["cases"][key]["status"]
                in ("CONSTRAINTS", "SUFFICIENT_EXPERIMENTAL")
            ),
            None,
        )

        def delta(stage):
            if stage and stage.get("terminal_delta"):
                return stage["terminal_delta"]["projected_change_by_field_m"][key]

        rows.append(
            dict(
                source=data["name"],
                size=key,
                original_stop_m=stop and stop["actual_distance_m"],
                original_delta_m=delta(stop),
                shadow_pattern_m=shadow and shadow["actual_distance_m"],
                shadow_delta_m=delta(shadow),
                last_status=stages[-1]["cases"][key]["status"],
            )
        )
with (root / "decisions.csv").open("w") as stream:
    writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
fig, ax = plt.subplots(figsize=(8, 4), layout="constrained")
names = list(dict.fromkeys(r["source"] for r in rows))
for i, name in enumerate(names):
    cases = [r for r in rows if r["source"] == name]
    ok = sum(
        r["original_delta_m"] is not None and r["original_delta_m"] <= 0.20
        for r in cases
    )
    failed = sum(
        r["original_delta_m"] is not None and r["original_delta_m"] > 0.20
        for r in cases
    )
    for count, left, color, label in [
        (ok, 0, "#237767", "≤ 0.20 m"),
        (failed, ok, "#c75d3e", "> 0.20 m"),
        (9 - ok - failed, ok + failed, "#c7cdd5", "No stop"),
    ]:
        ax.barh(i, count, left=left, color=color, label=label if i == 0 else None)
ax.set(
    yticks=range(len(names)),
    yticklabels=["Roundtrip 1", "Roundtrip 2", "Straight", "Rotated", "Nominal"],
    xticks=range(10),
    title="PR #7 first stop vs terminal causal estimate",
    xlabel="Field sizes (nine correlated fixtures per recording)",
)
ax.legend(ncol=3, loc="lower center", bbox_to_anchor=(0.5, -0.4))
fig.savefig(root / "decisions.png", dpi=160)
