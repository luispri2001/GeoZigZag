"""Build an immutable, offline campaign snapshot from recorded simulations."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from .progress import audit
from .visualize import render_campaign_summary


def load(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024**2), b""):
            h.update(chunk)
    return h.hexdigest()


def reconstruction_map(folder, comp, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    gt = load(folder/"survey/world/ground_truth.json")
    if not gt or not comp:
        return
    fig, ax = plt.subplots(figsize=(10, 4.7), layout="constrained")
    boundary = np.array([p["field_m"][:2] for p in gt["field"]["corners"]])
    ax.plot(*np.vstack([boundary,boundary[0]]).T, color="#64748b", lw=1, label="Field")
    ax.scatter(*np.array([p["field_xy_m"] for p in gt["plants"]]).T, color="#15803d", s=18, label="True stems")
    for j,w in enumerate(comp.get("walls", [])):
        ax.plot(*np.array(w).T, color="#dd7108", lw=2, label=None if j else "Reconstructed extent")
    if comp.get("poses"):
        ax.plot(*np.array(comp["poses"])[:,:2].T, "--", color="#2854ad", label="B")
    ax.set(aspect="equal", xlabel="Field x (m)", ylabel="Field y (m)",
           title=f"{folder.name}   /   {comp['b_geometry_status'].replace('_',' ').lower()}")
    ax.legend(loc="upper center", bbox_to_anchor=(.5,-.15), ncol=4, frameon=False)
    for ext in ("svg","png"):
        fig.savefig(output/f"{folder.name}.{ext}", dpi=155)
    plt.close(fig)


def score_abstention(folder, output):
    """Use a valid initial station for row diagnostics only. Never build a boundary."""
    from ..corners import samples, summarize
    from .compare import compare_scenario
    candidate = load(folder/"replay/candidate_imu.json")
    if not candidate or candidate.get("planner") or not (folder/"A.json").exists():
        return {}
    fixes = samples(folder/"survey/bag")
    anchor = fixes[0]["base_lat_lon"]
    try:
        initial = summarize([r for r in fixes if r["stamp_ns"] - fixes[0]["stamp_ns"] < 800000000], anchor)
    except ValueError:
        return {}
    station = output/f"{folder.name}_station_only.json"
    station.write_text(json.dumps(dict(origin_lat_lon=anchor,initial=initial,planning_allowed=False)))
    return compare_scenario(a_path=folder/"A.json",replay_dir=folder/"replay",
                            survey_dir=folder/"survey",fixes_path=station,
                            output_dir=output/f"{folder.name}_diagnostic")


def build(root, output):
    output.mkdir(parents=True,exist_ok=False)
    rows, records = [], []
    for path in sorted(root.glob("campaign_v[23]/S*/result.json")):
        rec = load(path)
        if "status" not in rec:
            continue
        folder = path.parent
        comparison = load(folder/"score/comparison.json")
        if not comparison and rec["status"] == "BOUNDARY_FAILED":
            comparison = score_abstention(folder,output)
            rec["comparison_summary"] = comparison
        reconstruction_map(folder, comparison, output)
        records.append(rec)
        rows.append(dict(id=folder.name, group="holdout" if folder.name in ("S08","S09") else "development",
                         status=rec["status"], stages=rec["stages"], reasons=comparison.get("reasons",[]),
                         path=str(folder.relative_to(root)), metrics=rec.get("trajectory_metrics",{})))
    if records:
        render_campaign_summary(records,output)
    executions = {}
    for run in sorted([*root.glob("exec0[456]"),*root.glob("campaign_v[23]/S*/exec"),*root.glob("continuous/*")]):
        events = run/"events.jsonl"
        if not events.exists() or not (run/"estimate.csv").exists():
            continue
        if not any(k in events.read_text() for k in ('"mission_complete"','"mission_failed"')):
            continue
        score = root/"score01" if run.parent==root else (run if run.parent.name=="continuous" else run.parent)/"score"
        executions[str(run.relative_to(root))] = audit(run,score/"comparison.json")
    rates = {}
    for group in ("development","holdout","all"):
        items = [r for r in rows if group == "all" or r["group"]==group]
        if not items:
            continue
        complete = [r for r in items if r["metrics"].get("completed") and
                    executions.get(r["path"]+"/exec",{}).get("settled_stop_verified")]
        rates[group] = dict(total=len(items), geometry=sum(r["stages"].get("reconstruction")=="GEOMETRY_READY" for r in items),
                            planned=sum(r["stages"].get("planner_b")=="PLANNED" for r in items),
                            gated=sum(r["stages"].get("compare_gate")=="PASS" for r in items),
                            complete=len(complete), clean=sum(r["metrics"].get("contacts",{}).get("crop_contact_rows")==0
                                                           for r in complete))
    report = dict(scenarios=rows,per_aisle=executions,counts=rates)
    (output/"results.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    # Hash actual files, including historical post-plugin SDFs. Never rewrite a source manifest.
    sources = {}
    for path in sorted(root.rglob("*")):
        if path.is_file() and path.name in {"field.world","ground_truth.json","bag_0.db3","mission.json",
                "estimate.csv","poses.csv","events.jsonl","contacts.csv","candidate_imu.json","comparison.json",
                "result.json","trajectory_metrics.json","pov.mp4","combined.mp4","corner_fixes.json"}:
            sources[str(path.relative_to(root))] = digest(path)
    (output/"sha256.json").write_text(json.dumps(sources,indent=2)+"\n")
    print(rates)


if __name__ == "__main__":
    build(*[Path(p).resolve() for p in sys.argv[1:]])
