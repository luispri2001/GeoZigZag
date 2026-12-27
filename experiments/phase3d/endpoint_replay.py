"""Reproduce the live longitudinal gate and plan offline from a recorded decision."""

import argparse
import hashlib
import json
from pathlib import Path

import yaml

from geozigzag.auto_recon import build_geographic_reconstruction, plan_gps_mission_from_recon
from geozigzag.nav2_gps_executor import prepare_nav2_gps_goals
from .frame_check import check


def replay(run, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    verified = check(run)
    (source,) = run.glob("studio_sessions/*/recon/decision.json")
    decision = json.loads(source.read_text())
    evidence = decision["longitudinal"]
    if decision["status"] != "provisional_geometry" or verified["endpoint"] != evidence:
        raise ValueError("Unverified or abstained reconstruction")
    geometry = build_geographic_reconstruction(decision)
    output.mkdir(parents=True, exist_ok=False)
    mission = plan_gps_mission_from_recon(geometry, export_dir=output,
        point_spacing_m=.50, headland_m=1.15, clearance_m=.30, row_exit_margin_m=.85)
    raw = (output / "waypoints.yaml").read_bytes()
    route = yaml.safe_load(raw)["waypoints"]
    summary = dict(source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                   gps_sha256=hashlib.sha256(raw).hexdigest(),
                   dispatched=False, waypoint_count=len(route), exports=sorted(mission["exported_files"]),
                   goal_counts={str(s): len(prepare_nav2_gps_goals(route, min_spacing_m=s))
                                for s in (3.5, 1.8)}, gate=evidence)
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    history = [h for h in decision["history"] if h.get("longitudinal")]
    if history:
        x = [h["view"] for h in history]
        fig, (a, b) = plt.subplots(2, 1, figsize=(9, 5), sharex=True, layout="constrained")
        a.plot(x, [h["longitudinal"]["observed_length_m"] for h in history], "o-", color="#17616b")
        a.set_ylabel("Estimated length (m)")
        a.set_title("Blind survey | " + run.name)
        b.bar(x, [h["longitudinal"]["ground_points"] for h in history], color="#42774c")
        b.set_ylabel("Ground returns beyond end")
        b.set_xlabel("Observation number")
        first = next(h["view"] for h in history if h["longitudinal"]["status"] == "confirmed_observed")
        for ax in (a, b):
            ax.axvline(first, ls="--", color="#a75316", label="First confirmation")
            ax.grid(axis="y", alpha=.2)
        a.legend()
        fig.savefig(output / "evidence.png", dpi=150)
        plt.close(fig)
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(replay(args.run, args.output), indent=2))
