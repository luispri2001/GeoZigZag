"""Rebuild the consolidation ledger offline from immutable run directories."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from .clearance_campaign import audit_one
from .paired_metrics import analyze, lock_arm
from .survey_metrics import evaluate


def read(path):
    return json.loads(path.read_text()) if path.exists() else {}


def digest(path):
    if path.exists():
        return hashlib.sha256(path.read_bytes()).hexdigest()


def pooled(rows, key):
    values = [row[key] for row in rows if row[key]["n"]]
    n = sum(v["n"] for v in values)
    return math.sqrt(sum(v["n"] * v["rmse"]**2 for v in values) / n) if n else None


def summarize(run):
    meta = read(run / "result.json")
    session = run / "studio_sessions" / meta["session_id"]
    decision = read(session / "recon/decision.json")
    end = decision.get("longitudinal") or {}
    ex = read(session / "execution/execution_result.json")
    q = read(run / "analysis/quality.json")
    ev = meta.get("evaluation") or {}
    gps = ev.get("gps_generation") or {}
    nav = ev.get("nav2_tracking") or {}
    fit = ev.get("reconstruction") or {}
    reg = q.get("registration_max_m")
    good = meta["status"] == "MISSION_COMPLETE" and reg is not None and 0 <= reg <= .01
    row = {k: meta.get(k) for k in (
        "run_name", "scenario_id", "seed", "frozen_config_commit", "status", "arm",
        "spacing_m", "survey", "stride", "adaptive", "length_m", "frozen_source")}
    row.update(path=str(run), result_sha256=digest(run / "result.json"),
               gps_sha256=digest(run / "navigation/waypoints.yaml"),
               nav_sha256=digest(run / "navigation/phase3c_nav2.yaml"),
               manual_length_m=(meta.get("operator_edits") or {}).get("row_length_m"),
               endpoint=end.get("status"), observed_m=end.get("observed_length_m"),
               ground_points=end.get("ground_points"), ground_views=end.get("ground_views"),
               views=decision.get("observations"), travel_m=decision.get("travel_m"),
               survey_wall_s=decision.get("elapsed_wall_s"), row_mae_m=fit.get("mean_row_err_m"),
               pitch_mae_m=fit.get("mean_pitch_err_m"), bearing_error_deg=fit.get("bearing_err_deg"),
               gps_points=gps.get("waypoint_count"), gps_rmse_m=gps.get("gps_row_wp_rmse_vs_gt_aisle_m"),
               completed=ex.get("completed_goals"), goals=ex.get("nav2_goal_count"),
               registration_m=reg, matched=q.get("matched_leg_samples"), estimates=q.get("total_estimates"),
               issues=" | ".join(q.get("issues", [])), reason=ex.get("reason") or meta.get("recon_reason"))
    details = {}
    if run.parent.parent.name == "survey" and decision.get("history"):
        report = evaluate(run, read(Path(__file__).with_name("jabali_collision.json")))
        details["survey"] = report
        safety = report["recognition_safety"]
        row.update(survey_gap_m=safety.get("min_oriented_stem_gap_m"),
                   survey_contacts=safety.get("crop_contact_samples"), mission_m=report["mission_row_length_m"])
    if ex.get("dispatch_ns"):
        audit = audit_one(meta["scenario_id"], run, run.parent.parent)
        details["audit"] = audit
        row.update(pose_count=audit["pose_samples"], contact_rows=audit["contacts"]["stem_contact_rows"],
                   action_s=(ex["terminal_ns"] - ex["dispatch_ns"]) * 1e-9)
        for key, name in zip(("historical_disk_r0.30", "historical_nav2_polygon", "urdf_collision_hull"),
                             ("disk_m", "polygon_m", "hull_m")):
            row[name] = audit["footprints"][key]["min_gap_m"]
    if good:
        report = analyze(run)[0]
        details["tracking"] = report
        rows = list(report["rows"].values())
        row.update(aisles=nav.get("aisles_visited"), total=nav.get("aisles_total"),
                   min_coverage=min((a["coverage_fraction"] for a in nav["per_aisle"]), default=None),
                   mean_aisle_rmse_m=nav.get("mean_aisle_rmse_m"),
                   angular_tv_per_s=report["cmd_smoothness"]["angular_tv_per_s"])
        for key in ("truth_xte_m", "estimate_xte_m", "localization_m", "yaw_error_rad",
                    "global_track_distance_m", "local_reference_distance_m"):
            row["rms_" + key] = pooled(rows, key)
        for key in ("global_lateral_peak_m", "local_lateral_peak_m"):
            row[key] = max((r[key]["max_abs"] for r in rows if r[key]["n"]), default=None)
    return dict(row=row, details=details)


def export_row(data, run):
    row = data["row"].copy()
    meta = read(run / "result.json")
    if row["path"] != str(run) or row["result_sha256"] != digest(run / "result.json"):
        raise ValueError(f"Stale cache for {run}. Use a fresh cache directory.")
    survey = data["details"].get("survey", {})
    obs = survey.get("observed", {})
    if obs.get("available") and obs.get("endpoint_errors_m"):
        row.update(observed_lateral_mae_m=obs["lateral_mae_m"],
                   observed_bearing_error_deg=obs["bearing_error_deg"],
                   near_extent_error_m=obs["endpoint_errors_m"][0],
                   far_extent_error_m=obs["endpoint_errors_m"][1])
    row.update(failure=meta.get("failure"), scene=meta["scene_dir"],
               trial_wall_s=meta.get("total_wall_s"), eval_error=meta.get("eval_error"),
               watchdog_completed=(meta.get("watchdog") or {}).get("completed"),
               world_sha256=digest(run / "world/track.world"),
               bt_sha256=digest(run / "recovery.xml"),
               decision_sha256=digest(run / "studio_sessions" / meta["session_id"] / "recon/decision.json"))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("archive", "cache", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    args.cache.mkdir(parents=True, exist_ok=True)
    records, locks = [], {}
    for file in sorted(args.archive.glob("*/e2e/*/result.json")):
        run = file.parent
        meta = read(file)
        if meta["status"] == "RUNNING" or "total_wall_s" not in meta:
            raise ValueError(f"Unfinished run {run}")
        if "_DNAV_" in run.name:
            lock = lock_arm(run, run.name[-1])
            if locks.setdefault(meta["scenario_id"], lock) != lock:
                raise ValueError(f"Inconsistent arm inputs {run}")
        cache = args.cache / (run.name + ".json")
        if not cache.exists():
            print(run.name, flush=True)
            data = summarize(run)
            text = json.dumps(data, indent=2, allow_nan=False)
            with cache.open("x") as stream:
                stream.write(text + "\n")
        records.append(export_row(read(cache), run))
    if not records:
        raise ValueError("No runs")
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in records for k in r)),
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


if __name__ == "__main__":
    main()
