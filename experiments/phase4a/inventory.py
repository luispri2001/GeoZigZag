"""Index immutable historical acquisitions without opening raw image bags."""
import argparse
import csv
import json
from pathlib import Path
import zipfile

import yaml

DISK = Path("/media/robotica/2TB")
PRIVATE = Path("/home/robotica/.local/share/geozigzag/phase2")
FIELDS = ("phase", "id", "kind", "role", "path", "scenario", "seed", "code_commit",
          "status", "rows", "length_m", "heading_deg", "pitches_m", "views",
          "poses", "rgb_depth", "transforms", "ground_truth", "reconstruction",
          "longitudinal", "navigation", "sensor", "limitations", "reuse", "source",
          "scene_path", "world_sha256", "sensor_config", "mission", "frame_evidence")


def read(path):
    if not path or not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text())
        return data if isinstance(data, dict) else {}
    except (ValueError, OSError):
        return {}


def has(path, pattern):
    return bool(path and path.is_dir() and next(path.glob(pattern), None))


def bag_info(path):
    if not path or not path.is_dir():
        return {}
    meta = path / "metadata.yaml"
    if not meta.is_file():
        return {}
    data = yaml.safe_load(meta.read_text()) or {}
    return data.get("rosbag2_bagfile_information", {})


def topic_names(info):
    return [t.get("topic_metadata", {}).get("name", "")
            for t in info.get("topics_with_message_count", [])
            if t.get("message_count", 0) > 0]


def bag_flags(paths):
    topics = []
    for p in paths:
        topics.extend(topic_names(bag_info(p)))
    topics = sorted(set(topics))
    rgb = any(("rgb" in t or "image" in t) and "depth" not in t for t in topics)
    depth = any("depth" in t and ("image" in t or "registered" in t) for t in topics)
    tf = any(t in ("/tf", "/tf_static") for t in topics)
    return ("bag_topics_rgb=%s|depth=%s" % (rgb, depth) if topics else "unknown",
            "bag_topic_present" if tf else "unknown")


def npz_info(folder):
    files = sorted(folder.glob("view_*.npz")) if folder and folder.is_dir() else []
    if not files:
        return 0, "unknown", "unknown", "unknown"
    # Inspect member names only. This avoids decompressing images and point clouds.
    try:
        with zipfile.ZipFile(files[0]) as z:
            names = set(z.namelist())
        rgb = "rgb.npy" in names
        depth = "depth_m.npy" in names
        pose = "pose.npy" in names
        frame = "points_frame.npy" in names and "local_frame.npy" in names
        return len(files), "npz_rgb=%s|depth=%s" % (rgb, depth), (
            "npz_pose" if pose else "unknown"), ("npz_frames" if frame else "unknown")
    except (OSError, zipfile.BadZipFile):
        return len(files), "unreadable", "unknown", "unknown"


def run_record(phase, run):
    d = read(run / "result.json")
    scene = Path(d["scene_dir"]) if d.get("scene_dir") else None
    gt = run / "world/ground_truth.json"
    if not gt.is_file() and scene:
        gt = scene / "ground_truth.json"
    truth = read(gt)
    sid = d.get("session_id")
    session = run / "studio_sessions" / sid if sid else None
    recon = session / "recon" if session else run / "survey"
    decision = read(recon / "decision.json")
    count, rgb, pose, tf = npz_info(recon)
    bags = [p for p in (run / "bag", run / "survey/bag", run / "perimeter/bag")
            if (p / "metadata.yaml").is_file()]
    if session and (run / "navigation/bag").is_dir():
        bags.append(run / "navigation/bag")
    if not count:
        rgb, tf = bag_flags(bags)
        pose = "poses.csv" if (run / "world/poses.csv").is_file() else "unknown"
    elif (run / "world/poses.csv").is_file():
        pose += "|world/poses.csv"
    status = d.get("status", "unknown")
    navigation = status if (run / "nav2.log").exists() or (run / "controller.log").exists() else "none_observed"
    longitudinal = (decision.get("longitudinal") or {}).get("status", "unknown")
    scenario = d.get("scenario_id") or truth.get("scenario") or (scene.name if scene else "unknown")
    rows = d.get("rows", truth.get("row_count", ""))
    length = d.get("length_m", "")
    if not length and truth.get("rows"):
        length = truth["rows"][0].get("configured_length_m", "")
    seed = d.get("seed", truth.get("seed", ""))
    if seed == "" and scene:
        seed = read(scene / "scene.json").get("seed", "")
    commit = d.get("frozen_config_commit", "unknown")
    role = ("historical_evaluation" if phase in ("3C", "3D", "3D-consolidation")
            else "development")
    limitations = ["simulation", "correlated_views", "shared_scenes_possible"]
    if not count:
        limitations.append("no_view_npz")
    if not truth:
        limitations.append("truth_unavailable")
    if d.get("frozen_source"):
        limitations.append("frozen_replay_not_new_acquisition")
    if d.get("operator_edits"):
        limitations.append("operator_edit")
    return dict(phase=phase, id=run.name, kind="simulation_run", role=role, path=str(run),
                scenario=scenario, seed=seed, code_commit=commit, status=status, rows=rows,
                length_m=length, heading_deg=d.get("heading_deg", ""), pitches_m=d.get("pitches_m", ""),
                views=count if count else "unknown", poses=pose, rgb_depth=rgb, transforms=tf,
                ground_truth=str(gt) if truth else "unknown",
                reconstruction=str(recon / "decision.json") if decision else "unknown",
                longitudinal=longitudinal, navigation=navigation,
                sensor="simulated_registered_depth|GNSS|IMU" if count else "inspect_bag_or_config",
                limitations="|".join(limitations),
                reuse="descriptive_and_sensitivity_only",
                scene_path=str(scene) if scene else "",
                world_sha256=truth.get("world_sha256", ""),
                sensor_config=str(run / "navigation/capture.json") if (run / "navigation/capture.json").is_file()
                    else str(run / "spawn_sim_only.yaml") if (run / "spawn_sim_only.yaml").is_file() else "inspect_source",
                mission=str(session / "mission/mission.json") if session and (session / "mission/mission.json").is_file()
                    else str(run / "mission.json") if (run / "mission.json").is_file() else "unknown",
                frame_evidence=str(recon) if count else "|".join(str(p / "metadata.yaml") for p in bags),
                source=d.get("frozen_source") or str(run / "result.json"))


def phase2_bag(path):
    info = bag_info(path)
    rgb, tf = bag_flags([path])
    return dict(phase="2", id=path.name, kind="physical_bag", role="development",
                path=str(path), scenario=path.name, seed="", code_commit="unknown",
                status="archived", rows="", length_m="", heading_deg="", pitches_m="",
                views="unknown", poses="bag_topics", rgb_depth=rgb, transforms=tf,
                ground_truth="no_independent_survey_identified", reconstruction="pipeline_replay",
                longitudinal="unknown", navigation="unknown",
                sensor="see_metadata.yaml", limitations="physical|no_independent_geometry_truth|reused_recording",
                reuse="sensor_timing_and_descriptive_replay_only", source=str(path / "metadata.yaml")
                ) if info else dict(phase="2", id=path.name, path=str(path), status="metadata_missing")


def records(disk=DISK, private=PRIVATE):
    bags = private / "rosbags/wildboar2"
    for path in sorted(bags.iterdir()) if bags.is_dir() else []:
        if path.is_dir() and (path / "metadata.yaml").exists():
            yield phase2_bag(path)
    for path in sorted(disk.glob("rosbag2_2026*")):
        if path.is_dir() and (path / "metadata.yaml").exists():
            row = phase2_bag(path)
            row.update(kind="legacy_physical_bag", role="unclassified",
                       limitations="physical|GeoZigZag_lineage_unverified|no_independent_survey")
            yield row
    for study in sorted((private / "artifacts").glob("GZP2-*")):
        if not study.is_dir():
            continue
        yield dict(phase="2", id=study.name, kind="derived_study_archive", role="development",
                   path=str(study), scenario="inspect_study", code_commit="unknown",
                   status="archived", views="see_source", poses="see_source", rgb_depth="derived",
                   transforms="see_source", ground_truth="mixed_or_unavailable",
                   reconstruction="see_source", longitudinal="see_source", navigation="see_source",
                   sensor="see_source", limitations="derived_or_support_archive|lineage_requires_review",
                   reuse="historical_method_comparison", source=str(study))
    roots = [("3A", disk / "geozigzag_phase3a_runs/continuous"),
             ("3B", disk / "geozigzag_phase3b_runs/e2e"),
             ("3C", disk / "geozigzag_phase3c_runs/e2e"),
             ("3D", disk / "geozigzag_phase3d_runs/e2e")]
    roots += [("3D-consolidation", disk / "geozigzag_phase3d_consolidation" / x / "e2e")
              for x in ("anchor", "nav", "survey")]
    for phase, root in roots:
        for path in sorted(root.glob("*/result.json")):
            yield run_record(phase, path.parent)
    # Standalone probes and terrain/scaling studies have no mission result contract.
    root = disk / "geozigzag_phase3b_runs"
    for pat in ("probe*/probe.json", "soil*/T*.json", "scaling/[0-9]*.json",
                "survey*/capture.json", "track*/T*/score.json"):
        for path in sorted(root.glob(pat)):
            data = read(path)
            yield dict(phase="3B", id=str(path.relative_to(root)), kind="auxiliary",
                       role="development", path=str(path.parent), scenario=str(path.relative_to(root)),
                       seed=data.get("seed", "unknown"), code_commit="unknown", status="archived",
                       rows=data.get("rows", ""), length_m=data.get("length_m", ""),
                       heading_deg=data.get("heading_deg", ""), pitches_m=data.get("pitches_m", ""),
                       views="unknown", poses="inspect_source", rgb_depth="unknown",
                       transforms="unknown", ground_truth="inspect_source",
                       reconstruction="unknown", longitudinal="unknown", navigation="unknown",
                       sensor="inspect_source", limitations="auxiliary_not_independent",
                       reuse="diagnostics_only", source=str(path))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--disk", type=Path, default=DISK)
    parser.add_argument("--private", type=Path, default=PRIVATE)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, extrasaction="raise", lineterminator="\n")
        writer.writeheader()
        writer.writerows(records(args.disk, args.private))


if __name__ == "__main__":
    main()
