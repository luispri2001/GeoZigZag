"""Blind, offline RGB-D reconstruction from a Phase 2.8 causal pose replay."""

from __future__ import annotations

import argparse
import copy
from dataclasses import replace
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import statistics
import sys
import time
from typing import Any


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CONFIG = Path(__file__).with_name("default_config.json")
MINIMUM_FREE_BYTES = 15 * 1024**3
POSE_MODES = ("imu", "ekf_rate", "ekf_heading")


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def normalize_boundary(value: Any) -> dict[str, Any]:
    """Validate the measured four-corner boundary supplied to planning only."""
    if not isinstance(value, dict):
        raise ValueError("Boundary input must be a JSON object.")
    if value.get("schema_version") != "1.0":
        raise ValueError("Boundary schema_version must be '1.0'.")
    if value.get("frame_id") != "odom":
        raise ValueError("Boundary frame_id must be Phase 2.8 initial-relative 'odom'.")
    if value.get("units") != "m":
        raise ValueError("Boundary units must be metres ('m').")
    if value.get("source") != "measured_four_corner_fixes":
        raise ValueError("Boundary source must identify four measured corner fixes.")
    corner_hash = value.get("corner_fixes_sha256")
    if not isinstance(corner_hash, str) or re.fullmatch(r"[0-9a-fA-F]{64}", corner_hash) is None:
        raise ValueError("Boundary corner_fixes_sha256 must be a 64-character SHA-256 digest.")
    vertices = value.get("vertices_xy_m")
    if not isinstance(vertices, list) or len(vertices) != 4:
        raise ValueError("Boundary must contain exactly four ordered corner vertices.")
    normalized: list[list[float]] = []
    for index, point in enumerate(vertices):
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError(f"Boundary vertex {index} must be an [x, y] pair.")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in point):
            raise ValueError(f"Boundary vertex {index} values must be finite numbers.")
        normalized.append([float(point[0]), float(point[1])])
    from shapely.geometry import Polygon

    polygon = Polygon(normalized)
    if not polygon.is_valid or polygon.area <= 1.0:
        raise ValueError("Boundary must be a valid polygon with area above 1 m².")
    return {
        "schema_version": "1.0",
        "frame_id": "odom",
        "units": "m",
        "source": "measured_four_corner_fixes",
        "corner_fixes_sha256": corner_hash.lower(),
        "vertices_xy_m": normalized,
        "area_m2": float(polygon.area),
    }


def rebase_frame(
    frame: dict[str, Any], *, origin_xy_m: tuple[float, float], origin_yaw_rad: float
) -> dict[str, Any]:
    """Express a Phase 2.8 frame in the common first-causal-pose local frame."""
    if not all(math.isfinite(v) for v in (*origin_xy_m, origin_yaw_rad)):
        raise ValueError("Rebase origin must be finite.")
    result = copy.deepcopy(frame)
    c, s = math.cos(origin_yaw_rad), math.sin(origin_yaw_rad)

    def transform_xy(point: Any) -> list[float]:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError("Local geometry point must be an [x, y] pair.")
        dx, dy = float(point[0]) - origin_xy_m[0], float(point[1]) - origin_xy_m[1]
        return [c * dx + s * dy, -s * dx + c * dy]

    pose = result.get("pose")
    if isinstance(pose, dict) and "x_m" in pose and "y_m" in pose:
        x, y = transform_xy([pose["x_m"], pose["y_m"]])
        pose["x_m"], pose["y_m"] = x, y

    for record in result.get("records", []):
        direction = float(record["direction_deg_local_odom"])
        direction = (direction + math.degrees(origin_yaw_rad)) % 180.0
        record["direction_deg_local_odom"] = direction
        for endpoint in record.get("endpoint_extrema", []):
            if "point_odom_xy" in endpoint:
                endpoint["point_odom_xy"] = transform_xy(endpoint["point_odom_xy"])
        for endpoint in record.get("endpoint_classifications", []):
            for key in ("odom_xyz_m", "outside_odom_xyz_m", "camera_odom_xyz_m"):
                point = endpoint.get(key)
                if isinstance(point, (list, tuple)) and len(point) >= 2:
                    xy = transform_xy(point[:2])
                    endpoint[key] = [*xy, *[float(v) for v in point[2:]]]

    points_by_observation: dict[str, list[tuple[float, float]]] = {}
    for observation in result.get("points", []):
        xyz = observation.get("points_odom_xyz_m", [])
        transformed = []
        xy_points = []
        for point in xyz:
            xy = transform_xy(point[:2])
            xy_points.append((xy[0], xy[1]))
            transformed.append([xy[0], xy[1], *[float(v) for v in point[2:]]])
        observation["points_odom_xyz_m"] = transformed
        points_by_observation[str(observation.get("observation_id", ""))] = xy_points

    for record in result.get("records", []):
        theta = math.radians(float(record["direction_deg_local_odom"]))
        nx, ny = math.cos(theta), -math.sin(theta)
        xy_points = points_by_observation.get(str(record.get("observation_id", "")), [])
        if xy_points:
            offsets = [x * nx + y * ny for x, y in xy_points]
            record["normal_offset_local_odom_m"] = float(statistics.median(offsets))
        elif record.get("endpoint_extrema"):
            offsets = [
                endpoint["point_odom_xy"][0] * nx + endpoint["point_odom_xy"][1] * ny
                for endpoint in record["endpoint_extrema"]
                if "point_odom_xy" in endpoint
            ]
            if offsets:
                record["normal_offset_local_odom_m"] = float(statistics.median(offsets))

    result["coordinate_frame"] = "odom"
    return result


def load_config(path: Path | str | None) -> dict[str, Any]:
    selected = Path(path).expanduser().resolve() if path else DEFAULT_CONFIG
    config = json.loads(selected.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("Survey config must be a JSON object.")
    if config.get("schema_version") != "geozigzag.phase3a.survey.v1":
        raise ValueError("Unsupported Phase 3A survey config schema.")
    if config.get("experiment", {}).get("pipeline_mode") != "field_survey":
        raise ValueError("Survey config must select the existing field_survey pipeline mode.")
    if config.get("execution", {}).get("enabled") is not False:
        raise ValueError("Survey replay must keep execution explicitly disabled.")
    reconstruction = config.get("reconstruction", {})
    if reconstruction.get("row_direction_deg") != "auto":
        raise ValueError("Survey row direction must be estimated automatically from observations.")
    if float(reconstruction.get("minimum_common_span_m", 0.0)) < 0.8:
        raise ValueError("Frozen Phase 2 common-support gate must remain at least 0.80 m.")
    if float(reconstruction.get("minimum_contiguous_common_span_m", 0.0)) < 0.8:
        raise ValueError("Frozen Phase 2 contiguous-support gate must remain at least 0.80 m.")
    reference_path = ROOT / "configs" / "phase2_wildboar2_survey.json"
    if reference_path.is_file():
        reference = json.loads(reference_path.read_text(encoding="utf-8"))
        if config.get("planner") != reference.get("planner"):
            raise ValueError("The Phase 3A B planner profile must equal the unchanged Phase 2 survey planner profile.")
    return config


def _sync_recon_runtime(recon_mod: Any, config: dict[str, Any]) -> None:
    """Propagate survey config onto an already-imported reconstruct_rgbd_bag module."""
    reconstruction = config["reconstruction"]
    segmentation = reconstruction["segmentation"]
    mode = str(segmentation["mode"]).strip().lower()
    if mode not in recon_mod.SUPPORTED_SEGMENTATION_MODES:
        raise ValueError(f"Unsupported segmentation mode: {mode}")
    recon_mod.SEGMENTATION_MODE = mode
    recon_mod.MAX_SEGMENTATION_POINTS = int(segmentation["max_points_per_frame"])
    recon_mod.HEIGHT_BAND_Z_MIN_M = float(segmentation["height_z_min_m"])
    recon_mod.HEIGHT_BAND_Z_MAX_M = float(segmentation["height_z_max_m"])
    recon_mod.DEPTH_RANGE_MIN_M = float(segmentation["depth_min_m"])
    recon_mod.DEPTH_RANGE_MAX_M = float(segmentation["depth_max_m"])
    recon_mod.RGBD_SYNC_TOLERANCE_NS = int(reconstruction["rgbd_sync_tolerance_ns"])
    recon_mod.CAMERA_INFO_TOLERANCE_NS = int(reconstruction["camera_info_tolerance_ns"])
    recon_mod.SOURCE_LABEL = os.environ["GEOZIGZAG_SOURCE_LABEL"]
    recon_mod.SOURCE_CLASSIFICATION = os.environ["GEOZIGZAG_SOURCE_CLASSIFICATION"]


def _write_json(path: Path, payload: Any) -> None:
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _frame_for_sample(rgbd_run, db, t, captures, static, dynamic, imu, sample, camera_transform):
    import numpy as np
    from geometry_msgs.msg import TransformStamped
    from scipy.spatial.transform import Rotation

    camera_translation = np.array([
        camera_transform.translation.x,
        camera_transform.translation.y,
        camera_transform.translation.z,
    ])
    camera_rotation = Rotation.from_matrix(rgbd_run.rotation(camera_transform))

    def project(_stamp, _body, original):
        yaw = Rotation.from_euler("z", sample.yaw)
        position = yaw.apply(camera_translation) + [sample.xy[0], sample.xy[1], 0.0]
        transformed = TransformStamped()
        transformed.header = original.header
        transformed.child_frame_id = original.child_frame_id
        for component, value in zip("xyz", position):
            setattr(transformed.transform.translation, component, float(value))
        for component, value in zip("xyzw", (yaw * camera_rotation).as_quat()):
            setattr(transformed.transform.rotation, component, float(value))
        return {"x_m": float(sample.xy[0]), "y_m": float(sample.xy[1])}, transformed

    return rgbd_run.frame(
        db,
        t,
        captures,
        static,
        dynamic,
        imu,
        required_edges=("odom->base_link",),
        projection_pose=project,
    )


def run_survey(
    bag_path: Path | str,
    output_path: Path | str,
    *,
    boundary_path: Path | str | None = None,
    config_path: Path | str | None = None,
) -> dict[str, Any]:
    """Replay a sensor-only simulated rosbag and emit blind estimates and plans."""
    bag = Path(bag_path).expanduser().resolve()
    output = Path(output_path).expanduser().resolve()
    config = load_config(config_path)
    boundary = None
    if boundary_path is not None:
        boundary = normalize_boundary(json.loads(Path(boundary_path).expanduser().read_text(encoding="utf-8")))
    if not bag.is_dir():
        raise ValueError("Bag input must be a rosbag2 directory.")
    if output.exists():
        raise FileExistsError(f"Refusing to reuse existing output directory: {output}")
    if shutil.disk_usage(output.parent).free < MINIMUM_FREE_BYTES:
        raise RuntimeError("The 15 GiB Phase 3A disk reserve would be breached.")
    database_files = sorted(bag.glob("*.db3"))
    if len(database_files) != 1:
        raise ValueError("Expected exactly one immutable rosbag2 SQLite file.")

    output.mkdir(parents=True, exist_ok=False)
    manifest: dict[str, Any] = {
        "schema_version": "geozigzag.phase3a.survey-result.v1",
        "status": "running",
        "input_kind": "simulated_sensor_bag",
        "input_sha256": sha256_file(database_files[0]),
        "input_bytes": database_files[0].stat().st_size,
        "boundary_sha256": boundary.get("corner_fixes_sha256") if boundary else None,
        "execution_enabled": False,
        "reconstruction_ground_truth_access": False,
        "pose_source": "phase28_causal_wheel_imu",
        "pose_frame": "odom",
        "pose_origin_policy": "first_causal_wheel_imu_state",
        "pose_modes": list(POSE_MODES),
        "config": config,
        "started_wall_time_s": time.time(),
    }
    _write_json(output / "manifest.json", manifest)
    old_cwd = Path.cwd()
    sys.path.insert(0, str(ROOT))
    os.chdir(ROOT)
    try:
        import cv2
        import numpy as np
        cv2.setNumThreads(1)
        os.environ["OPENBLAS_NUM_THREADS"] = "1"
        os.environ["OMP_NUM_THREADS"] = "1"
        segmentation = config["reconstruction"]["segmentation"]
        os.environ["GEOZIGZAG_SEGMENTATION_MODE"] = str(segmentation["mode"])
        os.environ["GEOZIGZAG_MAX_SEGMENTATION_POINTS"] = str(int(segmentation["max_points_per_frame"]))
        os.environ["GEOZIGZAG_HEIGHT_BAND_Z_MIN_M"] = str(float(segmentation["height_z_min_m"]))
        os.environ["GEOZIGZAG_HEIGHT_BAND_Z_MAX_M"] = str(float(segmentation["height_z_max_m"]))
        os.environ["GEOZIGZAG_DEPTH_RANGE_MIN_M"] = str(float(segmentation["depth_min_m"]))
        os.environ["GEOZIGZAG_DEPTH_RANGE_MAX_M"] = str(float(segmentation["depth_max_m"]))
        os.environ["GEOZIGZAG_RGBD_SYNC_TOLERANCE_NS"] = str(int(config["reconstruction"]["rgbd_sync_tolerance_ns"]))
        os.environ["GEOZIGZAG_CAMERA_INFO_TOLERANCE_NS"] = str(int(config["reconstruction"]["camera_info_tolerance_ns"]))
        os.environ["GEOZIGZAG_SOURCE_LABEL"] = "phase3a_blind_simulated_sensor_bag"
        os.environ["GEOZIGZAG_SOURCE_CLASSIFICATION"] = "simulated RGB-D sensor replay; no simulator truth used"
        from experiments.phase23_minimum_acquisition import run as rgbd_run
        _sync_recon_runtime(rgbd_run.recon, config)
        from experiments.phase26 import session
        from experiments.phase28.localize import estimate as estimate_poses
        from experiments.phase28.localize import at as causal_pose_at
        from experiments.phase28.replay import heading
        from experiments.phase29.guidance import guidance
        from geozigzag.phase2_field_planner import estimate_field_geometry, plan_mission_from_geometry
        from rclpy.time import Time

        health = session.inspect(bag)
        if health.get("source") != "simulation":
            raise ValueError("Only bags with the established /wildboar_sim sensor namespace are accepted.")
        if health.get("issues"):
            manifest["bag_warnings"] = list(health["issues"])
        required = ("rgb", "depth", "rgb_info", "depth_info", "imu", "odom", "tf", "tf_static")
        topics = health.get("topics", {})
        absent = [role for role in required if role not in topics]
        if absent:
            raise ValueError(f"Sensor-only bag is missing required channels: {absent}")
        manifest["topic_names"] = {key: topics[key] for key in required}
        manifest["bag_health"] = {
            "source": health.get("source"),
            "issues": list(health.get("issues", [])),
            "streams": health.get("streams", {}),
            "paired_rgbd_calibration_frames": health.get("paired"),
            "body_tf_overlap": health.get("body_tf_overlap"),
        }

        with sqlite3.connect(database_files[0].as_uri() + "?mode=ro", uri=True) as db:
            captures, static, dynamic, imu = rgbd_run.build_index(db, topics, ("odom", "base_link"))
            stamp_sets = [set(captures[key]) for key in ("rgb", "depth", "rgb_info", "depth_info")]
            paired_stamps = sorted(set.intersection(*stamp_sets)) if stamp_sets else []
            if not paired_stamps:
                raise ValueError("Bag contains no exact RGB, depth and calibration timestamp quadruples.")
            if not static or any(len(entries) != 1 for entries in static.values()):
                raise ValueError("A single static calibration epoch is required")
            first_stamp = next((t for t in paired_stamps if all(
                rgbd_run.earlier(entries, t, max(captures[k][t][1] for k in ("rgb", "depth")))
                for entries in static.values())), None)
            if first_stamp is None:
                raise ValueError("No paired exposure with causal static transforms")
            manifest["first_static_ready_ns"] = first_stamp
            first_receive = max(captures[key][first_stamp][1] for key in ("rgb", "depth"))
            from tf2_ros import Buffer
            mount_buffer = Buffer()
            for entries in static.values():
                item = rgbd_run.earlier(entries, first_stamp, first_receive)
                if item:
                    mount_buffer.set_transform_static(item[2], "recorded-mount")
            imu_mount = rgbd_run.rotation(
                mount_buffer.lookup_transform("base_link", "imu_link", Time()).transform
            )
            states = estimate_poses(db, topics["odom"], imu, imu_mount)
            absent_modes = [mode for mode in POSE_MODES if not states.get(mode)]
            if absent_modes:
                raise ValueError(f"Phase 2.8 causal pose estimator produced no states for {absent_modes}.")
            origin = states["imu"][0]
            origin_xy = (float(origin.xy[0]), float(origin.xy[1]))
            origin_yaw = float(origin.yaw)
            state_indices = {mode: [sample.stamp for sample in states[mode]] for mode in POSE_MODES}
            camera_transform = mount_buffer.lookup_transform(
                "base_link", "zed_camera_depth_optical_frame", Time()
            ).transform
            manifest["camera_mount_translation_m"] = [
                camera_transform.translation.x,
                camera_transform.translation.y,
                camera_transform.translation.z,
            ]
            manifest["imu_mount_rotation_matrix"] = imu_mount.tolist()
            counters = {mode: {} for mode in POSE_MODES}
            mode_files = {}
            for mode in POSE_MODES:
                path = output / f"frames_{mode}.jsonl"
                mode_files[mode] = path
                with path.open("w", encoding="utf-8") as stream:
                    for stamp in paired_stamps:
                        receipt = max(captures[key][stamp][1] for key in ("rgb", "depth"))
                        sample = causal_pose_at(states[mode], state_indices[mode], stamp, receipt)
                        if sample is None or stamp < first_stamp:
                            frame = {"stamp_ns": stamp, "status": "causal_pose_unavailable", "records": [], "points": [], "pose": None}
                        else:
                            try:
                                # Transform the body before projection. Preserve immutable
                                # camera/endpoint evidence in its original derived frame.
                                dx, dy = sample.xy[0]-origin_xy[0], sample.xy[1]-origin_xy[1]
                                c, s = math.cos(origin_yaw), math.sin(origin_yaw)
                                sample = replace(sample, xy=(c*dx+s*dy, -s*dx+c*dy),
                                                 yaw=sample.yaw-origin_yaw)
                                frame = _frame_for_sample(
                                    rgbd_run, db, stamp, captures, static, dynamic, imu, sample, camera_transform
                                )
                            except Exception as exc:
                                frame = {"stamp_ns": stamp, "status": "rgbd_processing_error", "error": f"{type(exc).__name__}: {exc}", "records": [], "points": [], "pose": None}
                            if frame.get("status") != "processed":
                                # A rejected frame must not retain an unselected TF pose.
                                frame["pose"] = None
                                frame["records"] = []
                                frame["points"] = []
                        status = str(frame.get("status", "unknown"))
                        counters[mode][status] = counters[mode].get(status, 0) + 1
                        stream.write(json.dumps(frame, allow_nan=False) + "\n")

        summary: dict[str, Any] = {
            "schema_version": "geozigzag.phase3a.survey-candidates.v1",
            "origin": {
                "frame_id": "odom",
                "units": "m",
                "stamp_ns": int(origin.stamp),
                "x_m": origin_xy[0],
                "y_m": origin_xy[1],
                "yaw_rad": origin_yaw,
                "method": "first causal Phase 2.8 wheel and IMU state",
            },
            "pair_count": len(paired_stamps),
            "boundary_was_estimator_input": False,
            "boundary_source": "measured_four_corner_fixes" if boundary else None,
            "candidates": {},
        }
        for mode, frame_path in mode_files.items():
            frames = [json.loads(line) for line in frame_path.read_text(encoding="utf-8").splitlines()]
            good = [frame for frame in frames if frame.get("status") == "processed"]
            records = [record for frame in good for record in frame.get("records", [])]
            poses = [
                {"timestamp_ns": int(frame["stamp_ns"]), **frame["pose"]}
                for frame in good
                if frame.get("pose") is not None
            ]
            observation_path = output / f"observations_{mode}.jsonl"
            with observation_path.open("w", encoding="utf-8") as stream:
                for frame in good:
                    for observation in frame.get("points", []):
                        stream.write(json.dumps(observation, allow_nan=False) + "\n")
            fit = estimate_field_geometry(
                {"observation_records": records, "odom_frame": "odom"},
                config=config,
                observations_jsonl=observation_path,
                odom_poses=poses,
            )
            candidate: dict[str, Any] = {
                "pose_mode": mode,
                "frame_status_counts": counters[mode],
                "valid_frame_count": len(good),
                "observation_count": len(records),
                "geometry": fit,
                "guidance": guidance({"geometry": fit}, config),
                "planner": None,
            }
            if boundary is not None and fit.get("status") == "GEOMETRY_READY":
                candidate["planner"] = plan_mission_from_geometry(
                    fit["geometry_model"],
                    config=config,
                    field_boundary_xy=boundary["vertices_xy_m"],
                )
            elif boundary is None:
                candidate["planner_status"] = "WITHHELD_MISSING_MEASURED_BOUNDARY"
            else:
                candidate["planner_status"] = "WITHHELD_RECONSTRUCTION_ABSTAINED"
            summary["candidates"][mode] = candidate
            _write_json(output / f"candidate_{mode}.json", candidate)

        manifest.update(
            status="complete",
            pair_count=len(paired_stamps),
            first_pair_stamp_ns=paired_stamps[0],
            last_pair_stamp_ns=paired_stamps[-1],
            frame_status_counts=counters,
            output_bytes=sum(path.stat().st_size for path in output.iterdir() if path.is_file()),
            finished_wall_time_s=time.time(),
        )
        _write_json(output / "candidates.json", summary)
        _write_json(output / "manifest.json", manifest)
        return summary
    except Exception as exc:
        manifest.update(status="failed", failure=f"{type(exc).__name__}: {exc}", finished_wall_time_s=time.time())
        _write_json(output / "manifest.json", manifest)
        raise
    finally:
        os.chdir(old_cwd)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path, help="Read-only ROS 2 simulation bag directory")
    parser.add_argument("--out", required=True, type=Path, help="New output directory")
    parser.add_argument("--boundary", type=Path, help="Optional four-corner measured boundary JSON")
    parser.add_argument("--config", type=Path, help="Optional sensor-only survey config JSON")
    args = parser.parse_args(argv)
    try:
        result = run_survey(args.bag, args.out, boundary_path=args.boundary, config_path=args.config)
    except Exception as exc:
        print(f"Phase 3A survey failed closed: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
    print(json.dumps({"status": "complete", "out": str(args.out.resolve()), "candidate_status": {key: value["geometry"].get("status") for key, value in result["candidates"].items()}}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
