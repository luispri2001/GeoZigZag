"""HTTP-friendly Phase 2 run discovery, local-metric geometry inspection, and re-planning helpers."""

from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from typing import Any

from .phase2_field_planner import plan_mission_from_geometry
from .phase2_georef import plan_geographic_mission_from_geometry

DEFAULT_PHASE2_RUNS_DIR = Path.home() / ".local/share/geozigzag/phase2/artifacts"

ALLOWED_ASSETS: dict[str, tuple[str, str]] = {
    "topdown_png": ("visualizations/topdown_reconstruction.png", "image/png"),
    "topdown_svg": ("visualizations/topdown_reconstruction.svg", "image/svg+xml"),
    "experimental_topdown_png": ("visualizations/topdown_experimental_mission.png", "image/png"),
    "experimental_topdown_svg": ("visualizations/topdown_experimental_mission.svg", "image/svg+xml"),
    "odometry_png": ("odometry/odometry_comparison.png", "image/png"),
    "gnss_trajectory_png": ("gnss/gnss_trajectory_comparison.png", "image/png"),
    "sample_rgbd_png": ("visualizations/sample_rgbd_panels.png", "image/png"),
    "report_md": ("FIELD_EVALUATION_REPORT.md", "text/markdown; charset=utf-8"),
}

_SAFE_RUN_ID_RE = re.compile(r"^[A-Za-z0-9._-]+$")


def _read_json_optional(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, json.JSONDecodeError):
        return None


def _downsample_xy(points: list[list[float]], limit: int) -> list[list[float]]:
    if len(points) <= limit or limit <= 0:
        return points
    step = max(1, math.ceil(len(points) / limit))
    return points[::step]


def _load_observation_xy(obs_path: Path, max_points: int = 2500) -> list[list[float]]:
    if not obs_path.is_file():
        return []
    pts: list[list[float]] = []
    try:
        with obs_path.open("r", encoding="utf-8") as stream:
            for line in stream:
                if not line.strip():
                    continue
                row = json.loads(line)
                for p in row.get("points_odom_xyz_m", []):
                    pts.append([float(p[0]), float(p[1])])
    except (OSError, json.JSONDecodeError, ValueError, TypeError):
        return []
    return _downsample_xy(pts, max_points)


def _scan_run_directories(runs_root: Path, max_depth: int = 4) -> dict[str, Path]:
    root = runs_root.expanduser()
    if not root.is_dir():
        return {}
    root_resolved = root.resolve()
    found: dict[str, Path] = {}
    used_ids: set[str] = set()

    def _walk(current: Path, depth: int) -> None:
        if depth > max_depth:
            return
        manifest_path = current / "manifest.json"
        if manifest_path.is_file():
            try:
                rel = current.resolve().relative_to(root_resolved)
            except ValueError:
                return
            raw_id = "__".join(rel.parts) if rel.parts else "root"
            safe_id = re.sub(r"[^A-Za-z0-9._-]+", "_", raw_id).strip("_") or "run"
            candidate_id = safe_id
            suffix = 2
            while candidate_id in used_ids:
                candidate_id = f"{safe_id}_{suffix}"
                suffix += 1
            used_ids.add(candidate_id)
            found[candidate_id] = current.resolve()
            return
        try:
            entries = sorted(current.iterdir(), key=lambda p: p.name)
        except OSError:
            return
        for entry in entries:
            if not entry.is_dir() or entry.is_symlink():
                continue
            _walk(entry, depth + 1)

    _walk(root_resolved, 0)
    return found


def _validate_run_id(run_id: str) -> str:
    if (
        not isinstance(run_id, str)
        or not run_id
        or "/" in run_id
        or "\\" in run_id
        or ".." in run_id
        or not _SAFE_RUN_ID_RE.match(run_id)
    ):
        raise ValueError("Invalid Phase 2 run_id.")
    return run_id


def _resolve_run_dir(runs_root: Path, run_id: str) -> Path:
    validated = _validate_run_id(run_id)
    runs = _scan_run_directories(runs_root)
    if validated not in runs:
        raise KeyError(f"Unknown Phase 2 run_id: {validated}")
    return runs[validated]


def discover_phase2_runs(runs_root: Path) -> list[dict[str, Any]]:
    """List valid Phase 2 artifact runs under ``runs_root``."""
    runs = _scan_run_directories(runs_root)
    items: list[tuple[int, str, dict[str, Any]]] = []
    for run_id, run_dir in runs.items():
        manifest = _read_json_optional(run_dir / "manifest.json")
        if not manifest:
            continue
        geom_path = run_dir / "planning" / "field_geometry.json"
        mission_path = run_dir / "planning" / "mission_candidate.json"
        assets = {
            key: (run_dir / rel_path).is_file()
            for key, (rel_path, _) in ALLOWED_ASSETS.items()
        }
        try:
            mtime_ns = (run_dir / "manifest.json").stat().st_mtime_ns
        except OSError:
            mtime_ns = 0
        geo_ref = manifest.get("geographic_reference") or {}
        param_sum_light = _read_json_optional(run_dir / "planning" / "parameter_summary.json")
        exp_comp_light = _read_json_optional(run_dir / "planning" / "experimental_parameter_completion.json")
        mc_light = _read_json_optional(mission_path) if mission_path.is_file() else None
        if isinstance(param_sum_light, dict) and "requires_operator_confirmation" in param_sum_light:
            req_confirm = bool(param_sum_light["requires_operator_confirmation"])
        elif isinstance(mc_light, dict) and "requires_operator_confirmation" in mc_light:
            req_confirm = bool(mc_light["requires_operator_confirmation"])
        elif isinstance(exp_comp_light, dict) and "requires_operator_confirmation" in exp_comp_light:
            req_confirm = bool(exp_comp_light["requires_operator_confirmation"])
        else:
            req_confirm = manifest.get("status") != "PLAN_READY_EXECUTION_DISABLED"
        summary = {
            "run_id": run_id,
            "task_id": manifest.get("task_id"),
            "pipeline_mode": manifest.get("pipeline_mode"),
            "status": manifest.get("status"),
            "source_rosbag": (manifest.get("source") or {}).get("rosbag"),
            "gnss_used": bool(manifest.get("gnss_used", False)),
            "localization_strategy": manifest.get("localization_strategy", "local_odom_only"),
            "selected_odom_source": manifest.get("selected_odom_source"),
            "source_arbitration_status": manifest.get("source_arbitration_status"),
            "geographic_aligned": bool(geo_ref.get("valid", False)),
            "has_gnss_quality": (run_dir / "gnss" / "gnss_quality.json").is_file(),
            "physical_robot_accessed": bool(manifest.get("physical_robot_accessed", False)),
            "requires_operator_confirmation": req_confirm,
            "has_geometry": geom_path.is_file(),
            "has_mission": mission_path.is_file(),
            "has_experimental_mission": (run_dir / "planning" / "experimental_mission_candidate.json").is_file(),
            "has_parameter_summary": (run_dir / "planning" / "parameter_summary.json").is_file(),
            "assets": assets,
        }
        items.append((mtime_ns, run_id, summary))
    items.sort(key=lambda row: (row[0], row[1]), reverse=True)
    return [row[2] for row in items]


def load_phase2_run(runs_root: Path, run_id: str) -> dict[str, Any]:
    """Load Phase 2 geometry, mission, odometry comparison, and summary data for ``run_id``."""
    run_dir = _resolve_run_dir(runs_root, run_id)
    manifest = _read_json_optional(run_dir / "manifest.json")
    if manifest is None:
        raise KeyError(f"Manifest unavailable for run_id: {run_id}")
    configuration = _read_json_optional(run_dir / "configuration.json")
    geometry_model = _read_json_optional(run_dir / "planning" / "field_geometry.json")
    mission_candidate = _read_json_optional(run_dir / "planning" / "mission_candidate.json")
    abstention_report = _read_json_optional(run_dir / "planning" / "abstention_report.json")
    if geometry_model is None and abstention_report is not None:
        maybe_geom = abstention_report.get("geometry_model")
        if isinstance(maybe_geom, dict):
            geometry_model = maybe_geom
    odometry_comparison = _read_json_optional(run_dir / "odometry" / "odometry_comparison.json")
    odom_recon_comparison = _read_json_optional(run_dir / "odometry" / "odom_reconstruction_comparison.json")
    frame_processing = _read_json_optional(run_dir / "reconstruction" / "frame_processing.json")
    parameter_summary = _read_json_optional(run_dir / "planning" / "parameter_summary.json")
    experimental_mission_candidate = _read_json_optional(run_dir / "planning" / "experimental_mission_candidate.json")
    experimental_parameter_completion = _read_json_optional(
        run_dir / "planning" / "experimental_parameter_completion.json"
    )
    experimental_mission_comparison = _read_json_optional(
        run_dir / "odometry" / "experimental_mission_comparison.json"
    )
    odometry_validity = _read_json_optional(run_dir / "odometry" / "odometry_validity.json")
    gnss_quality = _read_json_optional(run_dir / "gnss" / "gnss_quality.json")
    gnss_localization = _read_json_optional(run_dir / "gnss" / "gnss_localization.json")
    trajectory_enu_file = _read_json_optional(run_dir / "gnss" / "enu_trajectory.json")
    geographic_planner_request = _read_json_optional(run_dir / "planning" / "geographic_planner_request.json")
    geographic_planner_response = _read_json_optional(run_dir / "planning" / "geographic_planner_response.json")

    obs_jsonl_path = (
        run_dir / "gnss" / "enu_reconstruction" / "observations.jsonl"
        if bool(manifest.get("gnss_used", False))
        and (run_dir / "gnss" / "enu_reconstruction" / "observations.jsonl").is_file()
        else run_dir / "reconstruction" / "observations.jsonl"
    )
    fp_for_summary = (
        _read_json_optional(run_dir / "gnss" / "enu_reconstruction" / "frame_processing.json")
        if bool(manifest.get("gnss_used", False))
        else None
    ) or frame_processing

    observation_points_xy = _load_observation_xy(obs_jsonl_path)
    trajectory_xy: list[list[float]] = []
    frame_summary: dict[str, Any] = {}
    if fp_for_summary:
        frame_summary = {
            "odom_frame": fp_for_summary.get("odom_frame"),
            "segmentation_mode": fp_for_summary.get("segmentation_mode"),
            "counts": fp_for_summary.get("counts"),
            "endpoint_class_counts": fp_for_summary.get("endpoint_class_counts"),
        }
        for rec in fp_for_summary.get("frame_records", []):
            if rec.get("alignment_valid") is False:
                continue
            tr = rec.get("transform_translation_odom")
            if isinstance(tr, (list, tuple)) and len(tr) >= 2:
                trajectory_xy.append([float(tr[0]), float(tr[1])])
        trajectory_xy = _downsample_xy(trajectory_xy, 1000)

    trajectory_wgs84: list[list[float]] = []
    if trajectory_enu_file and isinstance(trajectory_enu_file.get("poses"), list):
        raw_wgs = [
            [float(p["lat_deg"]), float(p["lon_deg"])]
            for p in trajectory_enu_file["poses"]
            if "lat_deg" in p and "lon_deg" in p
        ]
        trajectory_wgs84 = _downsample_xy(raw_wgs, 1000)

    geographic_reference = (
        manifest.get("geographic_reference")
        or (gnss_localization or {}).get("geographic_reference")
        or (geometry_model or {}).get("geographic_reference")
        or {"valid": False, "reason": "no_usable_gnss"}
    )
    gnss_used_flag = bool(manifest.get("gnss_used", False))

    parameters_by_status = (
        (mission_candidate or {}).get("parameters_by_status")
        or (geometry_model or {}).get("parameters_by_status")
        or (abstention_report or {}).get("parameters_by_status")
        or {"detected": {}, "inferred": {}, "configured": {}}
    )
    available_assets = {
        key: f"/api/phase2/runs/{run_id}/asset/{key}"
        for key, (rel_path, _) in ALLOWED_ASSETS.items()
        if (run_dir / rel_path).is_file()
    }

    manual_confirmation_required = (
        (parameter_summary or {}).get("manual_confirmation_required")
        or (mission_candidate or {}).get("manual_confirmation_required")
        or (experimental_parameter_completion or {}).get("manual_confirmation_required")
        or (experimental_mission_candidate or {}).get("manual_confirmation_required")
        or []
    )
    requires_operator_confirmation = bool(
        (parameter_summary or {}).get(
            "requires_operator_confirmation",
            (mission_candidate or {}).get(
                "requires_operator_confirmation",
                bool(manual_confirmation_required) or manifest.get("status") != "PLAN_READY_EXECUTION_DISABLED",
            ),
        )
    )
    excluded_obstacle_structures = (
        (geometry_model or {}).get("excluded_obstacle_structures")
        or (parameter_summary or {}).get("excluded_obstacle_structures")
        or []
    )

    return {
        "run_id": run_id,
        "gnss_used": gnss_used_flag,
        "localization_strategy": manifest.get("localization_strategy", "local_odom_only"),
        "selected_odom_source": manifest.get("selected_odom_source"),
        "source_arbitration_status": manifest.get("source_arbitration_status"),
        "physical_robot_accessed": False,
        "execution_authorized": False,
        "manifest": manifest,
        "configuration": configuration,
        "geometry_model": geometry_model,
        "mission_candidate": mission_candidate,
        "abstention_report": abstention_report,
        "odometry_comparison": odometry_comparison,
        "odom_reconstruction_comparison": odom_recon_comparison,
        "frame_summary": frame_summary,
        "observation_points_xy": observation_points_xy,
        "trajectory_xy": trajectory_xy,
        "trajectory_wgs84": trajectory_wgs84,
        "gnss_quality": gnss_quality,
        "gnss_localization": gnss_localization,
        "source_arbitration": (gnss_localization or {}).get("source_arbitration"),
        "geographic_reference": geographic_reference,
        "geographic_planner_request": geographic_planner_request,
        "geographic_planner_response": geographic_planner_response,
        "parameters_by_status": parameters_by_status,
        "parameter_summary": parameter_summary,
        "manual_confirmation_required": manual_confirmation_required,
        "requires_operator_confirmation": requires_operator_confirmation,
        "excluded_obstacle_structures": excluded_obstacle_structures,
        "experimental_mission_candidate": experimental_mission_candidate,
        "experimental_parameter_completion": experimental_parameter_completion,
        "experimental_mission_comparison": experimental_mission_comparison,
        "odometry_validity": odometry_validity,
        "available_assets": available_assets,
    }


def resolve_run_asset(runs_root: Path, run_id: str, asset_key: str) -> tuple[Path, str]:
    """Resolve an allowlisted Phase 2 visual/report asset inside ``run_id`` safely."""
    if asset_key not in ALLOWED_ASSETS:
        raise KeyError(f"Unsupported Phase 2 asset key: {asset_key}")
    run_dir = _resolve_run_dir(runs_root, run_id).resolve(strict=True)
    rel_path, content_type = ALLOWED_ASSETS[asset_key]
    candidate = (run_dir / rel_path).resolve()
    if not candidate.is_relative_to(run_dir):
        raise ValueError("Resolved asset escapes the run directory.")
    if not candidate.is_file():
        raise FileNotFoundError(f"Asset {asset_key} is not present in run {run_id}.")
    return candidate, content_type


def replan_phase2_request(
    payload: dict[str, Any],
    *,
    runs_root: Path | None = None,
) -> dict[str, Any]:
    """Re-run local-metric GeoZigZag mission generation from a reconstructed Phase 2 model."""
    if not isinstance(payload, dict):
        raise ValueError("Expected a JSON object.")
    allowed = {"run_id", "geometry_model", "config", "overrides"}
    unknown = set(payload) - allowed
    if unknown:
        raise ValueError(f"Unsupported payload key(s): {sorted(unknown)}")

    geometry_model = payload.get("geometry_model")
    config = payload.get("config")
    run_id = payload.get("run_id")

    if run_id is not None:
        if runs_root is None:
            raise ValueError("No Phase 2 runs directory configured on server.")
        loaded = load_phase2_run(runs_root, str(run_id))
        if geometry_model is None:
            geometry_model = loaded.get("geometry_model")
        if config is None:
            config = loaded.get("configuration")

    if not isinstance(geometry_model, dict) or not geometry_model.get("walls"):
        raise ValueError(
            "A reconstructed geometry_model with valid crop walls is required for Phase 2 planning."
        )
    if config is None:
        config = {}
    if not isinstance(config, dict):
        raise ValueError("config must be a JSON object.")
    overrides = payload.get("overrides")

    result = plan_mission_from_geometry(geometry_model, config=config, overrides=overrides)
    geo_ref = geometry_model.get("geographic_reference") or geometry_model.get("geographic_alignment")
    gnss_used = False
    if result.get("status") == "PLANNED" and isinstance(geo_ref, dict) and geo_ref.get("valid"):
        geo_plan = plan_geographic_mission_from_geometry(geometry_model, result, geo_ref)
        if geo_plan.get("status") == "GEOGRAPHIC_PLANNED":
            gnss_used = True
            result["mission_candidate"].update(geo_plan["mission_geographic_fields"])
            result["geographic_planner_request"] = geo_plan["geographic_planner_request"]
            result["geographic_planner_response"] = geo_plan["geographic_planner_response"]
        else:
            result["geographic_planning_status"] = geo_plan
    return {
        "gnss_used": gnss_used,
        "physical_robot_accessed": False,
        "execution_authorized": False,
        **result,
    }
