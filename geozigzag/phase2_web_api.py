"""HTTP-friendly Phase 2 run discovery, local-metric geometry inspection, and re-planning helpers."""

from __future__ import annotations

import json
import math
import os
import re
import statistics
from copy import deepcopy
from pathlib import Path
from typing import Any

from .field_survey.geography import enu_to_wgs84, point_from_row_coordinates, row_basis, wgs84_to_enu
from .phase2_contracts import parameter_record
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
MANDATORY_REVIEW_PARAMETERS = (
    "row_direction_deg",
    "row_spacing_m",
    "lane_count",
    "row_length_m",
    "row_anchor_xy_odom_m",
    "headland_m",
)
_REVIEW_PARAMETER_UNITS = {
    "row_direction_deg": "deg",
    "row_spacing_m": "m",
    "lane_count": "count",
    "row_length_m": "m",
    "row_anchor_xy_odom_m": "m",
    "headland_m": "m",
}
_KNOWN_PROVENANCE = {"detected", "inferred", "missing", "assumed", "manual", "configured"}


class ParameterReviewError(ValueError):
    """A blocked Phase 2 parameter review with field-level diagnostics."""

    def __init__(self, message: str, details: dict[str, Any]) -> None:
        super().__init__(message)
        self.details = details


def _is_finite_number(value: Any) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(float(value))
    )


def _same_value(left: Any, right: Any) -> bool:
    if isinstance(left, (list, tuple)) and isinstance(right, (list, tuple)):
        return len(left) == len(right) and all(_same_value(a, b) for a, b in zip(left, right))
    if _is_finite_number(left) and _is_finite_number(right):
        return math.isclose(float(left), float(right), rel_tol=0.0, abs_tol=1e-9)
    return left == right


def validate_parameter_review(
    parameter_summary: dict[str, Any],
    review: dict[str, Any],
) -> dict[str, Any]:
    """Validate operator values against immutable automatic estimates and provenance."""
    if not isinstance(parameter_summary, dict) or not isinstance(parameter_summary.get("parameters"), dict):
        raise ParameterReviewError(
            "The selected run has no valid parameter_summary.",
            {"status": "BLOCKED", "blocking_parameters": list(MANDATORY_REVIEW_PARAMETERS), "issues": {}},
        )
    if not isinstance(review, dict) or set(review) - {"parameters", "confirmations"} or not isinstance(review.get("parameters"), dict):
        raise ParameterReviewError(
            "parameter_review must contain a parameters object and optional confirmations.",
            {"status": "BLOCKED", "blocking_parameters": ["parameter_review"], "issues": {"parameter_review": ["invalid_shape"]}},
        )

    records = parameter_summary["parameters"]
    supplied = review["parameters"]
    issues: dict[str, list[str]] = {}
    normalized: dict[str, dict[str, Any]] = {}
    for unknown in sorted(set(supplied) - set(MANDATORY_REVIEW_PARAMETERS)):
        issues.setdefault(str(unknown), []).append("unsupported_parameter")

    required = list(dict.fromkeys(
        item["item"] for item in parameter_summary.get("manual_confirmation_required", [])
        if isinstance(item, dict) and isinstance(item.get("item"), str)
    ))
    confirmations = review.get("confirmations", {})
    if not isinstance(confirmations, dict) or any(
        name not in required or name in MANDATORY_REVIEW_PARAMETERS or not isinstance(value, bool)
        for name, value in confirmations.items()
    ):
        issues["confirmations"] = ["unsupported_confirmation"]
        confirmations = {}
    confirmed_items = []
    for name in required:
        entry = supplied.get(name) if name in MANDATORY_REVIEW_PARAMETERS else None
        confirmed = entry.get("confirmed") if isinstance(entry, dict) else confirmations.get(name)
        if confirmed is True:
            confirmed_items.append(name)
        else:
            issues[name] = ["operator_confirmation_required"]

    frame = parameter_summary.get("coordinate_frame", "odom")
    for name in MANDATORY_REVIEW_PARAMETERS:
        canonical = records.get(name)
        entry = supplied.get(name)
        field_issues: list[str] = []
        if not isinstance(canonical, dict) or canonical.get("mandatory") is not True:
            field_issues.append("missing_mandatory_contract")
        if not isinstance(entry, dict):
            entry = {}
            field_issues.append("missing_value")
        elif set(entry) - {"value", "confirmed"}:
            field_issues.append("unsupported_entry_field")

        value = entry.get("value")
        confirmed = entry.get("confirmed", False)
        if not isinstance(confirmed, bool):
            field_issues.append("confirmation_must_be_boolean")
            confirmed = False
        if value is None:
            field_issues.append("missing_value")
        elif name == "row_anchor_xy_odom_m":
            if not isinstance(value, (list, tuple)) or len(value) != 2 or not all(_is_finite_number(v) for v in value):
                field_issues.append("expected_two_finite_odom_coordinates")
            else:
                value = [float(value[0]), float(value[1])]
        elif name == "lane_count":
            if not _is_finite_number(value) or int(value) != float(value) or not 1 <= int(value) <= 1000:
                field_issues.append("expected_integer_between_1_and_1000")
            else:
                value = int(value)
        elif name == "row_direction_deg":
            if not _is_finite_number(value) or not 0.0 <= float(value) < 180.0:
                field_issues.append("expected_bearing_in_[0,180)_degrees")
            else:
                value = float(value)
        elif name == "row_spacing_m":
            if not _is_finite_number(value) or not 0.1 <= float(value) <= 1000.0:
                field_issues.append("expected_spacing_between_0.1_and_1000_metres")
            else:
                value = float(value)
        elif name == "row_length_m":
            if not _is_finite_number(value) or not 0.1 <= float(value) <= 10000.0:
                field_issues.append("expected_length_between_0.1_and_10000_metres")
            else:
                value = float(value)
        elif name == "headland_m":
            if not _is_finite_number(value) or not 0.0 <= float(value) <= 1000.0:
                field_issues.append("expected_headland_between_0_and_1000_metres")
            else:
                value = float(value)

        if isinstance(canonical, dict):
            if canonical.get("units") != _REVIEW_PARAMETER_UNITS[name]:
                field_issues.append("contract_units_mismatch")
            if frame not in {"odom", "local_enu"} or canonical.get("coordinate_frame") != frame:
                field_issues.append("coordinate_frame_mismatch")
            automatic_provenance = canonical.get("automatic_provenance") or canonical.get("final_provenance")
            final_provenance = canonical.get("final_provenance") or automatic_provenance
            if automatic_provenance not in _KNOWN_PROVENANCE or final_provenance not in _KNOWN_PROVENANCE:
                field_issues.append("unknown_backend_provenance")
            validation_status = str(canonical.get("validation_status", ""))
            requires_confirmation = final_provenance in {"assumed", "missing"} or (
                final_provenance in {"detected", "inferred"}
                and validation_status not in {"passed_automatic_acceptance", "operator_confirmed"}
            )
            changed = not _same_value(value, canonical.get("final_value"))
            if (requires_confirmation or changed) and not confirmed:
                field_issues.append("operator_confirmation_required")

            review_confirmation = requires_confirmation or changed or name in required
            final_value = value if not any(issue.startswith("expected_") for issue in field_issues) and value is not None else None
            final_source = "manual" if changed or requires_confirmation or final_provenance == "manual" else final_provenance
            normalized[name] = {
                "value": final_value,
                "units": canonical.get("units"),
                "coordinate_frame": canonical.get("coordinate_frame"),
                "automatic_estimate": canonical.get("automatic_estimate"),
                "automatic_provenance": automatic_provenance,
                "automatic_uncertainty": canonical.get("automatic_uncertainty"),
                "automatic_source": canonical.get("automatic_source"),
                "original_final_value": canonical.get("final_value"),
                "original_final_provenance": canonical.get("final_provenance"),
                "final_provenance": final_source,
                "confirmed_by_operator": bool(confirmed and review_confirmation),
                "confirmation_required": review_confirmation,
                "original_validation_status": validation_status,
                "validation_status": "operator_confirmed" if review_confirmation and confirmed else validation_status,
                "notes": canonical.get("notes"),
                "assumption_record": canonical.get("assumption_record"),
            }
        if field_issues:
            issues[name] = field_issues

    blocking = list(dict.fromkeys([name for name in MANDATORY_REVIEW_PARAMETERS if name in issues] + [name for name in issues if name not in MANDATORY_REVIEW_PARAMETERS]))
    if blocking:
        detail = {"status": "BLOCKED", "blocking_parameters": blocking, "issues": issues, "parameters": normalized}
        raise ParameterReviewError(
            "Parameter review is incomplete or invalid: " + ", ".join(blocking),
            detail,
        )
    return {"status": "READY", "blocking_parameters": [], "issues": {},
            "parameters": normalized, "confirmed_items": confirmed_items}


def _project_wall_extent(geometry_model: dict[str, Any], direction_deg: float) -> tuple[float, float]:
    theta = math.radians(direction_deg)
    along = (math.sin(theta), math.cos(theta))
    projections = []
    for wall in geometry_model.get("walls", []):
        for point in wall.get("endpoints_xy_odom_m", []):
            if isinstance(point, (list, tuple)) and len(point) >= 2 and all(_is_finite_number(v) for v in point[:2]):
                projections.append(float(point[0]) * along[0] + float(point[1]) * along[1])
    if not projections:
        raise ParameterReviewError(
            "The selected run has no wall endpoints to bound row length.",
            {"status": "BLOCKED", "blocking_parameters": ["row_length_m"], "issues": {"row_length_m": ["wall_extent_unavailable"]}},
        )
    return min(projections), max(projections)


def _apply_parameter_review_to_geometry(
    geometry_model: dict[str, Any],
    parameter_review: dict[str, Any],
    *,
    field_extent_reviewed: bool = False,
) -> dict[str, Any]:
    geometry = deepcopy(geometry_model)
    params = parameter_review["parameters"]
    original_direction = float(geometry.get("row_direction_deg", params["row_direction_deg"]["value"]))
    direction = float(params["row_direction_deg"]["value"])
    current_extent = geometry.get("common_longitudinal_extent_m")
    if direction != original_direction:
        if geometry.get("fragmented_longitudinal_coverage") and not field_extent_reviewed:
            raise ParameterReviewError(
                "Changing direction on fragmented observations requires a manually defined field.",
                {"status": "BLOCKED", "blocking_parameters": ["row_direction_deg"],
                 "issues": {"row_direction_deg": ["fragmented_coverage_requires_original_direction"]}},
            )
        along, normal = row_basis(direction)
        for wall in geometry.get("walls", []):
            endpoints = wall["endpoints_xy_odom_m"]
            if field_extent_reviewed and geometry.get("fragmented_longitudinal_coverage") and wall.get("observed_coverage_intervals_m"):
                wall["observed_segments_xy"] = [
                    [list(point_from_row_coordinates(s, wall["offset_m"], original_direction)) for s in interval]
                    for interval in wall["observed_coverage_intervals_m"]
                ]
            wall["s_interval_m"] = sorted(x * along[0] + y * along[1] for x, y in endpoints)
            wall["offset_m"] = statistics.mean(x * normal[0] + y * normal[1] for x, y in endpoints)
    if field_extent_reviewed:
        along, _ = row_basis(direction)
        x, y = params["row_anchor_xy_odom_m"]["value"]
        extent_midpoint = x * along[0] + y * along[1]
        geometry["endpoints_all_observed"] = False
    else:
        if direction != original_direction or not isinstance(current_extent, (list, tuple)) or len(current_extent) != 2:
            current_extent = _project_wall_extent(geometry, direction)
        extent_midpoint = (float(current_extent[0]) + float(current_extent[1])) / 2.0
    row_length = float(params["row_length_m"]["value"])

    geometry["row_direction_deg"] = direction
    geometry["row_spacing_m"] = float(params["row_spacing_m"]["value"])
    geometry["lane_count"] = int(params["lane_count"]["value"])
    geometry["row_anchor_xy_odom_m"] = list(params["row_anchor_xy_odom_m"]["value"])
    geometry["common_longitudinal_extent_m"] = [extent_midpoint - row_length / 2.0, extent_midpoint + row_length / 2.0]

    groups = geometry.get("parameters_by_status")
    if isinstance(groups, dict):
        groups = deepcopy(groups)
        for name in ("row_direction_deg", "row_spacing_m", "lane_count", "row_length_m"):
            for status in ("detected", "inferred", "configured"):
                if isinstance(groups.get(status), dict):
                    groups[status].pop(name, None)
            reviewed = params[name]
            value = reviewed["value"]
            final_status = reviewed["final_provenance"]
            if final_status == "manual":
                groups.setdefault("configured", {})[name] = parameter_record(value, "configured", "web_parameter_review")
            elif final_status in {"detected", "inferred", "configured"}:
                groups.setdefault(final_status, {})[name] = parameter_record(
                    value,
                    final_status,
                    str(reviewed.get("automatic_source") or "parameter_summary"),
                    uncertainty=reviewed.get("automatic_uncertainty") if _is_finite_number(reviewed.get("automatic_uncertainty")) else None,
                )
        geometry["parameters_by_status"] = groups
    return geometry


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


def _source_integrity_failed(manifest: dict[str, Any]) -> bool:
    return manifest.get("stages", {}).get("source_integrity", {}).get("status") == "FAIL"


def _require_verified_run_source(manifest: dict[str, Any]) -> None:
    if _source_integrity_failed(manifest):
        raise ValueError("The source rosbag changed during processing. Its planning outputs are unavailable.")


def discover_phase2_runs(runs_root: Path) -> list[dict[str, Any]]:
    """List valid Phase 2 artifact runs under ``runs_root``."""
    runs = _scan_run_directories(runs_root)
    items: list[tuple[int, str, dict[str, Any]]] = []
    for run_id, run_dir in runs.items():
        manifest = _read_json_optional(run_dir / "manifest.json")
        if not manifest:
            continue
        available = not _source_integrity_failed(manifest)
        geom_path = run_dir / "planning" / "field_geometry.json"
        mission_path = run_dir / "planning" / "mission_candidate.json"
        assets = {
            key: available and (run_dir / rel_path).is_file()
            for key, (rel_path, _) in ALLOWED_ASSETS.items()
        }
        try:
            mtime_ns = (run_dir / "manifest.json").stat().st_mtime_ns
        except OSError:
            mtime_ns = 0
        geo_ref = manifest.get("geographic_reference") or {}
        param_sum_light = _read_json_optional(run_dir / "planning" / "parameter_summary.json") if available else None
        exp_comp_light = _read_json_optional(run_dir / "planning" / "experimental_parameter_completion.json") if available else None
        mc_light = _read_json_optional(mission_path) if available and mission_path.is_file() else None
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
            "has_gnss_quality": available and (run_dir / "gnss" / "gnss_quality.json").is_file(),
            "physical_robot_accessed": bool(manifest.get("physical_robot_accessed", False)),
            "requires_operator_confirmation": req_confirm,
            "has_geometry": available and geom_path.is_file(),
            "has_mission": available and mission_path.is_file(),
            "has_experimental_mission": available and (run_dir / "planning" / "experimental_mission_candidate.json").is_file(),
            "has_parameter_summary": available and (run_dir / "planning" / "parameter_summary.json").is_file(),
            "assets": assets,
        }
        items.append((mtime_ns, run_id, summary))
    items.sort(key=lambda row: (row[0], row[1]), reverse=True)
    return [row[2] for row in items]


def _observed_extent(model: dict[str, Any], reference: dict[str, Any]) -> tuple[list, list]:
    """Project the stored common RGB-D intervals between the outer accepted walls."""
    offsets = [wall.get("offset_m") for wall in model.get("walls", [])]
    if len(offsets) < 2 or not all(_is_finite_number(value) for value in offsets):
        return [], []
    direction = model.get("row_direction_deg")
    if not _is_finite_number(direction):
        return [], []
    left, right = min(offsets), max(offsets)
    polygons = []
    for interval in model.get("common_observed_coverage_intervals_m") or []:
        if not isinstance(interval, (list, tuple)) or len(interval) != 2:
            continue
        lo, hi = interval
        if _is_finite_number(lo) and _is_finite_number(hi) and lo < hi:
            corners = ((lo, left), (hi, left), (hi, right), (lo, right))
            polygons.append([point_from_row_coordinates(s, n, direction) for s, n in corners])
    origin = reference.get("origin_wgs84")
    geo_polygons = []
    if polygons and model.get("coordinate_frame") == "local_enu" and reference.get("valid") is True:
        try:
            geo_polygons = [[enu_to_wgs84(point, origin) for point in polygon] for polygon in polygons]
        except (TypeError, ValueError):
            pass
    return polygons, geo_polygons


def load_phase2_run(runs_root: Path, run_id: str) -> dict[str, Any]:
    """Load Phase 2 geometry, mission, odometry comparison, and summary data for ``run_id``."""
    run_dir = _resolve_run_dir(runs_root, run_id)
    manifest = _read_json_optional(run_dir / "manifest.json")
    if manifest is None:
        raise KeyError(f"Manifest unavailable for run_id: {run_id}")
    _require_verified_run_source(manifest)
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

    observed_extent_xy, observed_extent_wgs84 = _observed_extent(
        geometry_model or {}, geographic_reference if gnss_used_flag else {},
    )
    saved_boundary = (geographic_planner_request or {}).get("vertices")
    saved_boundary_xy = (
        (abstention_report or {}).get("planner_request") or {}
    ).get("vertices_xy") or (mission_candidate or {}).get("polygon_xy_odom_m")
    if not saved_boundary and gnss_used_flag and geographic_reference.get("valid") is True:
        planner_request = (abstention_report or {}).get("planner_request") or {}
        if planner_request.get("frame_id") == "local_enu":
            try:
                saved_boundary = [
                    enu_to_wgs84(point, geographic_reference.get("origin_wgs84"))
                    for point in planner_request.get("vertices_xy", [])
                ]
            except ValueError:
                saved_boundary = None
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
        "excluded_obstacle_structures_wgs84": (geometry_model or {}).get("excluded_obstacle_structures_wgs84", []),
        "observed_extent_xy": observed_extent_xy,
        "observed_extent_wgs84": observed_extent_wgs84,
        "field_boundary_wgs84": saved_boundary,
        "field_boundary_xy_m": saved_boundary_xy,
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
    _require_verified_run_source(_read_json_optional(run_dir / "manifest.json") or {})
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
    allowed = {
        "run_id", "geometry_model", "config", "overrides", "parameter_review",
        "local_geometry_confirmed", "field_extent_reviewed", "field_boundary_wgs84", "field_boundary_xy_m",
    }
    unknown = set(payload) - allowed
    if unknown:
        raise ValueError(f"Unsupported payload key(s): {sorted(unknown)}")

    geometry_model = payload.get("geometry_model")
    config = payload.get("config")
    run_id = payload.get("run_id")
    parameter_summary = None
    field_extent_reviewed = payload.get("field_extent_reviewed", False)
    if not isinstance(field_extent_reviewed, bool) or (
        field_extent_reviewed and (run_id is None or "parameter_review" not in payload)
    ):
        raise ValueError("Confirming a field extent requires a saved run and a parameter review.")
    local_review = payload.get("local_geometry_confirmed", False)
    if not isinstance(local_review, bool) or (local_review and (run_id is not None or "parameter_review" in payload)):
        raise ValueError("Local geometry confirmation applies only to a standalone geometry request.")
    if local_review and isinstance(geometry_model, dict):
        geometry_model = {
            key: value for key, value in geometry_model.items()
            if key not in {"geographic_reference", "geographic_alignment"}
        }

    if run_id is not None:
        if runs_root is None:
            raise ValueError("No Phase 2 runs directory configured on server.")
        loaded = load_phase2_run(runs_root, str(run_id))
        parameter_summary = loaded.get("parameter_summary")
        if geometry_model is None:
            geometry_model = loaded.get("geometry_model")
        if config is None:
            config = loaded.get("configuration")

    parameter_review = None
    overrides = payload.get("overrides")
    if "parameter_review" in payload:
        if run_id is None or parameter_summary is None:
            raise ParameterReviewError(
                "parameter_review requires a saved Phase 2 run with parameter_summary.",
                {"status": "BLOCKED", "blocking_parameters": list(MANDATORY_REVIEW_PARAMETERS), "issues": {}},
            )
        if payload.get("geometry_model") is not None:
            raise ValueError("A reviewed mission must use its saved reconstruction geometry.")
        parameter_summary = {
            **parameter_summary,
            "manual_confirmation_required": loaded.get("manual_confirmation_required", []),
        }
        if field_extent_reviewed:
            frame = parameter_summary.get("coordinate_frame", "odom")
            records = dict(parameter_summary.get("parameters") or {})
            for name, units in _REVIEW_PARAMETER_UNITS.items():
                records.setdefault(name, {
                    "units": units, "coordinate_frame": frame, "mandatory": True,
                    "final_provenance": "missing", "validation_status": "missing",
                })
            parameter_summary["parameters"] = records
            if not geometry_model or not geometry_model.get("walls"):
                geometry_model = {
                    "walls": [], "wall_count": 0, "coordinate_frame": frame,
                    "longest_contiguous_observed_span_m": 0.0,
                    "excluded_obstacle_structures": loaded["excluded_obstacle_structures"],
                }
                if loaded["gnss_used"] and frame == "local_enu":
                    geometry_model["geographic_reference"] = loaded["geographic_reference"]
        parameter_review = validate_parameter_review(parameter_summary, payload.get("parameter_review"))
        if isinstance(geometry_model, dict):
            geometry_model = _apply_parameter_review_to_geometry(
                geometry_model, parameter_review, field_extent_reviewed=field_extent_reviewed,
            )
        if overrides is None:
            overrides = {}
        if not isinstance(overrides, dict):
            raise ValueError("overrides must be a JSON object.")
        overrides = dict(overrides)
        # Mandatory values are sourced from the validated review, never from a second conflicting field.
        overrides.pop("row_direction_deg", None)
        overrides.pop("row_spacing_m", None)
        overrides["headland_m"] = parameter_review["parameters"]["headland_m"]["value"]

    if not isinstance(geometry_model, dict) or (not field_extent_reviewed and not geometry_model.get("walls")):
        raise ValueError(
            "A reconstructed geometry_model with valid crop walls is required for Phase 2 planning."
        )
    if config is None:
        config = {}
    if not isinstance(config, dict):
        raise ValueError("config must be a JSON object.")

    planner_geometry = geometry_model
    if parameter_review is not None:
        reviewed_spacing = parameter_review["parameters"]["row_spacing_m"]
        if not _same_value(reviewed_spacing["value"], reviewed_spacing["original_final_value"]):
            # Check both the existing observed gaps and the edited grid spacing.
            original_gaps = geometry_model.get("spacings_m") or [reviewed_spacing["original_final_value"]]
            planner_geometry = {
                **geometry_model,
                "spacings_m": [*[gap for gap in original_gaps if _is_finite_number(gap)], reviewed_spacing["value"]],
            }
    origin = None
    if (
        run_id is not None
        and loaded["gnss_used"] is True
        and loaded["geographic_reference"].get("valid") is True
        and geometry_model.get("coordinate_frame") == "local_enu"
    ):
        origin = loaded["geographic_reference"].get("origin_wgs84")
    field_boundary_xy = None
    if "field_boundary_xy_m" in payload:
        if "field_boundary_wgs84" in payload or origin is not None or not (local_review or parameter_review):
            raise ValueError("A local boundary requires a reviewed local-metric plan and a single coordinate frame.")
        boundary = payload["field_boundary_xy_m"]
        if (
            not isinstance(boundary, list) or not 3 <= len(boundary) <= 500
            or any(
                not isinstance(point, (list, tuple)) or len(point) != 2 or not all(map(_is_finite_number, point))
                for point in boundary
            )
        ):
            raise ValueError("Supply 3–500 finite X, Y field vertices in local metres.")
        field_boundary_xy = [(float(point[0]), float(point[1])) for point in boundary]
    if "field_boundary_wgs84" in payload:
        if origin is None or parameter_review is None:
            raise ValueError("Editing the field boundary requires a reviewed, georeferenced run.")
        boundary = payload["field_boundary_wgs84"]
        if not isinstance(boundary, list) or not 3 <= len(boundary) <= 500:
            raise ValueError("Supply 3–500 WGS84 field vertices.")
        field_boundary_xy = [wgs84_to_enu(point, origin) for point in boundary]
    result = plan_mission_from_geometry(
        planner_geometry, config=config, overrides=overrides, field_extent_reviewed=field_extent_reviewed,
        field_boundary_xy=[list(point) for point in field_boundary_xy] if field_boundary_xy is not None else None,
    )
    if result.get("planner_request"):
        # Return the input outline even when no route passed the planner checks.
        result["field_boundary_xy_m"] = [list(pt) for pt in result["planner_request"]["vertices_xy"]]
        if origin is not None:
            result["field_boundary_wgs84"] = [list(enu_to_wgs84(point, origin)) for point in result["field_boundary_xy_m"]]
    if planner_geometry is not geometry_model and isinstance(result.get("geometry_model"), dict):
        # The edited spacing affected clearance, but it is not an observed gap.
        if "spacings_m" in geometry_model:
            result["geometry_model"]["spacings_m"] = geometry_model["spacings_m"]
        else:
            result["geometry_model"].pop("spacings_m", None)
    geo_ref = (
        loaded["geographic_reference"] if "field_boundary_wgs84" in payload
        else geometry_model.get("geographic_reference") or geometry_model.get("geographic_alignment")
    )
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
    if parameter_review is not None:
        result["parameter_review"] = parameter_review
        mission = result.get("mission_candidate")
        if isinstance(mission, dict):
            mission["parameter_review"] = parameter_review
            mission["requires_operator_confirmation"] = False
            mission["manual_confirmation_required"] = []
            result["requires_operator_confirmation"] = False
            result["manual_confirmation_required"] = []
            mission["unvalidated_experimental_proposal"] = False
    if local_review and isinstance(result.get("mission_candidate"), dict):
        mission = result["mission_candidate"]
        mission["local_geometry_review"] = {
            "confirmed_by_operator": True,
            "confirmed_items": mission.get("manual_confirmation_required", []),
        }
        mission["requires_operator_confirmation"] = False
        mission["manual_confirmation_required"] = []
    return {
        "gnss_used": gnss_used,
        "physical_robot_accessed": False,
        "execution_authorized": False,
        **result,
    }
