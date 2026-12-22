"""Reproducible multi-scenario Phase 3A Gazebo campaign runner.

Uses the exact frozen reconstruction, planner, and controller parameters across
every scenario (zero per-scenario algorithm tuning). Retains every attempt,
including abstentions, rejections, and failures.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
import random
import shutil
import subprocess as sp
import sys
import time
from typing import Any

import yaml

from .capture import capture
from .corners import reduce_boundary
from .execute import execute
from .runtime import GIB
from .survey.run import run_survey

ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class ScenarioSpec:
    scenario_id: str
    label: str
    seed: int
    field_length_m: float
    field_width_m: float
    heading_deg: float
    row_count: int
    row_length_m: float
    row_spacing_m: float
    row_height_m: float = 0.8
    row_gap_m: float = 0.0
    survey_x_m: float | None = None
    survey_y_m: float = -0.5
    survey_yaw_deg: float = 0.0
    survey_oblique_deg: float = 25.0
    survey_transverse_m: float = 1.65
    noise: dict[str, float] = field(default_factory=dict)
    cornfield_opts: dict[str, Any] = field(default_factory=dict)
    missing_fraction: float = 0.0
    description: str = ""


def _build_missing_ids(spec: ScenarioSpec) -> list[str]:
    if spec.missing_fraction <= 0.0:
        return []
    rng = random.Random(spec.seed + 10_000)
    spacing = float(spec.cornfield_opts.get("plant_spacing_m", 0.25))
    lengths = spec.cornfield_opts.get("row_lengths_m") or [spec.row_length_m] * spec.row_count
    missing: list[str] = []
    for rid, rlen in enumerate(lengths, start=1):
        count = math.floor((float(rlen) - spacing) / spacing) + 1
        # Keep the two physical end plants so nominal row spans remain well-defined.
        for idx in range(2, max(2, count)):
            if rng.random() < spec.missing_fraction:
                missing.append(f"plant_r{rid:03d}_p{idx:04d}")
    return missing


def default_matrix() -> list[ScenarioSpec]:
    """Progressive Phase 3A agricultural scenario matrix (S02..S09)."""
    return [
        ScenarioSpec(
            scenario_id="S02",
            label="rotated_seed",
            seed=402,
            field_length_m=13.0,
            field_width_m=6.0,
            heading_deg=62.0,
            row_count=3,
            row_length_m=7.0,
            row_spacing_m=1.05,
            description="Rotated field (62 deg), new seed 402, noise-free control",
        ),
        ScenarioSpec(
            scenario_id="S03",
            label="four_rows",
            seed=403,
            field_length_m=14.0,
            field_width_m=7.2,
            heading_deg=115.0,
            row_count=4,
            row_length_m=8.0,
            row_spacing_m=1.10,
            survey_y_m=-0.95,
            survey_transverse_m=2.10,
            description="4 rows / 3 aisles, 8 m length, 1.10 m pitch, heading 115 deg",
        ),
        ScenarioSpec(
            scenario_id="S04",
            label="long_tight",
            seed=404,
            field_length_m=16.0,
            field_width_m=6.0,
            heading_deg=35.0,
            row_count=3,
            row_length_m=10.0,
            row_spacing_m=0.95,
            survey_y_m=0.5,
            survey_yaw_deg=0.0,
            survey_transverse_m=-1.55,
            cornfield_opts={"plant_spacing_m": 0.22},
            description="10 m rows, tight 0.95 m spacing, dense 0.22 m plant pitch, opposite start side",
        ),
        ScenarioSpec(
            scenario_id="S05",
            label="jitter_gaps",
            seed=405,
            field_length_m=13.0,
            field_width_m=6.0,
            heading_deg=145.0,
            row_count=3,
            row_length_m=7.0,
            row_spacing_m=1.05,
            row_gap_m=1.0,
            missing_fraction=0.12,
            cornfield_opts={
                "plant_spacing_m": 0.28,
                "plant_jitter_m": 0.06,
                "lateral_jitter_m": 0.04,
                "scale_range": [0.22, 0.28],
            },
            description="Plant spacing/lateral jitter, 12% omissions, 1.0 m middle-row gap, scale variation",
        ),
        ScenarioSpec(
            scenario_id="S06",
            label="irregular_rows",
            seed=406,
            field_length_m=14.0,
            field_width_m=7.5,
            heading_deg=25.0,
            row_count=4,
            row_length_m=7.0,
            row_spacing_m=1.05,
            survey_y_m=-0.95,
            survey_transverse_m=2.20,
            cornfield_opts={
                "plant_spacing_m": 0.26,
                "plant_jitter_m": 0.03,
                "lateral_jitter_m": 0.02,
                "row_offsets_m": [-1.60, -0.55, 0.50, 1.95],
                "row_lengths_m": [7.0, 7.5, 6.5, 7.0],
                "scale_range": [0.23, 0.27],
            },
            description="4 irregular rows (spacings 1.05/1.05/1.45 m, unequal lengths 6.5-7.5 m)",
        ),
        ScenarioSpec(
            scenario_id="S07",
            label="noise_mild",
            seed=407,
            field_length_m=13.0,
            field_width_m=6.0,
            heading_deg=48.0,
            row_count=3,
            row_length_m=7.0,
            row_spacing_m=1.05,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_jitter_m": 0.02,
                "lateral_jitter_m": 0.015,
                "scale_range": [0.23, 0.27],
            },
            description="Mild realistic sensor noise + subtle plant jitter",
        ),
        ScenarioSpec(
            scenario_id="S08",
            label="noise_strong",
            seed=408,
            field_length_m=13.0,
            field_width_m=6.0,
            heading_deg=80.0,
            row_count=3,
            row_length_m=7.0,
            row_spacing_m=1.05,
            missing_fraction=0.08,
            survey_y_m=-0.75,
            survey_transverse_m=1.80,
            noise={
                "depth_stddev_m": 0.030,
                "rgb_stddev": 0.010,
                "imu_angular_velocity_stddev_rad_s": 0.005,
                "imu_linear_acceleration_stddev_mps2": 0.05,
                "gnss_position_stddev_m": 0.010,
            },
            cornfield_opts={
                "plant_spacing_m": 0.26,
                "plant_jitter_m": 0.04,
                "lateral_jitter_m": 0.025,
                "scale_range": [0.22, 0.28],
            },
            description="Strong sensor noise + jitter + 8% missing plants",
        ),
        ScenarioSpec(
            scenario_id="S09",
            label="alt_perspective",
            seed=409,
            field_length_m=13.0,
            field_width_m=6.0,
            heading_deg=12.0,
            row_count=3,
            row_length_m=7.0,
            row_spacing_m=1.05,
            survey_x_m=-5.0,
            survey_y_m=0.70,
            survey_yaw_deg=-20.0,
            survey_oblique_deg=-35.0,
            survey_transverse_m=-1.75,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_jitter_m": 0.02,
                "lateral_jitter_m": 0.015,
            },
            description="Displaced initial pose (-5.0, +0.7, -20 deg) and reversed oblique sweep + mild noise",
        ),
    ]


def generalization_matrix() -> list[ScenarioSpec]:
    """Frozen independent generalization scenarios (G01..G05), sealed before execution."""
    return [
        ScenarioSpec(
            scenario_id="G01",
            label="two_rows_wide_sw",
            seed=501,
            field_length_m=12.0,
            field_width_m=5.8,
            heading_deg=212.0,
            row_count=2,
            row_length_m=6.0,
            row_spacing_m=1.25,
            survey_x_m=-4.25,
            survey_y_m=-0.75,
            survey_yaw_deg=12.0,
            survey_transverse_m=1.50,
            cornfield_opts={
                "plant_spacing_m": 0.27,
                "plant_jitter_m": 0.03,
                "lateral_jitter_m": 0.02,
                "scale_range": [0.22, 0.28],
            },
            description="2 rows / 1 aisle, 6 m length, wide 1.25 m pitch, SW 212 deg, +12 deg start yaw",
        ),
        ScenarioSpec(
            scenario_id="G02",
            label="five_rows_nw",
            seed=502,
            field_length_m=13.5,
            field_width_m=8.6,
            heading_deg=295.0,
            row_count=5,
            row_length_m=7.0,
            row_spacing_m=1.05,
            survey_x_m=-4.85,
            survey_y_m=-1.65,
            survey_yaw_deg=0.0,
            survey_transverse_m=3.30,
            cornfield_opts={
                "plant_jitter_m": 0.02,
                "lateral_jitter_m": 0.015,
            },
            description="5 rows / 4 aisles, 7 m length, 1.05 m pitch, 295 deg heading, wide 3.30 m sweep",
        ),
        ScenarioSpec(
            scenario_id="G03",
            label="long_narrow_noisy_sb",
            seed=503,
            field_length_m=15.0,
            field_width_m=6.2,
            heading_deg=160.0,
            row_count=3,
            row_length_m=9.0,
            row_spacing_m=0.98,
            survey_x_m=-5.80,
            survey_y_m=0.65,
            survey_yaw_deg=-10.0,
            survey_oblique_deg=-30.0,
            survey_transverse_m=-1.65,
            missing_fraction=0.06,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_jitter_m": 0.025,
                "lateral_jitter_m": 0.015,
                "scale_range": [0.23, 0.27],
            },
            description="3 rows, 9 m length, tight 0.98 m pitch, 160 deg, southbound sweep, 6% missing + mild noise",
        ),
        ScenarioSpec(
            scenario_id="G04",
            label="four_rows_tight_missing",
            seed=504,
            field_length_m=14.5,
            field_width_m=7.2,
            heading_deg=330.0,
            row_count=4,
            row_length_m=8.5,
            row_spacing_m=1.00,
            row_gap_m=0.8,
            missing_fraction=0.10,
            survey_x_m=-5.50,
            survey_y_m=1.05,
            survey_yaw_deg=8.0,
            survey_transverse_m=-2.10,
            cornfield_opts={
                "plant_spacing_m": 0.26,
                "plant_jitter_m": 0.04,
                "lateral_jitter_m": 0.025,
                "scale_range": [0.22, 0.28],
            },
            description="4 rows / 3 aisles, 8.5 m, 1.00 m tight pitch, 330 deg, southbound, 10% missing + 0.8 m gap",
        ),
        ScenarioSpec(
            scenario_id="G05",
            label="ultra_tight_long_noisy",
            seed=505,
            field_length_m=17.0,
            field_width_m=6.0,
            heading_deg=245.0,
            row_count=3,
            row_length_m=11.0,
            row_spacing_m=0.90,
            survey_x_m=-6.70,
            survey_y_m=-0.55,
            survey_yaw_deg=0.0,
            survey_transverse_m=1.50,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_spacing_m": 0.22,
                "plant_jitter_m": 0.015,
                "lateral_jitter_m": 0.010,
            },
            description="Stress boundary: 3 rows, 11 m length, ultra-tight 0.90 m pitch, 245 deg, dense + mild noise",
        ),
        ScenarioSpec(
            scenario_id="G06",
            label="wide_long_missing_noisy",
            seed=506,
            field_length_m=14.5,
            field_width_m=6.4,
            heading_deg=260.0,
            row_count=3,
            row_length_m=8.5,
            row_spacing_m=1.15,
            missing_fraction=0.08,
            survey_x_m=-5.45,
            survey_y_m=-0.60,
            survey_yaw_deg=10.0,
            survey_transverse_m=1.80,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_spacing_m": 0.26,
                "plant_jitter_m": 0.03,
                "lateral_jitter_m": 0.02,
                "scale_range": [0.22, 0.28],
            },
            description="3 rows, 8.5 m length, wide 1.15 m pitch, 260 deg, +10 deg start, 8% missing + mild noise",
        ),
        ScenarioSpec(
            scenario_id="G07",
            label="four_rows_sw_noisy",
            seed=507,
            field_length_m=13.5,
            field_width_m=7.4,
            heading_deg=198.0,
            row_count=4,
            row_length_m=7.5,
            row_spacing_m=1.08,
            survey_x_m=-4.90,
            survey_y_m=-0.95,
            survey_yaw_deg=0.0,
            survey_transverse_m=2.10,
            noise={
                "depth_stddev_m": 0.015,
                "rgb_stddev": 0.005,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.02,
                "gnss_position_stddev_m": 0.005,
            },
            cornfield_opts={
                "plant_jitter_m": 0.025,
                "lateral_jitter_m": 0.015,
                "scale_range": [0.22, 0.28],
            },
            description="4 rows / 3 aisles, 7.5 m length, 1.08 m pitch, SW 198 deg, jitter + scale + mild noise",
        ),
    ]


def write_scenario_files(spec: ScenarioSpec, cfg_dir: Path) -> dict[str, Path]:
    cfg_dir.mkdir(parents=True, exist_ok=True)
    max_row_len = max(spec.cornfield_opts.get("row_lengths_m") or [spec.row_length_m])
    survey_x = spec.survey_x_m if spec.survey_x_m is not None else (-max_row_len / 2.0 - 1.15)
    L, W = spec.field_length_m, spec.field_width_m
    cx, cy = -L / 2.0 + 0.7, -W / 2.0 + 0.65
    dx, dy = L - 1.4, W - 1.3

    base_rows = {
        "count": spec.row_count,
        "length_m": spec.row_length_m,
        "spacing_m": spec.row_spacing_m,
        "height_m": spec.row_height_m,
    }
    if spec.row_gap_m > 0.0:
        base_rows["gap_m"] = spec.row_gap_m

    perim_cfg = {
        "name": f"maize_{spec.scenario_id}_{spec.label}",
        "seed": spec.seed,
        "field": {"length_m": L, "width_m": W, "heading_deg": spec.heading_deg},
        "rows": base_rows,
        "robot_pose": {"x_m": cx, "y_m": cy, "yaw_deg": 0.0},
    }
    if spec.noise:
        perim_cfg["noise"] = dict(spec.noise)

    survey_cfg = dict(perim_cfg)
    survey_cfg["robot_pose"] = {"x_m": survey_x, "y_m": spec.survey_y_m, "yaw_deg": spec.survey_yaw_deg}

    corners_profile = {
        "name": "corners",
        "initial_pose": {"x_m": cx, "y_m": cy, "yaw_deg": 0.0},
        "actions": [
            {"type": "observe", "label": "corner_1", "duration_s": 2.0},
            {"type": "drive_distance", "distance_m": round(dx, 4), "speed_mps": 0.38, "timeout_s": int(dx / 0.25 + 15)},
            {"type": "observe", "label": "corner_2", "duration_s": 2.0},
            {"type": "rotate_to", "yaw_deg": 90, "speed_rad_s": 0.65, "timeout_s": 15},
            {"type": "drive_distance", "distance_m": round(dy, 4), "speed_mps": 0.38, "timeout_s": int(dy / 0.25 + 15)},
            {"type": "observe", "label": "corner_3", "duration_s": 2.0},
            {"type": "rotate_to", "yaw_deg": 180, "speed_rad_s": 0.65, "timeout_s": 15},
            {"type": "drive_distance", "distance_m": round(dx, 4), "speed_mps": 0.38, "timeout_s": int(dx / 0.25 + 15)},
            {"type": "observe", "label": "corner_4", "duration_s": 2.0},
        ],
    }

    trans_yaw = 90.0 if spec.survey_transverse_m >= 0.0 else -90.0
    trans_dist = abs(spec.survey_transverse_m)
    survey_profile = {
        "name": f"survey_{spec.scenario_id}",
        "initial_pose": {"x_m": survey_x, "y_m": spec.survey_y_m, "yaw_deg": spec.survey_yaw_deg},
        "actions": [
            {"type": "rotate_to", "yaw_deg": spec.survey_oblique_deg, "speed_rad_s": 0.65, "timeout_s": 15},
            {"type": "observe", "label": "initial_oblique", "duration_s": 1.0},
            {"type": "rotate_to", "yaw_deg": spec.survey_yaw_deg, "speed_rad_s": 0.65, "timeout_s": 15},
            {"type": "observe", "label": "initial", "duration_s": 1.0},
            {"type": "rotate_to", "yaw_deg": trans_yaw, "speed_rad_s": 0.65, "timeout_s": 15},
            {"type": "drive_distance", "distance_m": round(trans_dist, 4), "speed_mps": 0.35, "timeout_s": int(trans_dist / 0.2 + 15)},
            {"type": "observe", "label": "transverse_complete", "duration_s": 1.0},
        ],
    }

    opts = dict(spec.cornfield_opts)
    missing = _build_missing_ids(spec)
    if missing:
        opts["missing_plant_ids"] = missing

    paths = {
        "perimeter_yaml": cfg_dir / "perimeter.yaml",
        "survey_yaml": cfg_dir / "survey.yaml",
        "corners_profile": cfg_dir / "corners.yaml",
        "survey_profile": cfg_dir / "survey_profile.yaml",
        "cornfield_opts": cfg_dir / "cornfield_opts.json",
    }
    paths["perimeter_yaml"].write_text(yaml.safe_dump(perim_cfg, sort_keys=False))
    paths["survey_yaml"].write_text(yaml.safe_dump(survey_cfg, sort_keys=False))
    paths["corners_profile"].write_text(yaml.safe_dump(corners_profile, sort_keys=False))
    paths["survey_profile"].write_text(yaml.safe_dump(survey_profile, sort_keys=False))
    paths["cornfield_opts"].write_text(json.dumps(opts, indent=2) + "\n")
    return paths


def run_scenario(
    runs_root: Path,
    spec: ScenarioSpec,
    *,
    campaign_subdir: str = "campaign",
    reuse_captures_from: Path | None = None,
) -> dict[str, Any]:
    sdir = runs_root / campaign_subdir / spec.scenario_id
    if sdir.exists():
        raise FileExistsError(f"Refusing to reuse existing scenario directory: {sdir}")
    sdir.mkdir(parents=True, exist_ok=False)
    started = time.time()
    rec: dict[str, Any] = {
        "scenario_id": spec.scenario_id,
        "label": spec.label,
        "seed": spec.seed,
        "description": spec.description,
        "heading_deg": spec.heading_deg,
        "row_count": spec.row_count,
        "row_length_m": spec.row_length_m,
        "row_spacing_m": spec.row_spacing_m,
        "noise": spec.noise,
        "cornfield_opts": spec.cornfield_opts,
        "missing_fraction": spec.missing_fraction,
        "stages": {},
    }

    def _save():
        (sdir / "result.json").write_text(json.dumps(rec, indent=2, allow_nan=False) + "\n")

    reuse_dir = (reuse_captures_from / spec.scenario_id) if reuse_captures_from is not None else None
    reused_items: list[str] = []

    def _try_symlink(name: str) -> bool:
        if reuse_dir is None:
            return False
        src = reuse_dir / name
        if not src.exists():
            return False
        (sdir / name).symlink_to(src.resolve())
        reused_items.append(name)
        return True

    if _try_symlink("configs"):
        cfg_dir = sdir / "configs"
        cfg = {
            "perimeter_yaml": cfg_dir / "perimeter.yaml",
            "survey_yaml": cfg_dir / "survey.yaml",
            "corners_profile": cfg_dir / "corners.yaml",
            "survey_profile": cfg_dir / "survey_profile.yaml",
            "cornfield_opts": cfg_dir / "cornfield_opts.json",
        }
    else:
        cfg = write_scenario_files(spec, sdir / "configs")
    free_gib = shutil.disk_usage(runs_root).free / GIB
    rec["start_free_gib"] = round(free_gib, 2)
    if free_gib < 18.0:
        rec["status"] = "BLOCKED_STORAGE_RESERVE"
        _save()
        return rec

    world_yaw_rad = math.radians(spec.heading_deg)
    survey_world_yaw_rad = math.radians(spec.heading_deg + spec.survey_yaw_deg)

    # 1. Perimeter GNSS capture
    if _try_symlink("perimeter"):
        rec["stages"]["perimeter"] = "PASS"
    else:
        try:
            capture(
                runs_root, f"{campaign_subdir}/{spec.scenario_id}/perimeter",
                "maize", cfg["perimeter_yaml"], cfg["corners_profile"], world_yaw_rad,
                cornfield_opts=cfg["cornfield_opts"],
                drive_timeout_s=240,
            )
            rec["stages"]["perimeter"] = "PASS"
        except Exception as exc:
            rec["stages"]["perimeter"] = f"FAIL: {type(exc).__name__}: {exc}"
            rec["status"] = "PERIMETER_FAILED"
            _save()
            return rec
    _save()

    # 2. Blind RGB-D survey capture
    if _try_symlink("survey"):
        rec["stages"]["survey_capture"] = "PASS"
    else:
        try:
            capture(
                runs_root, f"{campaign_subdir}/{spec.scenario_id}/survey",
                "maize", cfg["survey_yaml"], cfg["survey_profile"], survey_world_yaw_rad,
                cornfield_opts=cfg["cornfield_opts"],
                survey_duration_s=55,
                drive_timeout_s=90,
                record_video=False,
            )
            rec["stages"]["survey_capture"] = "PASS"
        except Exception as exc:
            rec["stages"]["survey_capture"] = f"FAIL: {type(exc).__name__}: {exc}"
            rec["status"] = "SURVEY_CAPTURE_FAILED"
            _save()
            return rec
    _save()

    # 3. Four-corner GNSS boundary reduction (sensor-only)
    boundary_path: Path | None = None
    fixes_dir = sdir / "fixes"
    if _try_symlink("fixes") and (fixes_dir / "boundary.json").is_file():
        boundary_path = fixes_dir / "boundary.json"
        rec["stages"]["corners"] = "PASS"
    else:
        try:
            reduce_boundary(sdir / "perimeter", sdir / "survey", fixes_dir)
            boundary_path = fixes_dir / "boundary.json"
            rec["stages"]["corners"] = "PASS"
        except Exception as exc:
            rec["stages"]["corners"] = f"FAIL: {type(exc).__name__}: {exc}"
    _save()

    # 4. Blind RGB-D reconstruction & B plan
    replay_dir = sdir / "replay"
    try:
        run_survey(sdir / "survey/bag", replay_dir, boundary_path=boundary_path)
        cand = json.loads((replay_dir / "candidate_imu.json").read_text())
        rec["stages"]["reconstruction"] = cand["geometry"].get("status", "UNKNOWN")
        rec["stages"]["planner_b"] = (cand.get("planner") or {}).get("status") or cand.get("planner_status")
    except Exception as exc:
        rec["stages"]["reconstruction"] = f"FAIL: {type(exc).__name__}: {exc}"
        rec["status"] = "RECONSTRUCTION_FAILED"
        _save()
        return rec
    _save()

    # 5. Reference A (evaluator-only)
    a_path = sdir / "A.json"
    if _try_symlink("A.json"):
        a_plan = json.loads(a_path.read_text())
        rec["stages"]["reference_a"] = a_plan.get("status", "UNKNOWN")
    else:
        try:
            from .evaluation.reference import evaluate as eval_ref
            gt = json.loads((sdir / "survey/world/ground_truth.json").read_text())
            bounds = [[p["field_m"][0], p["field_m"][1]] for p in gt["field"]["corners"]]
            survey_cfg = json.loads((ROOT / "configs/phase2_wildboar2_survey.json").read_text())
            a_plan = eval_ref(gt, bounds, survey_cfg)
            a_path.write_text(json.dumps(a_plan, indent=2, allow_nan=False) + "\n")
            rec["stages"]["reference_a"] = a_plan.get("status", "UNKNOWN")
        except Exception as exc:
            rec["stages"]["reference_a"] = f"FAIL: {type(exc).__name__}: {exc}"
            rec["status"] = "REFERENCE_FAILED"
            _save()
            return rec
    _save()

    # 6. Extract survey POV video (compact H.264) & key PNG frames
    if _try_symlink("survey_pov.mp4"):
        _try_symlink("survey_frames")
        rec["stages"]["survey_video"] = "PASS"
    else:
        try:
            from .evaluation.visualize import extract_bag_video
            extract_bag_video(
                sdir / "survey/bag",
                sdir / "survey_pov.mp4",
                key_frames_dir=sdir / "survey_frames",
                fps=8.0,
            )
            rec["stages"]["survey_video"] = "PASS"
        except Exception as exc:
            rec["stages"]["survey_video"] = f"WARN: {type(exc).__name__}: {exc}"
    if reused_items:
        rec["reused_captures_from"] = str(reuse_dir)
        rec["reused_items"] = reused_items
    _save()

    # 7. Comparison A vs B + swept gate (only when fixes exist)
    score_dir = sdir / "score"
    stage_yaml = score_dir / "stage.yaml"
    comp: dict[str, Any] | None = None
    if boundary_path is not None:
        try:
            from .evaluation.compare import compare_scenario
            comp = compare_scenario(
                a_path=a_path,
                replay_dir=replay_dir,
                fixes_dir=fixes_dir,
                survey_dir=sdir / "survey",
                output_dir=score_dir,
                scenario_yaml=cfg["survey_yaml"],
            )
            rec["comparison_summary"] = {
                k: comp.get(k) for k in (
                    "scenario_only_pass", "full_crop_span", "kinematic",
                    "wall_count_error", "lane_count_error",
                    "spacing_error_m", "direction_error_deg",
                    "length_delta_m", "headland_hausdorff_m",
                    "endpoints_all_observed", "sweep", "lanes", "row_errors",
                )
            }
            rec["stages"]["compare_gate"] = "PASS" if comp.get("scenario_only_pass") else "REJECTED"
        except Exception as exc:
            rec["stages"]["compare_gate"] = f"FAIL: {type(exc).__name__}: {exc}"
    else:
        rec["stages"]["compare_gate"] = "SKIPPED_NO_BOUNDARY"
    _save()

    # 8. Autonomous staged execution (ONLY if compare gate passed)
    exec_dir = sdir / "exec"
    if comp and comp.get("scenario_only_pass") and stage_yaml.is_file():
        digest = hashlib.sha256((replay_dir / "candidate_imu.json").read_bytes()).hexdigest()
        try:
            rc = execute(
                runs_root,
                exec_dir,
                stage_yaml,
                digest,
                candidate_path=replay_dir / "candidate_imu.json",
                fixes_path=fixes_dir / "corner_fixes.json",
                replay_manifest_path=replay_dir / "manifest.json",
                cornfield_opts_path=cfg["cornfield_opts"],
                record_video=True,
                reviewed_world=sdir / "survey/world/field.world",
                auto_arm_pty=True,
                deadline_s=1800.0,
            )
            rec["stages"]["execution"] = "PASS" if rc == 0 else f"FAIL_RC_{rc}"
        except Exception as exc:
            rec["stages"]["execution"] = f"FAIL: {type(exc).__name__}: {exc}"
    else:
        rec["stages"]["execution"] = "SKIPPED_GATE_NOT_PASSED"
    _save()

    # 9. Trajectory & contact evaluation + plots/videos
    if (exec_dir / "events.jsonl").is_file() and (exec_dir / "estimate.csv").is_file():
        try:
            from .evaluation.trajectory import score as score_traj
            tmetrics = score_traj(
                exec_dir,
                runs_root,
                sdir / "eval",
                heading_deg=spec.heading_deg,
                comparison_path=score_dir / "comparison.json",
                a_path=a_path,
            )
            rec["trajectory_metrics"] = tmetrics
            rec["stages"]["trajectory_eval"] = "PASS"
        except Exception as exc:
            rec["stages"]["trajectory_eval"] = f"FAIL: {type(exc).__name__}: {exc}"
        try:
            from .evaluation.visualize import render_topdown_video, combine_side_by_side
            render_topdown_video(exec_dir, score_dir / "comparison.json", sdir / "topdown.mp4", a_path=a_path)
            if (exec_dir / "pov.mp4").is_file():
                combine_side_by_side(exec_dir / "pov.mp4", sdir / "topdown.mp4", sdir / "combined.mp4")
            rec["stages"]["exec_video"] = "PASS"
        except Exception as exc:
            rec["stages"]["exec_video"] = f"WARN: {type(exc).__name__}: {exc}"
    else:
        rec["stages"]["trajectory_eval"] = "SKIPPED"

    rec["duration_wall_s"] = round(time.time() - started, 2)
    rec["end_free_gib"] = round(shutil.disk_usage(runs_root).free / GIB, 2)
    if rec["stages"]["execution"] == "PASS":
        rec["status"] = "MISSION_COMPLETE"
    elif rec["stages"]["compare_gate"] == "REJECTED":
        rec["status"] = "GATE_REJECTED"
    elif rec["stages"]["corners"].startswith("FAIL"):
        rec["status"] = "BOUNDARY_FAILED"
    elif rec["stages"]["reconstruction"] != "GEOMETRY_READY":
        rec["status"] = "RECONSTRUCTION_ABSTAINED"
    else:
        rec["status"] = "EXECUTION_FAILED"
    _save()
    return rec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_root", type=Path)
    parser.add_argument("--scenarios", nargs="*", help="Subset of scenario IDs (default: all S02..S09)")
    parser.add_argument("--campaign-subdir", default="campaign", help="Subdirectory under runs_root for campaign outputs")
    parser.add_argument("--reuse-captures-from", type=Path, help="Existing campaign directory whose immutable captures are symlinked")
    args = parser.parse_args(argv)
    runs_root = args.runs_root.resolve()
    reuse_from = args.reuse_captures_from.resolve() if args.reuse_captures_from else None
    matrix = default_matrix()
    if args.scenarios:
        wanted = set(args.scenarios)
        matrix = [s for s in matrix if s.scenario_id in wanted]
    summary_path = runs_root / args.campaign_subdir / "summary.json"
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    results = []
    if summary_path.is_file():
        existing = json.loads(summary_path.read_text())
        results = existing.get("scenarios", [])
    done_ids = {r["scenario_id"] for r in results}
    for spec in matrix:
        if spec.scenario_id in done_ids:
            print(f"[SKIP] {spec.scenario_id} already recorded", flush=True)
            continue
        existing_run = summary_path.parent / spec.scenario_id
        if existing_run.exists():
            # Never rerun or overwrite a partial experiment on resume.
            record = existing_run / "result.json"
            recovered = json.loads(record.read_text()) if record.is_file() else {}
            if recovered.get("scenario_id", spec.scenario_id) != spec.scenario_id:
                raise ValueError("Mismatched recovered scenario")
            recovered.setdefault("scenario_id", spec.scenario_id)
            recovered.setdefault("status", "INCOMPLETE_PRESERVED")
            results.append(recovered)
            print(f"[RECOVER] {spec.scenario_id}: {recovered['status']}", flush=True)
            summary_path.write_text(json.dumps({"scenarios": results}, indent=2, allow_nan=False) + "\n")
            continue
        print(f"\n=== RUNNING {spec.scenario_id}: {spec.label} ({spec.description}) ===", flush=True)
        res = run_scenario(
            runs_root,
            spec,
            campaign_subdir=args.campaign_subdir,
            reuse_captures_from=reuse_from,
        )
        results.append(res)
        print(f"=== {spec.scenario_id} DONE: status={res['status']} stages={res['stages']} ===", flush=True)
        summary_path.write_text(json.dumps({"scenarios": results}, indent=2, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
