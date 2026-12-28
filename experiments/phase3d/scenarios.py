"""Phase 3D frozen validation campaign specification (12 reproducible flat-terrain scenarios).

Covers:
- 3 to 8 rows (regular and irregular spacings)
- All 4 compass quadrants (headings across [-180, +180) deg)
- Large lateral & angular initial robot spawn offsets
- High missing-plant rates (up to 18%) and multi-row emergence gaps
- All 4 maize growth stages (V3, V6, V10, VT)
- Longer fields near (12 m) and strictly beyond (18 m) the 15 m depth sensor limit
- Explicit safety-margin audits of E03, E10, and a narrow 0.82 m boundary stress case
- Blind vs Studio operator-reviewed geometry edit comparison on the 18 m field (D11 vs D12)
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from experiments.phase3b.field import Field, generate as generate_field


@dataclass(frozen=True)
class Scenario3D:
    run_id: str
    group: str
    title: str
    field: Field
    spawn_y_m: float = 0.0
    spawn_yaw_deg: float = 0.0
    spawn_x_m: float | None = None
    operator_edits: dict[str, Any] | None = None
    scene_alias: str | None = None


def build_phase3d_specs() -> list[Scenario3D]:
    return [
        # 1. Explicit E03 safety-margin replication (irregular [0.92, 1.38] m, +31 deg)
        Scenario3D(
            run_id="D01_e03_margin_audit",
            group="A: Safety-Margin Audits (E03 / E10 / Narrow Boundary)",
            title="E03 margin audit: 3-row V6 irregular [0.92, 1.38] m, +31°",
            field=Field(
                seed=503, rows=3, length_m=7.0, pitches_m=(0.92, 1.38), in_row_m=0.21,
                heading_deg=31.0, stage="V6", missing_fraction=0.08,
                jitter_m=0.022, drift_m=0.020, headland_m=(3.0, 3.0), side_m=2.5,
            ),
            spawn_y_m=0.25,
            spawn_yaw_deg=-6.0,
        ),
        # 2. Explicit E10 safety-margin replication (5-row irregular [0.95, 1.32, 1.04, 1.18] m, -37 deg)
        Scenario3D(
            run_id="D02_e10_margin_audit",
            group="A: Safety-Margin Audits (E03 / E10 / Narrow Boundary)",
            title="E10 margin audit: 5-row V6 irregular [0.95, 1.32, 1.04, 1.18] m, 7.5 m, -37°",
            field=Field(
                seed=1042, rows=5, length_m=7.5, pitches_m=(0.95, 1.32, 1.04, 1.18), in_row_m=0.22,
                heading_deg=-37.0, stage="V6", missing_fraction=0.09,
                jitter_m=0.022, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=0.45,
            spawn_yaw_deg=-5.0,
        ),
        # 3. Tight narrow-aisle boundary stress test (0.82 m regular, -28 deg -> 11 cm nominal disk clearance)
        Scenario3D(
            run_id="D03_narrow4_082_boundary",
            group="A: Safety-Margin Audits (E03 / E10 / Narrow Boundary)",
            title="Narrow boundary: 4-row V6 regular 0.82 m, 6.5 m, -28°",
            field=Field(
                seed=2109, rows=4, length_m=6.5, pitch_m=0.82, in_row_m=0.21,
                heading_deg=-28.0, stage="V6", missing_fraction=0.06,
                jitter_m=0.018, drift_m=0.015, headland_m=(3.0, 3.0), side_m=2.5,
            ),
            spawn_y_m=-0.20,
            spawn_yaw_deg=6.0,
        ),
        # 4. North orientation (+88 deg) + large lateral & angular spawn offset
        Scenario3D(
            run_id="D04_reg3_north_rot_spawn",
            group="B: Orientations, Initial Poses, Growth Stages & Gaps",
            title="North +88°, off-center/rotated spawn (-1.10 m, +24°): 3-row V6 1.08 m",
            field=Field(
                seed=2103, rows=3, length_m=7.0, pitch_m=1.08, in_row_m=0.22,
                heading_deg=88.0, stage="V6", missing_fraction=0.07,
                jitter_m=0.020, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=-1.10,
            spawn_yaw_deg=24.0,
        ),
        # 5. V10 (1.43 m) growth stage + NW (+132 deg) + irregular 4-row + rotated spawn
        Scenario3D(
            run_id="D05_irreg4_nw_v10",
            group="B: Orientations, Initial Poses, Growth Stages & Gaps",
            title="V10 stage (1.43 m), NW +132°, spawn (+0.90 m, -18°): 4-row [0.96, 1.35, 1.08] m",
            field=Field(
                seed=2104, rows=4, length_m=7.5, pitches_m=(0.96, 1.35, 1.08), in_row_m=0.22,
                heading_deg=132.0, stage="V10", missing_fraction=0.08,
                jitter_m=0.022, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=0.90,
            spawn_yaw_deg=-18.0,
        ),
        # 6. Heavy missing plants (18%) + 3 wide emergence gaps in juvenile V3 facing South (-85 deg)
        Scenario3D(
            run_id="D06_gaps4_v3_south",
            group="B: Orientations, Initial Poses, Growth Stages & Gaps",
            title="V3 juvenile, 18% missing + 3 gaps (1.4-1.5 m), South -85°: 4-row [1.02, 1.12, 0.98] m",
            field=Field(
                seed=2105, rows=4, length_m=7.0, pitches_m=(1.02, 1.12, 0.98), in_row_m=0.20,
                heading_deg=-85.0, stage="V3", missing_fraction=0.18,
                gaps=((1, -1.5, 0.0), (2, 0.5, 2.0), (4, -2.0, -0.6)),
                jitter_m=0.020, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=-0.65,
            spawn_yaw_deg=15.0,
        ),
        # 7. Flowering VT (2.65 m) across 5 irregular rows in SW quadrant (-148 deg)
        Scenario3D(
            run_id="D07_vt5_sw_dense",
            group="B: Orientations, Initial Poses, Growth Stages & Gaps",
            title="VT flowering (2.65 m), SW -148°, spawn (-0.85 m, -14°): 5-row [1.12, 1.04, 1.34, 1.06] m",
            field=Field(
                seed=2106, rows=5, length_m=7.0, pitches_m=(1.12, 1.04, 1.34, 1.06), in_row_m=0.22,
                heading_deg=-148.0, stage="VT", missing_fraction=0.09,
                jitter_m=0.020, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=-0.85,
            spawn_yaw_deg=-14.0,
        ),
        # 8. 6-row irregular field facing West (+165 deg) -> 5 aisles
        Scenario3D(
            run_id="D08_rows6_irreg_west",
            group="C: Wide Fields (6-8 Rows Width Envelope)",
            title="6-row V6 irregular [0.98, 1.24, 1.02, 1.30, 0.96] m (5.5 m wide), West +165°",
            field=Field(
                seed=2107, rows=6, length_m=7.0, pitches_m=(0.98, 1.24, 1.02, 1.30, 0.96), in_row_m=0.22,
                heading_deg=165.0, stage="V6", missing_fraction=0.08,
                jitter_m=0.020, drift_m=0.018, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=0.30,
            spawn_yaw_deg=10.0,
        ),
        # 9. 8-row wide field stress test (7.14 m lateral span, 7 aisles)
        Scenario3D(
            run_id="D09_rows8_reg_wide",
            group="C: Wide Fields (6-8 Rows Width Envelope)",
            title="8-row V6 regular 1.02 m (7.14 m wide, 7 aisles), +5° — width budget stress test",
            field=Field(
                seed=2108, rows=8, length_m=7.0, pitch_m=1.02, in_row_m=0.22,
                heading_deg=5.0, stage="V6", missing_fraction=0.07,
                jitter_m=0.020, drift_m=0.015, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=0.10,
            spawn_yaw_deg=-4.0,
        ),
        # 10. Long 12 m field (near 15 m depth sensor ceiling: s in [2.0, 14.0] m)
        Scenario3D(
            run_id="D10_long12_near_range",
            group="D: Long Fields & Beyond-Sensor-Range Stress",
            title="Long 12.0 m field (near 15 m depth limit): 3-row V6 [1.05, 1.18] m, +14°",
            field=Field(
                seed=2110, rows=3, length_m=12.0, pitches_m=(1.05, 1.18), in_row_m=0.22,
                heading_deg=14.0, stage="V6", missing_fraction=0.08,
                jitter_m=0.020, drift_m=0.016, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=0.20,
            spawn_yaw_deg=5.0,
        ),
        # 11. 18 m field EXCEEDING 15 m depth sensor range — strictly blind (no operator length edit)
        Scenario3D(
            run_id="D11_long18_beyond_sensor_blind",
            group="D: Long Fields & Beyond-Sensor-Range Stress",
            title="18.0 m field (>15 m depth limit) BLIND: 3-row V6 [1.08, 1.15] m, -12°",
            field=Field(
                seed=2111, rows=3, length_m=18.0, pitches_m=(1.08, 1.15), in_row_m=0.22,
                heading_deg=-12.0, stage="V6", missing_fraction=0.07,
                jitter_m=0.020, drift_m=0.016, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=-0.15,
            spawn_yaw_deg=-4.0,
        ),
        # 12. Same 18 m field WITH Studio operator review edit confirming row_length_m = 18.0 m
        Scenario3D(
            run_id="D12_long18_studio_edit",
            group="D: Long Fields & Beyond-Sensor-Range Stress",
            title="18.0 m field (>15 m depth limit) + Studio operator edit (row_length=18.0 m): 3-row V6, -12°",
            field=Field(
                seed=2111, rows=3, length_m=18.0, pitches_m=(1.08, 1.15), in_row_m=0.22,
                heading_deg=-12.0, stage="V6", missing_fraction=0.07,
                jitter_m=0.020, drift_m=0.016, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            spawn_y_m=-0.15,
            spawn_yaw_deg=-4.0,
            operator_edits={"row_length_m": 18.0, "confirm_length": True},
            scene_alias="D11_long18_beyond_sensor_blind",
        ),
    ]


def ensure_phase3d_scene(scenes_root: Path, spec: Scenario3D) -> Path:
    scenes_root = Path(scenes_root).resolve()
    scenes_root.mkdir(parents=True, exist_ok=True)
    key = spec.scene_alias or spec.run_id
    scene_dir = scenes_root / f"scene_{key}"
    if not scene_dir.exists():
        generate_field(spec.field, scene_dir)
    return scene_dir


def depth_boundary():
    """Change only crop length relative to D10, outside the twelve-run cohort."""
    from dataclasses import replace
    source = next(s for s in build_phase3d_specs() if s.run_id.startswith("D10_"))
    return replace(source, run_id="D10b_depth_boundary", title="13.5 m depth boundary",
                   field=replace(source.field, length_m=13.5))


def shifted_start():
    """Same D11 field and seed, independent lateral and heading offset challenge."""
    from dataclasses import replace
    source = next(s for s in build_phase3d_specs() if s.run_id.startswith("D11_"))
    return replace(source, run_id="D11b_shifted_start", scene_alias=source.run_id,
                   title="Blind long field, changed starting pose",
                   spawn_y_m=0.25, spawn_yaw_deg=6.0)
