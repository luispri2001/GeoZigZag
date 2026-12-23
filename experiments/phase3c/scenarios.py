"""Phase 3C agricultural validation scenarios (reusing E01, E03, E04, E05, E06 + new unseen E10)."""

from __future__ import annotations

from pathlib import Path

from experiments.phase3b.campaign_3b import Scenario3B, build_campaign_specs, ensure_scene
from experiments.phase3b.field import Field


PRIORITY_IDS = (
    "E01_reg3_v6_t0",
    "E03_irreg3_v6_t0",
    "E04_real_rep_t0",
    "E05_juvenile_v3_t0",
    "E06_flowering_vt_t0",
)


def build_phase3c_specs() -> list[Scenario3B]:
    by_id = {spec.run_id: spec for spec in build_campaign_specs()}
    specs = [by_id[rid] for rid in PRIORITY_IDS]
    # New unseen scenario never used during Phase 3B development (frozen config).
    specs.append(
        Scenario3B(
            run_id="E10_unseen_5row_irreg",
            stage_group="6: Unseen Holdout Field (5-row irregular, -37°)",
            title="Unseen 5-row V6 irregular [0.95, 1.32, 1.04, 1.18] m, 7.5 m, heading=-37° (T0)",
            field=Field(
                seed=1042,
                rows=5,
                length_m=7.5,
                pitches_m=(0.95, 1.32, 1.04, 1.18),
                in_row_m=0.22,
                heading_deg=-37.0,
                stage="V6",
                missing_fraction=0.09,
                jitter_m=0.022,
                drift_m=0.018,
                headland_m=(3.2, 3.2),
                side_m=2.5,
            ),
            terrain_level="T0",
            spawn_y_m=0.45,
            spawn_yaw_deg=-5.0,
        )
    )
    return specs


def ensure_phase3c_scene(scenes_root: Path, spec: Scenario3B) -> Path:
    return ensure_scene(scenes_root, spec)
