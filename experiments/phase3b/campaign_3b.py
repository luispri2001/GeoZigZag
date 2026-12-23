"""Progressive Phase 3B agricultural scenario generator and unified visual gallery."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import html
import json
from pathlib import Path
from typing import Any

from .field import Field, generate as generate_field
from .terrain import generate as generate_terrain


@dataclass(frozen=True)
class Scenario3B:
    run_id: str
    stage_group: str
    title: str
    field: Field
    terrain_level: str = "T0"
    spawn_y_m: float = -0.20
    spawn_yaw_deg: float = 0.0
    recon_only: bool = False


def build_campaign_specs() -> list[Scenario3B]:
    real_rep_data = json.loads(
        (Path(__file__).parent / "configs/real_measured_rep.json").read_text()
    )
    real_rep_field = Field(
        **{
            **real_rep_data,
            "pitches_m": tuple(real_rep_data["pitches_m"]),
            "headland_m": tuple(real_rep_data["headland_m"]),
        }
    )
    leon_data = json.loads((Path(__file__).parent / "configs/leon.json").read_text())
    leon_field = Field(**leon_data)

    return [
        Scenario3B(
            run_id="E01_reg3_v6_t0",
            stage_group="1-2: Adaptive Recon + Multiperspective (T0)",
            title="Nominal 3-row V6 regular 1.05 m (T0)",
            field=Field(
                seed=301, rows=3, length_m=7.0, pitch_m=1.05, in_row_m=0.22,
                heading_deg=17.0, stage="V6", missing_fraction=0.06,
            ),
            terrain_level="T0",
            spawn_y_m=-0.25,
            spawn_yaw_deg=0.0,
        ),
        Scenario3B(
            run_id="E02_narrow4_v6_t0",
            stage_group="1-2: Adaptive Recon + Multiperspective (T0)",
            title="Narrow 4-row V6 0.88 m, yaw=+8°, 10% missing (T0)",
            field=Field(
                seed=402, rows=4, length_m=7.0, pitch_m=0.88, in_row_m=0.20,
                heading_deg=-14.0, stage="V6", missing_fraction=0.10,
                jitter_m=0.022, variation=0.16,
            ),
            terrain_level="T0",
            spawn_y_m=0.35,
            spawn_yaw_deg=8.0,
        ),
        Scenario3B(
            run_id="E03_irreg3_v6_t0",
            stage_group="3: Irregular Row Spacings (T0)",
            title="Irregular 3-row V6 [0.92, 1.38] m, yaw=-6° (T0)",
            field=Field(
                seed=503, rows=3, length_m=7.0, pitches_m=(0.92, 1.38), in_row_m=0.21,
                heading_deg=31.0, stage="V6", missing_fraction=0.08,
                jitter_m=0.022, drift_m=0.020,
            ),
            terrain_level="T0",
            spawn_y_m=0.25,
            spawn_yaw_deg=-6.0,
        ),
        Scenario3B(
            run_id="E04_real_rep_t0",
            stage_group="4: Objective D — Representative Real-Measured Field (T0)",
            title="Real-measured representative 4-row [1.00, 1.02, 1.47] m, V6 (T0)",
            field=real_rep_field,
            terrain_level="T0",
            spawn_y_m=-0.20,
            spawn_yaw_deg=4.0,
        ),
        Scenario3B(
            run_id="E05_juvenile_v3_t0",
            stage_group="5: Growth Stages & Missing-Plant Gaps (T0)",
            title="Juvenile V3 4-row [0.98, 1.06, 1.00] m + 1.0 m emergence gap (T0)",
            field=Field(
                seed=304, rows=4, length_m=6.0, pitches_m=(0.98, 1.06, 1.00),
                in_row_m=0.20, heading_deg=-23.0, stage="V3",
                missing_fraction=0.10, gaps=((2, -0.5, 0.5),),
                headland_m=(3.0, 3.0), side_m=2.5,
            ),
            terrain_level="T0",
            spawn_y_m=-0.15,
            spawn_yaw_deg=-5.0,
        ),
        Scenario3B(
            run_id="E06_flowering_vt_t0",
            stage_group="5: Growth Stages & Missing-Plant Gaps (T0)",
            title="Flowering VT (2.65 m tall) 3-row [1.10, 1.25] m (T0)",
            field=Field(
                seed=910, rows=3, length_m=7.0, pitches_m=(1.10, 1.25),
                in_row_m=0.22, heading_deg=42.0, stage="VT",
                missing_fraction=0.08, headland_m=(3.2, 3.2), side_m=2.5,
            ),
            terrain_level="T0",
            spawn_y_m=0.20,
            spawn_yaw_deg=5.0,
        ),
        Scenario3B(
            run_id="E06b_leon_075_v6_t0",
            stage_group="5: Growth Stages & Narrow Agronomic Pitch Stress (T0)",
            title="Regional León 0.75 m narrow 4-row V6 (7.5 cm nominal clearance, T0)",
            field=leon_field,
            terrain_level="T0",
            spawn_y_m=-0.15,
            spawn_yaw_deg=0.0,
        ),
        Scenario3B(
            run_id="E07_real_rep_t2",
            stage_group="6-7: Irregular Terrains Integration (T2-T4)",
            title="Real-measured representative [1.00, 1.02, 1.47] m on T2 (10 cm ridges)",
            field=real_rep_field,
            terrain_level="T2",
            spawn_y_m=-0.20,
            spawn_yaw_deg=4.0,
        ),
        Scenario3B(
            run_id="E08_real_rep_t3",
            stage_group="6-7: Irregular Terrains Integration (T2-T4)",
            title="Real-measured representative [1.00, 1.02, 1.47] m on T3 (ridges + 1% grade)",
            field=real_rep_field,
            terrain_level="T3",
            spawn_y_m=-0.20,
            spawn_yaw_deg=4.0,
        ),
        Scenario3B(
            run_id="E09_real_rep_t4",
            stage_group="6-7: Irregular Terrains Integration (T2-T4)",
            title="Real-measured representative [1.00, 1.02, 1.47] m on T4 (ridges + grade + low friction)",
            field=real_rep_field,
            terrain_level="T4",
            spawn_y_m=-0.20,
            spawn_yaw_deg=4.0,
        ),
    ]


def ensure_scene(scenes_root: Path, spec: Scenario3B) -> Path:
    scenes_root = Path(scenes_root).resolve()
    scenes_root.mkdir(parents=True, exist_ok=True)
    base_name = f"base_{spec.run_id}" if spec.terrain_level == "T0" else f"base_{spec.run_id}_t0"
    if spec.run_id.startswith("E07_") or spec.run_id.startswith("E08_") or spec.run_id.startswith("E09_"):
        base_name = "base_E04_real_rep_t0"
    base_dir = scenes_root / base_name
    if not base_dir.exists():
        generate_field(spec.field, base_dir)
    if spec.terrain_level == "T0":
        return base_dir
    terr_dir = scenes_root / f"scene_{spec.run_id}"
    if not terr_dir.exists():
        generate_terrain(base_dir, terr_dir, spec.terrain_level)
    return terr_dir


def build_gallery(runs_root: Path, out_dir: Path) -> Path:
    runs_root = Path(runs_root).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    e2e_root = runs_root / "e2e"
    run_dirs = sorted(p for p in e2e_root.iterdir() if p.is_dir() and (p / "result.json").is_file()) if e2e_root.is_dir() else []

    rows_html = []
    cards_html = []
    for rdir in run_dirs:
        res = json.loads((rdir / "result.json").read_text())
        ev = res.get("evaluation") or {}
        ra = ev.get("recon_ablation") or {}
        sv = ra.get("single_view") or {}
        bi = ra.get("multiperspective_bilateral") or {}
        ex = ev.get("execution") or {}
        exs = ex.get("events") or {}
        contacts = ex.get("contacts") or {}
        td = ev.get("terrain_dynamics") or {}

        def _fmt_cm(val):
            return "—" if val is None else f"{val * 100:.1f}"

        status = res.get("status", "UNKNOWN")
        badge_cls = "ok" if status == "MISSION_COMPLETE" else ("warn" if "ABSTAIN" in status or "RECON" in status else "fail")
        rows_html.append(
            f"<tr>"
            f"<td><b>{html.escape(rdir.name)}</b></td>"
            f"<td>{html.escape(str(res.get('stage')))}</td>"
            f"<td>{html.escape(str(res.get('terrain_level')))}</td>"
            f"<td>{html.escape(str(res.get('pitches_m')))}</td>"
            f"<td>{ra.get('observations', '—')} / {ra.get('travel_m', 0):.2f}m</td>"
            f"<td>{_fmt_cm(sv.get('mean_row_err_m'))}</td>"
            f"<td>{_fmt_cm(bi.get('mean_row_err_m'))}</td>"
            f"<td>{_fmt_cm(bi.get('mean_pitch_err_m'))}</td>"
            f"<td>{exs.get('waypoints_completed', 0)}/{exs.get('waypoints_total', 0)}</td>"
            f"<td>{contacts.get('crop_contact_events', '—')}</td>"
            f"<td>{_fmt_cm(ex.get('min_overall_stem_clearance_m'))}</td>"
            f"<td>{td.get('max_abs_roll_deg', '—')}° / {td.get('max_abs_pitch_deg', '—')}°</td>"
            f"<td><span class='badge {badge_cls}'>{html.escape(status)}</span></td>"
            f"</tr>"
        )

        rel = Path("..") / "e2e" / rdir.name
        imgs = []
        for fn, cap in (
            ("eval/recon_compare.png", "Objective B: Recon & Single vs Multiperspective"),
            ("eval/trajectory.png", "A vs B vs C Trajectory & Per-Aisle Clearance"),
        ):
            if (rdir / fn).is_file():
                imgs.append(f"<figure><img src='{rel / fn}' loading='lazy'><figcaption>{cap}</figcaption></figure>")
        vids = []
        for fn, cap in (
            ("combined.mp4", "Combined POV + Top-Down Video"),
            ("pov.mp4", "Robot POV Camera"),
        ):
            if (rdir / fn).is_file():
                vids.append(f"<a class='btn' href='{rel / fn}'>{cap}</a>")
        cards_html.append(
            f"<section class='card'>"
            f"<h3>{html.escape(rdir.name)} <span class='badge {badge_cls}'>{html.escape(status)}</span></h3>"
            f"<p>Stage={html.escape(str(res.get('stage')))} | Terrain={html.escape(str(res.get('terrain_level')))} | "
            f"Pitches={html.escape(str(res.get('pitches_m')))} m | Heading={res.get('heading_deg')}° | "
            f"Contacts={contacts.get('crop_contact_events', 'N/A')} | "
            f"Stop={html.escape(str(exs.get('stop_reason') or res.get('failure') or 'none'))}</p>"
            f"<div class='links'>{''.join(vids)}</div>"
            f"<div class='grid'>{''.join(imgs)}</div>"
            f"</section>"
        )

    doc = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>GeoZigZag Phase 3B Visual Evidence Gallery</title>
<style>
body{{font-family:system-ui,-apple-system,sans-serif;margin:24px;background:#f6f7f9;color:#1f2933;}}
h1,h2{{margin-top:0;}}
table{{border-collapse:collapse;width:100%;background:#fff;margin:16px 0;font-size:13px;}}
th,td{{border:1px solid #d9e2ec;padding:6px 8px;text-align:left;}}
th{{background:#f0f4f8;}}
.badge{{padding:2px 7px;border-radius:10px;font-weight:600;font-size:11px;}}
.ok{{background:#d3f9d8;color:#1b5e20;}} .warn{{background:#fff3bf;color:#7f5300;}} .fail{{background:#ffe3e3;color:#a51111;}}
.card{{background:#fff;border:1px solid #d9e2ec;border-radius:8px;padding:16px;margin:18px 0;}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:14px;margin-top:12px;}}
figure{{margin:0;}} img{{width:100%;border:1px solid #e4e7eb;border-radius:4px;}}
figcaption{{font-size:12px;color:#52606d;margin-top:4px;}}
.btn{{display:inline-block;padding:5px 10px;margin-right:8px;background:#1971c2;color:#fff;text-decoration:none;border-radius:4px;font-size:12px;}}
</style></head><body>
<h1>GeoZigZag Phase 3B — Agricultural Validation Gallery</h1>
<p>Prior blocks: <a href="../p4/index.html">3B.1 Canopy Visuals (30 Gazebo/Cycles frames)</a> |
<a href="../terrain_gallery01/index.html">3B.2 Terrain Dynamics T0–T4</a></p>
<h2>Integrated E2E Quantitative Matrix (Single Gazebo, Zero Operational Ground Truth)</h2>
<table>
<thead><tr>
<th>Run</th><th>Stage</th><th>Terrain</th><th>Pitches (m)</th><th>Recon Obs/Travel</th>
<th>Single-View Err (cm)</th><th>Bilateral Err (cm)</th><th>Pitch Err (cm)</th>
<th>Waypoints</th><th>Contacts</th><th>Min Stem Clr (cm)</th><th>Max Roll/Pitch</th><th>Status</th>
</tr></thead>
<tbody>{''.join(rows_html)}</tbody>
</table>
{''.join(cards_html)}
</body></html>
"""
    index_path = out_dir / "index.html"
    index_path.write_text(doc, encoding="utf-8")
    return index_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_root", type=Path)
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument("--gallery-only", action="store_true")
    args = parser.parse_args(argv)
    if args.gallery_only:
        idx = build_gallery(args.runs_root, args.runs_root / "phase3b_gallery")
        print(f"Gallery written to {idx}")
        return 0
    for spec in build_campaign_specs():
        sdir = ensure_scene(args.runs_root / "scenes", spec)
        print(f"{spec.run_id}: {sdir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
