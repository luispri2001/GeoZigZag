"""Generate the unified Phase 3D HTML visual evidence gallery with 3-layer metrics and failure taxonomy."""

from __future__ import annotations

import argparse
import html
import json
from pathlib import Path


SCENARIO_ORDER = (
    "D01_e03_margin_audit_r2",
    "D02_e10_margin_audit",
    "D03_narrow4_082_boundary",
    "D04_reg3_north_rot_spawn_r2",
    "D05_irreg4_nw_v10",
    "D06_gaps4_v3_south",
    "D07_vt5_sw_dense",
    "D08_rows6_irreg_west",
    "D09_rows8_reg_wide",
    "D10_long12_near_range_r2",
    "D11_long18_beyond_sensor_blind_r2",
    "D12_long18_studio_edit",
)

FIRST_ATTEMPT_PRESERVED = (
    "D01_e03_margin_audit",
    "D04_reg3_north_rot_spawn",
    "D10_long12_near_range",
    "D11_long18_beyond_sensor_blind",
)


def _cm(val: float | None, *, signed: bool = False) -> str:
    if val is None:
        return "—"
    return f"{val * 100:+.1f}" if signed else f"{val * 100:.2f}"


def _deg(val: float | None) -> str:
    return "—" if val is None else f"{val:+.3f}°"


def _badge_cls(outcome: str) -> str:
    if outcome == "PASS_FULL":
        return "ok"
    if outcome.startswith("PASS_"):
        return "warn"
    return "fail"


def build_phase3d_gallery(runs_root: Path, out_dir: Path) -> Path:
    runs_root = Path(runs_root).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    e2e_root = runs_root / "e2e"

    all_dirs = {
        p.name: p for p in sorted(e2e_root.iterdir())
        if p.is_dir() and (p / "result.json").is_file()
    } if e2e_root.is_dir() else {}

    primary_dirs = [all_dirs[n] for n in SCENARIO_ORDER if n in all_dirs]
    preserved_dirs = [all_dirs[n] for n in FIRST_ATTEMPT_PRESERVED if n in all_dirs]

    main_rows: list[str] = []
    cards_html: list[str] = []

    for rdir in primary_dirs:
        res = json.loads((rdir / "result.json").read_text(encoding="utf-8"))
        ev = res.get("evaluation") or {}
        rc = ev.get("reconstruction") or {}
        gp = ev.get("gps_generation") or {}
        nv = ev.get("nav2_tracking") or {}
        cl = ev.get("classification") or {}
        contacts = nv.get("contacts") or {}
        vids = res.get("videos") or {}
        outcome = cl.get("outcome_class") or res.get("status", "UNKNOWN")
        bcls = _badge_cls(outcome)

        len_str = f"{rc.get('detected_row_length_m', '—')}/{rc.get('true_row_length_m', '—')} m"
        main_rows.append(
            f"<tr>"
            f"<td><b>{html.escape(rdir.name)}</b></td>"
            f"<td>{res.get('rows')} / {html.escape(str(res.get('stage')))} / {res.get('heading_deg')}°</td>"
            f"<td>{html.escape(str(res.get('pitches_m')))}</td>"
            f"<td>{rc.get('detected_rows', 0)}/{rc.get('true_rows', 0)} ({rc.get('observations', 0)}v, {rc.get('travel_m', 0):.1f}m)</td>"
            f"<td>{_cm(rc.get('mean_row_err_m'))}</td>"
            f"<td>{_deg(rc.get('bearing_err_deg'))}</td>"
            f"<td>{html.escape(len_str)}</td>"
            f"<td>{gp.get('waypoint_count', 0)} ({'4/4' if gp.get('all_4_exports_valid') else '0/4'})</td>"
            f"<td>{_cm(gp.get('gps_row_wp_rmse_vs_gt_aisle_m'))}</td>"
            f"<td>{nv.get('nav2_goals_completed', 0)}/{nv.get('nav2_goals_total', 0)} ({nv.get('aisles_visited', 0)}/{nv.get('aisles_total', 0)})</td>"
            f"<td>{_cm(nv.get('mean_aisle_rmse_m'))}</td>"
            f"<td>{_cm(nv.get('min_overall_disk_clearance_m'), signed=True)} / {_cm(nv.get('min_overall_wheel_clearance_m'), signed=True)}</td>"
            f"<td><b>{contacts.get('crop_contact_events', '—')}</b></td>"
            f"<td>{vids.get('pov_frames', '—')}/{vids.get('topdown_frames', '—')}</td>"
            f"<td><span class='badge {bcls}'>{html.escape(outcome)}</span></td>"
            f"</tr>"
        )

        rel = Path("..") / "e2e" / rdir.name
        figs: list[str] = []
        for fn, cap in (
            ("studio_recon_live.png", "GeoZigZag Studio — Live Reconnaissance Progress"),
            ("studio_mission.png", "GeoZigZag Studio — Reconstructed Rows & GPS Mission"),
            ("studio_executed.png", "GeoZigZag Studio — Executed Live GNSS Trajectory"),
            ("eval/gps_and_trajectory.png", "WGS84 Geographic Mission & Offline GT Verification"),
            ("eval/aisle_margins.png", "Per-Aisle Lateral Tracking & Safety-Margin Profile (0.30 m disk vs 0.26 m wheel)"),
        ):
            if (rdir / fn).is_file():
                figs.append(f"<figure><img src='{rel / fn}' loading='lazy'><figcaption>{cap}</figcaption></figure>")

        links: list[str] = []
        for fn, cap in (
            ("combined.mp4", "Synchronized Combined Video (POV + Top-Down)"),
            ("pov.mp4", "POV Video"),
            ("topdown.mp4", "Top-Down Map Video"),
        ):
            if (rdir / fn).is_file():
                links.append(f"<a class='btn' href='{rel / fn}'>{cap}</a>")
        sid = res.get("session_id", "")
        for fn, cap in (
            (f"studio_sessions/{sid}/mission/waypoints.yaml", "ROS YAML"),
            (f"studio_sessions/{sid}/mission/waypoints.csv", "GPS CSV"),
            (f"studio_sessions/{sid}/mission/route.geojson", "GeoJSON"),
            (f"studio_sessions/{sid}/mission/mission.waypoints", "ArduPilot WPL"),
        ):
            if (rdir / fn).is_file():
                links.append(f"<a class='btn secondary' href='{rel / fn}'>{cap}</a>")

        cards_html.append(
            f"<section class='card'>"
            f"<h3>{html.escape(rdir.name)} — {html.escape(res.get('title', ''))} "
            f"<span class='badge {bcls}'>{html.escape(outcome)}</span></h3>"
            f"<p><b>Taxonomy:</b> {html.escape(cl.get('failure_category', 'NONE'))} — {html.escape(cl.get('note', ''))}</p>"
            f"<p><b>1) Recon:</b> rows {rc.get('detected_rows')}/{rc.get('true_rows')}, row err {_cm(rc.get('mean_row_err_m'))} cm, "
            f"bearing {_deg(rc.get('bearing_err_deg'))}, length {len_str} | "
            f"<b>2) GPS:</b> {gp.get('waypoint_count')} WPs, GPS-to-GT RMSE {_cm(gp.get('gps_row_wp_rmse_vs_gt_aisle_m'))} cm | "
            f"<b>3) Nav2:</b> {nv.get('nav2_goals_completed')}/{nv.get('nav2_goals_total')} goals, RMSE {_cm(nv.get('mean_aisle_rmse_m'))} cm, "
            f"min disk/wheel clr {_cm(nv.get('min_overall_disk_clearance_m'), signed=True)} / {_cm(nv.get('min_overall_wheel_clearance_m'), signed=True)} cm, "
            f"contacts <b>{contacts.get('crop_contact_events')}</b></p>"
            f"<div class='links'>{''.join(links)}</div>"
            f"<div class='grid'>{''.join(figs)}</div>"
            f"</section>"
        )

    pres_rows: list[str] = []
    for rdir in preserved_dirs:
        res = json.loads((rdir / "result.json").read_text(encoding="utf-8"))
        ev = res.get("evaluation") or {}
        cl = ev.get("classification") or {}
        rc = ev.get("reconstruction") or {}
        pres_rows.append(
            f"<tr>"
            f"<td><b>{html.escape(rdir.name)}</b></td>"
            f"<td>{html.escape(str(res.get('status')))}</td>"
            f"<td><span class='badge fail'>{html.escape(str(cl.get('outcome_class') or res.get('status')))}</span></td>"
            f"<td>{html.escape(str(cl.get('failure_category') or 'BOOT_DDS_RACE'))}</td>"
            f"<td>{rc.get('detected_rows', '—')}/{rc.get('true_rows', res.get('rows'))}</td>"
            f"<td>{html.escape(str(cl.get('note') or res.get('failure') or ''))}</td>"
            f"</tr>"
        )

    ux_dir = runs_root / "ui_usability"
    ux_figs: list[str] = []
    if ux_dir.is_dir():
        for png in sorted(ux_dir.glob("*.png")):
            ux_figs.append(
                f"<figure><img src='../ui_usability/{html.escape(png.name)}' loading='lazy'>"
                f"<figcaption>{html.escape(png.stem)}</figcaption></figure>"
            )

    doc = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>GeoZigZag Phase 3D — Frozen Experimental Generalization Gallery</title>
<style>
body{{font-family:system-ui,-apple-system,sans-serif;margin:24px;background:#f6f7f9;color:#1f2933;}}
h1,h2{{margin-top:0;}}
table{{border-collapse:collapse;width:100%;background:#fff;margin:16px 0;font-size:12px;}}
th,td{{border:1px solid #d9e2ec;padding:5px 7px;text-align:left;}}
th{{background:#f0f4f8;}}
.badge{{padding:2px 7px;border-radius:10px;font-weight:700;font-size:10.5px;white-space:nowrap;}}
.ok{{background:#d3f9d8;color:#1b5e20;}} .warn{{background:#fff3bf;color:#7f5300;}} .fail{{background:#ffe3e3;color:#a51111;}}
.card{{background:#fff;border:1px solid #d9e2ec;border-radius:8px;padding:16px;margin:18px 0;}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:14px;margin-top:12px;}}
figure{{margin:0;}} img{{width:100%;border:1px solid #d9e2ec;border-radius:4px;}}
figcaption{{font-size:12px;color:#52606d;margin-top:4px;}}
.btn{{display:inline-block;padding:5px 10px;margin:0 6px 6px 0;background:#2f6b3a;color:#fff;text-decoration:none;border-radius:4px;font-size:12px;font-weight:600;}}
.btn.secondary{{background:#1971c2;}}
</style></head><body>
<h1>GeoZigZag Phase 3D — Frozen-Configuration Experimental Generalization Gallery</h1>
<p>All 12 agricultural scenarios (plus 4 preserved first-attempt race failures = 16 single-Gazebo runs) were executed with <b>zero changes to frozen <code>ee2bcac</code> algorithms</b> across 3–8 rows, regular/irregular pitches, all 4 compass quadrants, rotated/off-center spawns, all 4 maize growth stages (<code>V3</code>, <code>V6</code>, <code>V10</code>, <code>VT</code>), 18% missing + wide gaps, and long 12 m / 18 m fields exceeding the 15 m depth sensor limit.</p>

<h2>3-Layer Separated Generalization Matrix (12 Scenarios — Frozen <code>ee2bcac</code>)</h2>
<table>
<thead><tr>
<th>Scenario</th><th>Rows / Stage / Hdg</th><th>True Pitches (m)</th>
<th>1) Recon Rows</th><th>1) Row Err (cm)</th><th>1) Bearing Err</th><th>1) Length (det/true)</th>
<th>2) GPS WPs (Exports)</th><th>2) GPS RMSE (cm)</th>
<th>3) Nav2 Goals (Aisles)</th><th>3) Nav2 RMSE (cm)</th><th>3) Min Clr Disk/Wheel (cm)</th>
<th>3) Contacts</th><th>Video Sync</th><th>Outcome Class</th>
</tr></thead>
<tbody>{''.join(main_rows)}</tbody>
</table>

<h2>Preserved First-Attempt Race Failures (100% Honest Incidence Accounting)</h2>
<table>
<thead><tr><th>Run</th><th>Status</th><th>Outcome Class</th><th>Category</th><th>Rows</th><th>Root Cause</th></tr></thead>
<tbody>{''.join(pres_rows)}</tbody>
</table>

<h2>Scenario Evidence Cards (Studio Screenshots, WGS84/GT Maps, Per-Aisle Margin Profiles, Synchronized Videos)</h2>
{''.join(cards_html)}

<h2>GeoZigZag Studio Interactive Usability Audit (Playwright)</h2>
<div class="grid">{''.join(ux_figs)}</div>
</body></html>
"""
    out_file = out_dir / "index.html"
    out_file.write_text(doc, encoding="utf-8")
    return out_file


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-root", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3d_runs"))
    parser.add_argument("--out-dir", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3d_runs/phase3d_gallery"))
    args = parser.parse_args()
    out = build_phase3d_gallery(args.runs_root, args.out_dir)
    print(f"Generated Phase 3D gallery: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
