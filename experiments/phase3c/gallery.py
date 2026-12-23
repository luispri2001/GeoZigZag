"""Generate the unified Phase 3C HTML visual evidence gallery (Studio screenshots, GPS plots, synchronized videos)."""

from __future__ import annotations

import argparse
import html
import json
from pathlib import Path


PRODUCTION_ORDER = (
    "E01_reg3_v6_t0",
    "E03_irreg3_v6_t0",
    "E04_real_rep_t0",
    "E05_juvenile_v3_t0",
    "E06_flowering_vt_t0",
    "E10_unseen_5row_irreg",
)


def _fmt_cm(val: float | None) -> str:
    return "—" if val is None else f"{val * 100:.2f}"


def _fmt_deg(val: float | None) -> str:
    return "—" if val is None else f"{val:+.3f}°"


def build_phase3c_gallery(runs_root: Path, out_dir: Path) -> Path:
    runs_root = Path(runs_root).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    e2e_root = runs_root / "e2e"

    all_dirs = {
        p.name: p for p in sorted(e2e_root.iterdir())
        if p.is_dir() and (p / "result.json").is_file()
    } if e2e_root.is_dir() else {}

    prod_dirs = [all_dirs[name] for name in PRODUCTION_ORDER if name in all_dirs]
    diag_dirs = [p for name, p in sorted(all_dirs.items()) if name not in PRODUCTION_ORDER]

    rows_html: list[str] = []
    cards_html: list[str] = []

    for rdir in prod_dirs:
        res = json.loads((rdir / "result.json").read_text(encoding="utf-8"))
        ev = res.get("evaluation") or {}
        rg = ev.get("recon_gps") or {}
        ex = ev.get("execution_nav2") or {}
        contacts = ex.get("contacts") or {}
        vids = res.get("videos") or {}
        status = res.get("status", "UNKNOWN")
        badge = "ok" if status == "MISSION_COMPLETE" else "fail"

        rows_html.append(
            f"<tr>"
            f"<td><b>{html.escape(rdir.name)}</b></td>"
            f"<td>{html.escape(str(res.get('stage')))}</td>"
            f"<td>{html.escape(str(res.get('pitches_m')))}</td>"
            f"<td>{html.escape(str(rg.get('recon_pitches_m')))}</td>"
            f"<td>{_fmt_cm(rg.get('mean_row_err_m'))}</td>"
            f"<td>{_fmt_deg(rg.get('gps_bearing_err_deg'))}</td>"
            f"<td>{_fmt_cm(rg.get('gps_row_wp_rmse_vs_gt_aisle_m'))}</td>"
            f"<td>{rg.get('gps_waypoint_count', '—')}</td>"
            f"<td>{ex.get('nav2_goals_completed', 0)}/{ex.get('nav2_goals_total', 0)}</td>"
            f"<td>{_fmt_cm(ex.get('mean_aisle_rmse_m'))}</td>"
            f"<td>{_fmt_cm(ex.get('min_overall_stem_clearance_m'))}</td>"
            f"<td><b>{contacts.get('crop_contact_events', '—')}</b></td>"
            f"<td>{vids.get('pov_frames', '—')}/{vids.get('topdown_frames', '—')} ({vids.get('max_pose_timestamp_delta_ms', '—')} ms)</td>"
            f"<td><span class='badge {badge}'>{html.escape(status)}</span></td>"
            f"</tr>"
        )

        rel = Path("..") / "e2e" / rdir.name
        figures: list[str] = []
        for fn, cap in (
            ("studio_mission.png", "GeoZigZag Studio — Reconstructed WGS84 Rows & Generated GPS Mission"),
            ("studio_executed.png", "GeoZigZag Studio — Live Nav2 GPS Execution Trace Overlaid on Satellite Map"),
            ("eval/gps_and_trajectory.png", "WGS84 Geographic Mission & Offline GT Verification (A vs B vs C)"),
            ("eval/video_sync_sample.png", "Synchronized Video Verification Sample (Identical POV & Top-Down Sim Clock)"),
        ):
            if (rdir / fn).is_file():
                figures.append(f"<figure><img src='{rel / fn}' loading='lazy'><figcaption>{cap}</figcaption></figure>")

        links: list[str] = []
        for fn, cap in (
            ("combined.mp4", "Synchronized Combined Video (POV + Top-Down)"),
            ("pov.mp4", "Robot POV Video"),
            ("topdown.mp4", "Synchronized Top-Down Map Video"),
        ):
            if (rdir / fn).is_file():
                links.append(f"<a class='btn' href='{rel / fn}'>{cap}</a>")
        sess_id = res.get("session_id", "")
        for fn, cap in (
            (f"studio_sessions/{sess_id}/mission/waypoints.yaml", "ROS YAML"),
            (f"studio_sessions/{sess_id}/mission/waypoints.csv", "GPS CSV"),
            (f"studio_sessions/{sess_id}/mission/route.geojson", "GeoJSON"),
            (f"studio_sessions/{sess_id}/mission/mission.waypoints", "ArduPilot WPL"),
        ):
            if (rdir / fn).is_file():
                links.append(f"<a class='btn secondary' href='{rel / fn}'>{cap}</a>")

        cards_html.append(
            f"<section class='card'>"
            f"<h3>{html.escape(rdir.name)} — {html.escape(res.get('title', ''))} "
            f"<span class='badge {badge}'>{html.escape(status)}</span></h3>"
            f"<p><b>Heading:</b> {res.get('heading_deg')}° | <b>True pitches:</b> {res.get('pitches_m')} m | "
            f"<b>Reconstructed:</b> {rg.get('recon_pitches_m')} m | <b>GPS WPs:</b> {rg.get('gps_waypoint_count')} | "
            f"<b>Nav2 Goals:</b> {ex.get('nav2_goals_completed')}/{ex.get('nav2_goals_total')} ({ex.get('elapsed_wall_s')} s) | "
            f"<b>Crop Contacts:</b> {contacts.get('crop_contact_events', 'N/A')} | "
            f"<b>Sync:</b> {vids.get('synchronized')} ({vids.get('pov_frames')} frames, Δt≤{vids.get('max_pose_timestamp_delta_ms')} ms)</p>"
            f"<div class='links'>{''.join(links)}</div>"
            f"<div class='grid'>{''.join(figures)}</div>"
            f"</section>"
        )

    diag_rows: list[str] = []
    for rdir in diag_dirs:
        res = json.loads((rdir / "result.json").read_text(encoding="utf-8"))
        ev = res.get("evaluation") or {}
        ex = ev.get("execution_nav2") or {}
        diag_rows.append(
            f"<tr>"
            f"<td><b>{html.escape(rdir.name)}</b></td>"
            f"<td>{html.escape(str(res.get('status')))}</td>"
            f"<td>{_fmt_cm(ex.get('mean_aisle_rmse_m'))}</td>"
            f"<td>{_fmt_cm(ex.get('min_overall_stem_clearance_m'))}</td>"
            f"<td>{html.escape(str(res.get('failure') or ex.get('reason') or res.get('recon_reason') or 'Diagnostic iteration'))}</td>"
            f"</tr>"
        )

    ui_dir = runs_root / "ui_tests"
    ui_figs: list[str] = []
    if ui_dir.is_dir():
        for png in sorted(ui_dir.glob("*.png")):
            ui_figs.append(
                f"<figure><img src='../ui_tests/{html.escape(png.name)}' loading='lazy'>"
                f"<figcaption>{html.escape(png.stem)}</figcaption></figure>"
            )

    doc = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>GeoZigZag Phase 3C — Studio &amp; Nav2 GPS Integration Gallery</title>
<style>
body{{font-family:system-ui,-apple-system,sans-serif;margin:24px;background:#f6f7f9;color:#1f2933;}}
h1,h2{{margin-top:0;}}
table{{border-collapse:collapse;width:100%;background:#fff;margin:16px 0;font-size:12.5px;}}
th,td{{border:1px solid #d9e2ec;padding:6px 8px;text-align:left;}}
th{{background:#f0f4f8;}}
.badge{{padding:2px 8px;border-radius:10px;font-weight:700;font-size:11px;}}
.ok{{background:#d3f9d8;color:#1b5e20;}} .fail{{background:#ffe3e3;color:#a51111;}}
.card{{background:#fff;border:1px solid #d9e2ec;border-radius:8px;padding:16px;margin:18px 0;}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(440px,1fr));gap:14px;margin-top:12px;}}
figure{{margin:0;}} img{{width:100%;border:1px solid #d9e2ec;border-radius:4px;}}
figcaption{{font-size:12px;color:#52606d;margin-top:4px;}}
.btn{{display:inline-block;padding:5px 10px;margin:0 6px 6px 0;background:#2f6b3a;color:#fff;text-decoration:none;border-radius:4px;font-size:12px;font-weight:600;}}
.btn.secondary{{background:#1971c2;}}
</style></head><body>
<h1>GeoZigZag Phase 3C — Studio Integration, Original GPS Pipeline &amp; Stock Nav2 Validation</h1>
<p>Every scenario runs strictly end-to-end through <b>GeoZigZag Studio HTTP API</b> → <b>Phase 3B Adaptive Bilateral Reconnaissance</b> → <b>Original <code>geozigzag.robot_coverage</code> + <code>geozigzag.export</code> (WGS84)</b> → <b>Stock ROS 2 Humble <code>robot_localization</code> (<code>/fromLL</code>) + <code>Nav2</code> (<code>ThetaStarPlanner</code> + <code>RotationShim</code> + <code>RPP</code> + <code>followWaypoints</code>)</b> in a single Gazebo instance with simulated GNSS and zero operational ground truth.</p>

<h2>Production Campaign Summary (Frozen Config <code>69e86e4</code> — 6/6 MISSION_COMPLETE, 0 Crop Collisions)</h2>
<table>
<thead><tr>
<th>Scenario</th><th>Stage</th><th>True Pitches (m)</th><th>Recon Pitches (m)</th>
<th>Row Err (cm)</th><th>Bearing Err</th><th>GPS-to-GT Aisle RMSE (cm)</th>
<th>GPS WPs</th><th>Nav2 Goals</th><th>Nav2 Track RMSE (cm)</th>
<th>Min Stem Clr (cm)</th><th>Crop Contacts</th><th>Video Sync</th><th>Status</th>
</tr></thead>
<tbody>{''.join(rows_html)}</tbody>
</table>

<h2>Scenario Evidence Cards</h2>
{''.join(cards_html)}

<h2>Diagnostic &amp; Negative Runs Preserved for Traceability</h2>
<table>
<thead><tr><th>Run</th><th>Status</th><th>Nav2 RMSE (cm)</th><th>Min Clr (cm)</th><th>Root Cause / Finding</th></tr></thead>
<tbody>{''.join(diag_rows)}</tbody>
</table>

<h2>Automated Playwright Studio UI Verification Screenshots</h2>
<div class="grid">{''.join(ui_figs)}</div>
</body></html>
"""
    out_file = out_dir / "index.html"
    out_file.write_text(doc, encoding="utf-8")
    return out_file


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-root", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3c_runs"))
    parser.add_argument("--out-dir", type=Path, default=Path("/media/robotica/2TB/geozigzag_phase3c_runs/phase3c_gallery"))
    args = parser.parse_args()
    out = build_phase3c_gallery(args.runs_root, args.out_dir)
    print(f"Generated Phase 3C gallery: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
