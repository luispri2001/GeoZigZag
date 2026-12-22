"""Build a self-contained, offline HTML index for Phase 3A experiment artifacts."""

from __future__ import annotations

import argparse
import html
import json
import os
from pathlib import Path
from typing import Any
from urllib.parse import quote


def _read(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def _rel(path: Path, output: Path) -> str:
    return quote(Path(os.path.relpath(path, output.parent)).as_posix(), safe="/._-")


def _metric(value: Any, unit: str = "", digits: int = 3) -> str:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return "—"
    return f"{number:.{digits}f}{unit}" if number == number else "—"


def _campaign_cards(runs: Path) -> list[dict[str, Any]]:
    cards: list[dict[str, Any]] = []
    for campaign_name in ("campaign_v2", "campaign_v3", "continuous"):
        campaign = runs / campaign_name
        summary = _read(campaign / "summary.json")
        by_id = {str(item.get("scenario_id")): item for item in summary.get("scenarios", []) if isinstance(item, dict)}
        folders = {folder.name: folder for folder in campaign.glob("*" if campaign_name=="continuous" else "S[0-9][0-9]") if folder.is_dir()}
        scenario_ids = sorted(set(folders) | set(by_id))
        for scenario_id in scenario_ids:
            folder = folders.get(scenario_id, campaign / scenario_id)
            result = _read(folder / "result.json") or by_id.get(scenario_id, {})
            if not result:
                continue
            metrics = result.get("trajectory_metrics") or _read(folder / "eval" / "trajectory_metrics.json")
            comparison = result.get("comparison_summary") or _read(folder / "score" / "comparison.json")
            metrics = metrics if isinstance(metrics, dict) else {}
            comparison = comparison if isinstance(comparison, dict) else {}
            campaign_status = result.get("status", "in progress")
            stages = result.get("stages", {})
            execution = str(stages.get("execution", ""))
            status = "MISSION_COMPLETE" if campaign_status == "MISSION_COMPLETE" else (
                "MISSION_COMPLETE" if result.get("mission_status") == "mission_complete" else
                "IN PROGRESS" if execution in ("", "PENDING") else execution)
            if "status" in result:
                status = campaign_status
            sid = str(result.get("scenario_id") or folder.name)
            title = result.get("label") or (f"Continuous ({sid})" if campaign_name == "continuous" else folder.name)
            cards.append({"id": folder.name, "title": title,
                          "description": result.get("description", ""), "status": status,
                          "heading": result.get("heading_deg"), "rows": result.get("row_count"),
                          "spacing": result.get("row_spacing_m"), "metrics": metrics,
                          "comparison": comparison, "dir": folder,
                          "holdout": folder.name in {"S08", "S09"} or sid.startswith("G"),
                          "stages": stages})
    return cards


def _standalone_cards(runs: Path) -> list[dict[str, Any]]:
    cards = []
    for name in ("exec04", "exec05", "exec06"):
        folder = runs / name
        if not folder.exists():
            continue
        metrics = _read(runs / f"{name}_eval" / "trajectory_metrics.json")
        events = folder / "events.jsonl"
        complete = False
        if events.is_file():
            try:
                complete = any(json.loads(line).get("event") == "mission_complete" for line in events.read_text().splitlines())
            except (OSError, ValueError):
                pass
        cards.append({"id": name.upper(), "title": "Nominal execution", "description": "Seed 301 baseline",
                      "status": "MISSION_COMPLETE" if complete else "INCOMPLETE / FAILED",
                      "metrics": metrics, "comparison": {}, "dir": folder, "stages": {}})
    for folder in sorted(runs.glob("retest_*")):
        if not folder.is_dir():
            continue
        metrics = _read(folder / "eval" / "trajectory_metrics.json")
        if not metrics:
            continue
        cards.append({
            "id": folder.name, "title": "Controlled staged A/B",
            "description": str(metrics.get("stop_reason") or "Completed staged retest"),
            "status": "MISSION_COMPLETE" if metrics.get("completed") else "EXECUTION_FAILED",
            "heading": metrics.get("heading_deg"), "metrics": metrics, "comparison": {},
            "dir": folder, "stages": {},
        })
    return cards


def _assets(card: dict[str, Any], output: Path) -> tuple[str, str, str]:
    folder: Path = card["dir"]
    candidates = {
        "video": [folder / "combined.mp4", folder / "exec" / "pov.mp4", folder / "pov.mp4", folder / "topdown.mp4"],
        "map": [folder / "eval" / "trajectory.svg", folder / "eval" / "trajectory.png",
                folder / "trajectory.svg", folder / "trajectory.png"],
        "thumbnail": [folder / "survey_frames" / "key_00_0000000ms.png", folder / "exec" / "frames" / "key_00_0000000ms.png"],
    }
    if card["id"].startswith("EXEC"):
        base = folder.parent / (folder.name + "_eval")
        candidates["map"].insert(0, base / "trajectory.svg")
        candidates["video"].insert(0, base / "combined.mp4")
    candidates["thumbnail"].extend(sorted(folder.glob("survey_frames/key*.png")))
    candidates["thumbnail"].extend(sorted(folder.glob("frames/key*.png")))
    candidates["video"].insert(0, folder / "aligned.mp4")
    found = []
    for key in ("video", "map", "thumbnail"):
        path = next((p for p in candidates[key] if p.is_file()), None)
        found.append(_rel(path, output) if path else "")
    return tuple(found)  # type: ignore[return-value]


def render(runs_root: Path, output: Path, *, extra_roots: list[Path] | None = None) -> int:
    runs_root, output = runs_root.resolve(), output.resolve()
    roots = [runs_root, *(Path(r).resolve() for r in (extra_roots or []))]
    cards: list[dict[str, Any]] = []
    for root in roots:
        cards.extend(_campaign_cards(root) + _standalone_cards(root))
    if not cards:
        raise ValueError(f"No campaign results found under {runs_root}")
    rows = []
    summary = output.parent / "campaign_summary.png"
    overview = f'<img style="width:100%" src="{_rel(summary,output)}" alt="Campaign metrics">' if summary.exists() else ""
    for card in cards:
        video, map_path, thumbnail = _assets(card, output)
        overlay = output.parent / (card["id"]+".svg")
        if overlay.exists():
            thumbnail = _rel(overlay, output)
        m = card["metrics"]
        if not isinstance(m, dict):
            m = {}
        ab = m.get("a_vs_b", {}) if isinstance(m.get("a_vs_b"), dict) else {}
        bc = m.get("b_vs_c", {}) if isinstance(m.get("b_vs_c"), dict) else {}
        loc = m.get("localization", {}) if isinstance(m.get("localization"), dict) else {}
        if not loc:
            loc = m.get("estimate_vs_c", {}) if isinstance(m.get("estimate_vs_c"), dict) else {}
        contacts = m.get("contacts", {}) if isinstance(m.get("contacts"), dict) else {}
        complete = card["status"] == "MISSION_COMPLETE" or m.get("completed") is True
        badge = "success" if complete else "pending"
        holdout = ' <span class="tag">HOLDOUT</span>' if card.get("holdout") else ""
        media = ""
        if video:
            media += f'<video controls preload="metadata" src="{html.escape(video, quote=True)}"></video>'
        if map_path:
            media += f'<a class="map" href="{html.escape(map_path, quote=True)}"><img loading="lazy" src="{html.escape(map_path, quote=True)}" alt="Trajectory comparison for {html.escape(card["id"])}"></a>'
        elif thumbnail:
            media += f'<img class="thumb" loading="lazy" src="{html.escape(thumbnail, quote=True)}" alt="RGB-D survey frame for {html.escape(card["id"])}">'
        if not media:
            media = '<p class="muted">No video or trajectory figure has been saved yet.</p>'
        folder = card["dir"]
        extra = [("Reconstruction", overlay), ("Survey", folder/"survey_pov.mp4"), ("Camera", folder/"exec/pov.mp4"),
                 ("Camera", folder/"pov.mp4"), ("Overhead", folder/"topdown.mp4"),
                 ("Metrics", folder/"eval/trajectory_metrics.json"), ("Run", folder/"result.json")]
        if card["id"].startswith("EXEC"):
            base = folder.parent/(folder.name+"_eval")
            extra.extend([("Overhead", base/"topdown.mp4"), ("Metrics", base/"trajectory_metrics.json"),
                          ("Survey", runs_root/"survey01_pov.mp4")])
        if (folder/"combined.alignment.json").exists():
            extra.append(("Frame alignment", folder/"combined.alignment.json"))
        links = " · ".join(f'<a href="{_rel(file,output)}">{label}</a>' for label,file in extra if file.is_file())
        stages = card.get("stages", {})
        stage_line = " · ".join(f"{html.escape(str(k))}: {html.escape(str(v))}" for k, v in stages.items()) if stages else ""
        rows.append(f'''<article class="card" data-status="{badge}">
<header><div><h2>{html.escape(str(card['id']))}{holdout} <small>{html.escape(str(card['title']))}</small></h2>
<p>{html.escape(str(card.get('description', '')))}</p></div><b class="badge {badge}">{html.escape(str(card['status']))}</b></header>
<div class="facts">{_fact('Heading', _metric(card.get('heading'), '°', 1))}{_fact('Rows', card.get('rows', '—'))}{_fact('Pitch', _metric(card.get('spacing'), ' m', 2))}
{_fact('A → B lateral RMSE', _metric(ab.get('lateral_rmse_m'), ' m', 4))}{_fact('B → C lateral RMSE', _metric(bc.get('lateral_rmse_m', m.get('lateral_rmse_m')), ' m', 4))}{_fact('Estimate XY RMSE', _metric(loc.get('xy_rmse_m'), ' m', 4))}
{_fact('Clearance', _metric((m.get('clearance') or {}).get('minimum_m') if isinstance(m.get('clearance'), dict) else (m.get('sweep_c') or {}).get('minimum_clearance_m'), ' m', 3))}{_fact('Crop contacts', contacts.get('crop_contact_rows', m.get('crop_contact_rows', '—')))}{_fact('Waypoints', f"{m.get('waypoints_completed', '—')} / {m.get('waypoints_total', '—')}")}</div>
<div class="media">{media}</div><nav>{links}</nav>{f'<p class="stages">{stage_line}</p>' if stage_line else ''}</article>''')
    n_success = sum(c["status"] == "MISSION_COMPLETE" or c["metrics"].get("completed") is True for c in cards)
    svg = _chart(cards)
    document = f'''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GeoZigZag Phase 3A campaign</title><style>
:root{{color-scheme:light;--ink:#17232b;--muted:#60717b;--line:#dce4e5;--green:#147d64;--amber:#956100}}*{{box-sizing:border-box}}body{{margin:0;background:#f3f6f5;color:var(--ink);font:16px/1.5 system-ui,sans-serif}}main{{max-width:1220px;margin:auto;padding:32px 22px 64px}}h1{{font-size:clamp(2rem,4vw,3.3rem);margin:.1em 0}}h2{{margin:0;font-size:1.35rem}}h2 small{{font-size:.92rem;font-weight:500;color:var(--muted)}}p{{margin:.35em 0;color:var(--muted)}}.summary,.card{{background:white;border:1px solid var(--line);border-radius:16px;box-shadow:0 6px 22px #17232b0a}}.summary{{padding:22px;margin:24px 0}}.summary strong{{color:var(--green);font-size:1.3rem}}.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,520px),1fr));gap:18px}}.card{{padding:20px;min-width:0}}header{{display:flex;justify-content:space-between;gap:12px;align-items:flex-start}}.badge,.tag{{display:inline-block;border-radius:20px;padding:4px 10px;background:#edf1f0;font-size:.73rem;letter-spacing:.04em;white-space:nowrap}}.success{{background:#dcf4eb;color:#09664f}}.pending{{background:#fff1cf;color:var(--amber)}}.tag{{background:#dcecff;color:#17518b;margin-left:6px}}.facts{{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px;margin:18px 0}}.fact{{border:1px solid var(--line);border-radius:9px;padding:9px;min-width:0}}.fact span{{display:block;font-size:.73rem;color:var(--muted)}}.fact strong{{font-size:1.03rem;overflow-wrap:anywhere}}.media{{display:grid;gap:10px}}video,.map img,.thumb{{display:block;width:100%;max-height:360px;object-fit:contain;background:#101719;border-radius:9px}}.map img{{background:#fff;border:1px solid var(--line)}}.stages{{font-size:.76rem;margin-top:12px}}.muted{{color:#819096}}svg{{width:100%;height:auto;max-height:230px}}.bar{{fill:#268d70}}.bar.fail{{fill:#d7a43c}}.axis{{stroke:#becbca}}.label{{font:12px system-ui;fill:#53646b}}@media(max-width:560px){{main{{padding:18px 12px}}.facts{{grid-template-columns:repeat(2,minmax(0,1fr))}}header{{display:block}}}}
</style><main><h1>GeoZigZag · Phase 3A</h1><p>Offline index of simulated acquisition, reconstruction, planning, navigation and evaluation artifacts.</p>
<section class="summary"><strong>{n_success} / {len(cards)} missions complete</strong><p>Includes development retries. Staged runs start at B. Continuous runs include approach. Historical combined videos have independent playback speeds. Foliage is visual, contacts measure stems. Missing metrics and media indicate evidence that has not been generated.</p>{svg}{overview}</section><section class="grid">{''.join(rows)}</section></main></html>'''
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(document, encoding="utf-8")
    return len(cards)


def _fact(label: str, value: Any) -> str:
    return f'<div class="fact"><span>{html.escape(label)}</span><strong>{html.escape(str(value))}</strong></div>'


def _chart(cards: list[dict[str, Any]]) -> str:
    width, height, margin, row_h = 900, 45, 28, 27
    height += len(cards) * row_h
    bars = []
    for index, card in enumerate(cards):
        y = margin + index * row_h
        done = card["status"] == "MISSION_COMPLETE" or card["metrics"].get("completed") is True
        label = html.escape(str(card["id"]))
        bars.append(f'<text class="label" x="2" y="{y + 15}">{label}</text><rect class="bar{"" if done else " fail"}" x="175" y="{y}" width="{width - 355}" height="17" rx="5"/><text class="label" x="{width - 155}" y="{y + 14}">{"complete" if done else "pending / failed"}</text>')
    return f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="Mission completion summary">{"".join(bars)}</svg>'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_root", type=Path, help="Primary Phase 3A runs directory")
    parser.add_argument("output_html", type=Path, help="HTML output path")
    parser.add_argument("--extra-root", type=Path, action="append", default=[], help="Additional runs roots to include")
    args = parser.parse_args(argv)
    count = render(args.runs_root, args.output_html, extra_roots=args.extra_root)
    print(f"Indexed {count} runs in {args.output_html.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
