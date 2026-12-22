#!/usr/bin/env python3
"""Build a self-contained, offline HTML gallery for Phase 3B.1 render evidence."""

from __future__ import annotations

import argparse
import html
import json
import os
from pathlib import Path
from urllib.parse import quote


SCENES = ("juvenile", "leon", "flowering")
CYCLES_VIEWS = ("aerial", "exterior", "robot_height", "zed_80deg", "aisle_eye")
GAZEBO_VIEWS = ("aerial", "exterior", "robot_height", "zed_headland", "interior")
STABLE_REVIEW = Path("/media/robotica/2TB/geozigzag_phase3a_runs/review04/index.html")


def local_href(path: Path, output_dir: Path) -> str:
    """Return an HTML-safe relative file URL from the generated page."""
    relative = os.path.relpath(path.resolve(), output_dir.resolve())
    return quote(Path(relative).as_posix(), safe="/._-()")


def read_scene(path: Path) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
        return value if isinstance(value, dict) else {}
    except (OSError, json.JSONDecodeError):
        return {}


def image_cards(
    folder: Path,
    names: tuple[str, ...],
    suffix: str,
    output_dir: Path,
    nested: bool = False,
):
    cards = []
    for name in names:
        if nested:
            view_dir = folder / name
            matches = sorted(view_dir.glob(f"*{suffix}")) if view_dir.is_dir() else []
        else:
            matches = sorted(folder.glob(f"{name}*{suffix}")) if folder.is_dir() else []
        if not matches:
            cards.append(
                '<article class="card missing"><div class="placeholder">No image found</div>'
                f"<h3>{html.escape(name.replace('_', ' ').title())}</h3></article>"
            )
            continue
        for path in matches:
            label = name.replace("_", " ").title()
            cards.append(
                '<article class="card">'
                f'<a href="{html.escape(local_href(path, output_dir), quote=True)}">'
                f'<img src="{html.escape(local_href(path, output_dir), quote=True)}" '
                f'alt="{html.escape(label)}" loading="lazy"></a>'
                f"<h3>{html.escape(label)}</h3></article>"
            )
    return "\n".join(cards)


def scene_section(root: Path, scene: str, output_dir: Path) -> str:
    metadata = read_scene(root / scene / "scene.json")
    subtitle = " · ".join(
        [
            str(metadata.get("stage", "")),
            f"{metadata.get('rows')} rows × {metadata.get('length_m')} m",
            f"{metadata.get('emerged')} plants",
            f"{metadata.get('missing')} missing",
            f"{metadata.get('heading_deg')}° ENU",
            f"Seed {metadata.get('seed')}",
        ]
    )
    subtitle = html.escape(str(subtitle))
    cycles = image_cards(root / f"{scene}-cycles", CYCLES_VIEWS, ".png", output_dir)
    gz_root = root / f"{scene}-gz" / "images"
    gazebo = image_cards(gz_root, GAZEBO_VIEWS, "0001.jpg", output_dir, nested=True)
    meta_link = ""
    scene_json = root / scene / "scene.json"
    if scene_json.is_file():
        meta_link = (
            f'<a class="meta-link" href="{html.escape(local_href(scene_json, output_dir), quote=True)}">'
            "View scene.json</a>"
        )
    return f"""
    <section class="scene" id="{html.escape(scene)}">
      <header class="scene-head"><div><p class="eyebrow">Scenario</p>
        <h2>{html.escape(scene.title())}</h2><p>{subtitle}</p></div>{meta_link}</header>
      <section class="renderer cycles"><div class="renderer-head"><span class="tag">BLENDER · CYCLES</span>
        <h3>Offline material and shape renders</h3><p>The same crop mesh with offline materials, soil and lighting.</p></div>
        <div class="grid">{cycles}</div></section>
      <section class="renderer gazebo"><div class="renderer-head"><span class="tag">GAZEBO CLASSIC</span>
        <h3>Simulation camera evidence</h3><p>Five static RGB cameras. The ZED view approximates the simulated field of view and mounting height.</p></div>
        <div class="grid">{gazebo}</div></section>
    </section>"""


def build_html(root: Path, output: Path) -> str:
    output_dir = output.parent
    sections = "\n".join(scene_section(root, name, output_dir) for name in SCENES)
    stable_link = ""
    if STABLE_REVIEW.is_file():
        stable_link = (
            f'<a class="reference" href="{html.escape(local_href(STABLE_REVIEW, output_dir), quote=True)}">'
            "Open stable Phase 3A review04 gallery ↗</a>"
        )
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GeoZigZag Phase 3B.1 — Render Gallery</title>
<style>
:root{{--ink:#e8f0ec;--muted:#a9bbb2;--bg:#101713;--panel:#17211b;--line:#2b3b32;--accent:#c5e85f;--blue:#8bd5d0}}
*{{box-sizing:border-box}} body{{margin:0;background:radial-gradient(ellipse at 70% -15%,#263d2d 0,transparent 42%),var(--bg);color:var(--ink);font:16px/1.5 system-ui,-apple-system,Segoe UI,sans-serif}}
a{{color:var(--accent)}} .wrap{{width:min(1240px,calc(100% - 40px));margin:auto}} .hero{{padding:52px 0 34px;border-bottom:1px solid var(--line)}}
.eyebrow,.tag{{font-size:.72rem;letter-spacing:.14em;text-transform:uppercase;font-weight:750;color:var(--accent)}} h1{{font-size:clamp(2rem,4vw,3.8rem);line-height:1.04;max-width:850px;margin:.45rem 0 1rem;letter-spacing:-.04em}}
.hero p,.scene-head p,.renderer-head p{{color:var(--muted);max-width:760px;margin:.25rem 0}} .reference{{display:inline-block;margin-top:18px;padding:10px 14px;border:1px solid #536a45;border-radius:8px;text-decoration:none;background:#1a281b}}
nav{{display:flex;gap:10px;flex-wrap:wrap;margin-top:22px}} nav a,.meta-link{{border:1px solid var(--line);border-radius:999px;padding:6px 12px;text-decoration:none;color:var(--ink);font-size:.85rem}}
.scene{{padding:38px 0 45px;border-bottom:1px solid var(--line)}} .scene-head{{display:flex;align-items:end;justify-content:space-between;gap:20px;margin-bottom:20px}} .scene-head h2{{font-size:2rem;margin:0;letter-spacing:-.025em}}
.renderer{{border:1px solid var(--line);border-radius:13px;background:var(--panel);padding:22px;margin:16px 0}} .renderer.cycles{{border-left:4px solid #d59fff}} .renderer.gazebo{{border-left:4px solid var(--blue)}}
.renderer-head{{display:grid;grid-template-columns:1fr;gap:2px;margin-bottom:16px}} .renderer-head h3{{margin:4px 0 0;font-size:1.2rem}} .cycles .tag{{color:#e2baff}} .gazebo .tag{{color:var(--blue)}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,290px),1fr));gap:13px}} .card{{min-width:0;background:#0e1511;border:1px solid var(--line);border-radius:9px;overflow:hidden}}
.card img{{display:block;width:100%;height:230px;object-fit:contain;background:#090d0b}} .card h3{{font-size:.88rem;margin:10px 12px 12px;color:#dbe8df}} .placeholder{{height:150px;display:grid;place-items:center;color:#83958b;background:#121a15}} .missing{{opacity:.7}}
footer{{padding:24px 0 42px;color:var(--muted);font-size:.85rem}} @media(max-width:600px){{.wrap{{width:min(100% - 24px,1240px)}}.renderer{{padding:14px}}.scene-head{{align-items:start;flex-direction:column}}}}
</style></head><body><main class="wrap"><header class="hero"><p class="eyebrow">GeoZigZag · Phase 3B.1</p><h1>Maize scene render gallery</h1>
<p>Static, offline review of the juvenile, León field and flowering scenarios. Compare the plant geometry in Cycles with the RGB observations in Gazebo.</p>
{stable_link}<nav aria-label="Scenarios">{"".join(f'<a href="#{s}">{s.title()}</a>' for s in SCENES)}</nav></header>
{sections}<footer>Generated from local evidence files. T0 flat soil · rigid stems · visual foliage · simulation only.</footer></main></body></html>"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "evidence_root",
        type=Path,
        help="Root containing scene.json and renderer folders",
    )
    parser.add_argument("html_output", type=Path, help="Fresh HTML output path")
    args = parser.parse_args()
    root = args.evidence_root.expanduser().resolve()
    output = args.html_output.expanduser().resolve()
    if not root.is_dir():
        parser.error(f"evidence root is not a directory: {root}")
    if output.exists():
        parser.error(f"refusing to overwrite existing output: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(build_html(root, output), encoding="utf-8")
    print(f"Wrote offline gallery: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
