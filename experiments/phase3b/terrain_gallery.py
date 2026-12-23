"""Build a compact offline HTML gallery for Phase 3B terrain-drive evidence.

Usage: python3 -m experiments.phase3b.terrain_gallery RUNS_DIR FRESH_OUT_DIR
Reads T0..T4 raw RGB/depth and simulation telemetry; writes only to output dir.
"""

from __future__ import annotations

import argparse
import html
import json
import math
import os
import struct
from pathlib import Path
from urllib.parse import quote

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

LEVELS = ("T0", "T1", "T2", "T3", "T4")


def _json(path: Path) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(value, dict):
            return value
    except (OSError, json.JSONDecodeError):
        pass
    return {}


def _href(path: Path, output: Path) -> str:
    return quote(
        Path(os.path.relpath(path.resolve(), output.resolve())).as_posix(),
        safe="/._-()",
    )


def _raw_image(folder: Path, kind: str):
    info = _json(folder / f"{kind}.json")
    raw_name = info.get("raw_file", f"{kind}.raw")
    raw_path = folder / raw_name
    width, height = int(info.get("width_px", 0)), int(info.get("height_px", 0))
    step = int(info.get("step_bytes", 0))
    encoding = str(info.get("encoding", ""))
    if width <= 0 or height <= 0 or step <= 0:
        raise ValueError(f"missing or invalid {kind} dimensions/step metadata")
    data = raw_path.read_bytes()
    if len(data) < height * step:
        raise ValueError(
            f"truncated {kind} data: {len(data)} bytes, need at least {height * step}"
        )
    if kind == "rgb":
        if encoding.lower() != "rgb8" or step < width * 3:
            raise ValueError(f"unsupported RGB encoding/step: {encoding}, {step}")
        rows = np.frombuffer(data[: height * step], dtype=np.uint8).reshape(
            height, step
        )
        array = rows[:, : width * 3].reshape(height, width, 3).copy()
        return array, info
    if encoding.upper() != "32FC1" or step < width * 4:
        raise ValueError(f"unsupported depth encoding/step: {encoding}, {step}")
    endian = ">" if bool(info.get("is_bigendian", False)) else "<"
    array = np.ndarray(
        (height, width), dtype=f"{endian}f4", buffer=data, strides=(step, 4)
    ).astype(np.float32, copy=True)
    return array, info


def _first_odometry_time(path: Path):
    try:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    record = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if record.get("kind") == "odom" and math.isfinite(
                    float(record["sim_time_s"])
                ):
                    return float(record["sim_time_s"])
    except (OSError, KeyError, TypeError, ValueError):
        return None
    return None


def _pose_series(run: Path):
    first_odom = _first_odometry_time(run / "drive" / "telemetry.jsonl")
    if first_odom is None:
        raise ValueError("no first odometry timestamp in drive/telemetry.jsonl")
    times, rolls, pitches, heights = [], [], [], []
    with (run / "world" / "poses.csv").open(encoding="utf-8", newline="") as stream:
        import csv

        reader = csv.DictReader(stream)
        required = {"stamp_ns", "bz", "bqx", "bqy", "bqz", "bqw"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError(
                "world/poses.csv lacks stamp_ns/bz/base quaternion columns"
            )
        for row in reader:
            try:
                timestamp = int(row["stamp_ns"]) / 1e9
                if timestamp < first_odom:
                    continue
                qx, qy, qz, qw = (
                    float(row[key]) for key in ("bqx", "bqy", "bqz", "bqw")
                )
                roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                sinp = 2 * (qw * qy - qz * qx)
                pitch = (
                    math.copysign(math.pi / 2, sinp)
                    if abs(sinp) >= 1
                    else math.asin(sinp)
                )
                bz = float(row["bz"])
            except (KeyError, TypeError, ValueError, OverflowError):
                continue
            if all(math.isfinite(v) for v in (timestamp, roll, pitch, bz)):
                times.append(timestamp - first_odom)
                rolls.append(math.degrees(roll))
                pitches.append(math.degrees(pitch))
                heights.append(bz)
    if not times:
        raise ValueError("poses.csv has no valid base poses after first odometry")
    return times, rolls, pitches, heights, first_odom


def _plot_dynamics(runs: dict, output: Path):
    fig, axes = plt.subplots(
        3, 1, figsize=(9.2, 6.4), sharex=True, constrained_layout=True
    )
    series = []
    for level, run in runs.items():
        try:
            values = _pose_series(run)
            series.append((level, values))
        except (OSError, ValueError) as exc:
            continue
    if not series:
        raise ValueError("no valid poses.csv series after first odometry")
    for level, (times, rolls, pitches, heights, _) in series:
        axes[0].plot(times, pitches, lw=1.15, label=level)
        axes[1].plot(times, rolls, lw=1.15, label=level)
        axes[2].plot(times, heights, lw=1.15, label=level)
    for ax, title, unit in zip(
        axes, ("Pitch", "Roll", "Base elevation"), ("deg", "deg", "m")
    ):
        ax.set_ylabel(f"{title} ({unit})")
        ax.grid(True, alpha=0.25)
    axes[-1].set_xlabel("Time after first odometry (s)")
    axes[0].legend(ncol=len(series), loc="best", frameon=False)
    fig.suptitle("Simulated base attitude and elevation")
    path = output / "terrain_dynamics.png"
    fig.savefig(path, dpi=145, facecolor="white")
    plt.close(fig)
    return path, series


def _placeholder(title: str, reason: str) -> str:
    return (
        f'<article class="card missing"><h3>{html.escape(title)}</h3>'
        f"<p>{html.escape(reason)}</p></article>"
    )


def _image_card(path: Path, title: str, note: str, output: Path) -> str:
    href = html.escape(_href(path, output), quote=True)
    return (
        f'<article class="card"><a href="{href}"><img src="{href}" alt="{html.escape(title)}"></a>'
        f"<h3>{html.escape(title)}</h3><p>{html.escape(note)}</p></article>"
    )


def build_gallery(runs_dir: Path, output_dir: Path) -> str:
    output_dir.mkdir(parents=True, exist_ok=True)
    runs = {level: runs_dir / level for level in LEVELS}
    rgb_arrays, depth_arrays, metadata = {}, {}, {}
    errors = {}
    for level, run in runs.items():
        try:
            rgb_arrays[level], metadata[f"{level}_rgb"] = _raw_image(
                run / "drive", "rgb"
            )
        except (OSError, ValueError, TypeError) as exc:
            errors[f"{level}_rgb"] = str(exc)
        try:
            depth_arrays[level], metadata[f"{level}_depth"] = _raw_image(
                run / "drive", "depth"
            )
        except (OSError, ValueError, TypeError) as exc:
            errors[f"{level}_depth"] = str(exc)
    valid_depth = (
        np.concatenate(
            [
                arr[np.isfinite(arr) & (arr > 0)].ravel()
                for arr in depth_arrays.values()
                if np.any(np.isfinite(arr) & (arr > 0))
            ]
        )
        if any(np.any(np.isfinite(arr) & (arr > 0)) for arr in depth_arrays.values())
        else np.array([])
    )
    depth_range = (
        tuple(np.percentile(valid_depth, [2, 98])) if valid_depth.size else None
    )
    diagnostics = {}
    for level, depth in depth_arrays.items():
        valid = np.isfinite(depth) & (depth > 0)
        overlap = (
            valid & np.isfinite(depth_arrays["T0"]) & (depth_arrays["T0"] > 0)
            if "T0" in depth_arrays
            else None
        )
        diagnostics[level] = {
            "valid_fraction": float(valid.mean()),
            "median_depth_m": float(np.median(depth[valid])) if valid.any() else None,
            "median_absolute_change_from_T0_m": float(
                np.median(np.abs(depth[overlap] - depth_arrays["T0"][overlap]))
            )
            if overlap is not None and overlap.any()
            else None,
            "note": "Unregistered between runs. Includes viewpoint and attitude changes.",
        }
    (output_dir / "depth_summary.json").write_text(
        json.dumps(diagnostics, indent=2, allow_nan=False)
    )
    cards = []
    summaries = []
    for level, run in runs.items():
        capture = _json(run / "capture.json")
        terrain = capture.get("terrain", {})
        if level in rgb_arrays:
            rgb_path = output_dir / f"{level.lower()}_rgb.png"
            Image.fromarray(rgb_arrays[level], mode="RGB").save(rgb_path, optimize=True)
            rgb_meta = metadata[f"{level}_rgb"]
            cards.append(
                _image_card(
                    rgb_path,
                    f"{level} RGB snapshot",
                    f"{rgb_meta.get('topic', 'RGB topic unavailable')} · "
                    f"t={rgb_meta.get('sim_time_s', 'unknown')} s · "
                    f"{rgb_meta['width_px']} × {rgb_meta['height_px']} px · simulated raw RGB8",
                    output_dir,
                )
            )
        else:
            cards.append(
                _placeholder(
                    f"{level} RGB snapshot",
                    errors.get(f"{level}_rgb", "run directory missing"),
                )
            )
        if level in depth_arrays and depth_range:
            depth_path = output_dir / f"{level.lower()}_depth.png"
            arr = depth_arrays[level]
            masked = np.ma.masked_where(~np.isfinite(arr) | (arr <= 0), arr)
            fig, ax = plt.subplots(figsize=(6, 4), constrained_layout=True)
            im = ax.imshow(
                masked, cmap="viridis", vmin=depth_range[0], vmax=depth_range[1]
            )
            ax.set_title(f"{level} registered depth")
            ax.set_xlabel("Pixel x")
            ax.set_ylabel("Pixel y")
            fig.colorbar(im, ax=ax, label="Depth (m)")
            fig.savefig(depth_path, dpi=130, facecolor="white")
            plt.close(fig)
            info = metadata[f"{level}_depth"]
            cards.append(
                _image_card(
                    depth_path,
                    f"{level} depth snapshot",
                    f"Common 2nd–98th percentile range {depth_range[0]:.3f}–{depth_range[1]:.3f} m · "
                    f"t={info.get('sim_time_s', 'unknown')} s · invalid values masked",
                    output_dir,
                )
            )
        else:
            cards.append(
                _placeholder(
                    f"{level} depth snapshot",
                    errors.get(f"{level}_depth", "no valid depth samples"),
                )
            )
        summaries.append(
            f"<tr><th>{level}</th><td>{html.escape(str(terrain.get('classification', 'metadata unavailable')))}</td>"
            f"<td>{html.escape(str(terrain.get('ridge_height_m', '—')))} m</td>"
            f"<td>{html.escape(str(terrain.get('longitudinal_grade', '—')))}</td>"
            f"<td>{html.escape(str(terrain.get('mesh_step_m', '—')))} m</td></tr>"
        )

    try:
        dynamics_path, series = _plot_dynamics(runs, output_dir)
        dynamics_card = _image_card(
            dynamics_path,
            "Pitch, roll and base elevation",
            f"Traces start at the first odometry sample for {', '.join(level for level, _ in series)}. "
            "Pitch/roll in degrees, bz in metres.",
            output_dir,
        )
    except (OSError, ValueError) as exc:
        dynamics_card = _placeholder("Pitch, roll and base elevation", str(exc))

    old_gallery = runs_dir.parent / "p4" / "index.html"
    old_link = (
        (
            f'<a class="button" href="{html.escape(_href(old_gallery, output_dir), quote=True)}">'
            "Open Phase 3B.1 render gallery</a>"
        )
        if old_gallery.is_file()
        else (
            '<p class="muted">Phase 3B.1 render gallery link unavailable at expected sibling path p4/index.html.</p>'
        )
    )
    generated_at = "offline simulation evidence; no physical-robot data"
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GeoZigZag Phase 3B.2 — Terrain evidence</title><style>
:root{{--ink:#e7f0e9;--muted:#a8b8ac;--bg:#111813;--panel:#1a241d;--line:#304035;--lime:#d0ed82;--blue:#8fd7cc}}
*{{box-sizing:border-box}}body{{margin:0;background:radial-gradient(ellipse at 75% -10%,#2b4530,transparent 42%),var(--bg);color:var(--ink);font:15px/1.5 system-ui,sans-serif}}main{{width:min(1120px,calc(100% - 32px));margin:auto}}header{{padding:38px 0 25px;border-bottom:1px solid var(--line)}}h1{{font-size:clamp(2rem,4vw,3rem);line-height:1.05;margin:.3em 0}}h2{{margin:28px 0 10px}}p{{color:var(--muted)}}.eyebrow{{text-transform:uppercase;letter-spacing:.14em;color:var(--lime);font-weight:750;font-size:.75rem}}.button{{display:inline-block;border:1px solid #536a45;border-radius:8px;padding:8px 12px;color:var(--lime);text-decoration:none}}.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,310px),1fr));gap:13px}}.card{{border:1px solid var(--line);border-radius:10px;background:var(--panel);overflow:hidden;padding-bottom:10px}}.card img{{display:block;width:100%;height:250px;object-fit:contain;background:#090e0b}}.card h3,.card p{{margin:8px 12px}}.card h3{{font-size:1rem}}.card p{{font-size:.82rem}}.missing{{padding:14px;min-height:130px}}.missing h3{{margin:0}}.missing p{{margin:10px 0}}table{{border-collapse:collapse;width:100%;font-size:.88rem;background:var(--panel);border-radius:8px;overflow:hidden}}th,td{{padding:9px 11px;text-align:left;border-bottom:1px solid var(--line)}}th{{color:var(--lime)}}.muted,footer{{color:var(--muted)}}footer{{padding:28px 0 40px;font-size:.83rem}}code{{color:#d8e6d9}}
</style></head><body><main><header><p class="eyebrow">GeoZigZag · Phase 3B.2</p><h1>Terrain drive evidence</h1><p>Offline comparison of T0–T4 synthetic terrain runs. All images and dynamics come from the simulated robot on an empty calibration track.</p>{old_link}</header>
<section><h2>Terrain configuration</h2><table><thead><tr><th>Level</th><th>Classification</th><th>Ridge height</th><th>Longitudinal grade</th><th>Mesh step</th></tr></thead><tbody>{"".join(summaries)}</tbody></table></section>
<section><h2>RGB and registered depth snapshots</h2><p>The shared depth scale spans {f"{depth_range[0]:.3f}–{depth_range[1]:.3f} m (2nd–98th percentiles)" if depth_range else "unavailable; no valid depth samples"}.</p><div class="grid">{"".join(cards)}</div></section>
<section><h2>Robot attitude and elevation</h2><div class="grid">{dynamics_card}</div><p>The plot uses <code>world/poses.csv</code>, filtered from the first <code>kind=odom</code> time in <code>drive/telemetry.jsonl</code>. Base orientation is converted from quaternion to Euler pitch/roll.</p></section>
<footer>Local Phase 3B captures under T0–T4 with RGB8/depth 32FC1 buffers, capture terrain metadata, simulator base poses and odometry timestamps. Generated as {generated_at}.</footer></main></body></html>"""


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_dir", type=Path)
    parser.add_argument("fresh_out_dir", type=Path)
    args = parser.parse_args(argv)
    runs_dir, output_dir = (
        args.runs_dir.expanduser().resolve(),
        args.fresh_out_dir.expanduser().resolve(),
    )
    if not runs_dir.is_dir():
        parser.error(f"runs directory does not exist: {runs_dir}")
    if output_dir.exists():
        parser.error(
            f"refusing existing output path; use a fresh directory: {output_dir}"
        )
    output_dir.mkdir(parents=True)
    page = build_gallery(runs_dir, output_dir)
    (output_dir / "index.html").write_text(page, encoding="utf-8")
    print(f"Wrote terrain evidence gallery: {output_dir / 'index.html'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
