"""Standalone visualization and video encoders for Phase 3A campaigns.

Reads rosbag2 SQLite databases and simulator artifacts strictly read-only and
encodes compact H.264 MP4 videos and publication-grade PNG/SVG summaries.
"""
from __future__ import annotations

import argparse
from collections.abc import Mapping
import json
import math
from pathlib import Path
import sqlite3
import struct
import subprocess as sp
from typing import Any

import cv2
import numpy as np

from ..execution.contacts import analyze_contacts
from .trajectory import (
    _odom_to_field_poses,
    entry_pose,
    field_transform,
    pose_field,
    read_numeric_csv,
    route_errors,
    wrap,
)


def _find_bag_db3_files(bag_dir: str | Path) -> list[Path]:
    p = Path(bag_dir)
    if p.is_file() and p.suffix == ".db3":
        return [p]
    if p.is_dir():
        dbs = sorted(p.glob("*.db3"))
        if dbs:
            return dbs
        nested = sorted(p.glob("bag/*.db3"))
        if nested:
            return nested
    raise FileNotFoundError(f"No rosbag2 .db3 file found in {bag_dir}")


def _parse_cdr_image_to_bgr(blob: bytes, msg_type: str) -> tuple[int, np.ndarray] | None:
    mv = memoryview(blob)
    if len(mv) < 16:
        return None
    le = (mv[1] & 1) == 1
    endian = "<" if le else ">"
    pos = 4  # CDR payload start after 4-byte encapsulation header

    def align(n: int) -> None:
        nonlocal pos
        rem = (pos - 4) % n
        if rem:
            pos += n - rem

    def read_u32() -> int:
        nonlocal pos
        align(4)
        val = struct.unpack_from(endian + "I", mv, pos)[0]
        pos += 4
        return int(val)

    def read_i32() -> int:
        nonlocal pos
        align(4)
        val = struct.unpack_from(endian + "i", mv, pos)[0]
        pos += 4
        return int(val)

    def read_str() -> str:
        nonlocal pos
        length = read_u32()
        raw = bytes(mv[pos : pos + max(0, length - 1)]).decode("utf-8", errors="replace")
        pos += length
        return raw

    sec = read_i32()
    nanosec = read_u32()
    _frame_id = read_str()
    stamp_ns = int(sec) * 1_000_000_000 + int(nanosec)

    if msg_type == "sensor_msgs/msg/CompressedImage":
        _fmt = read_str()
        data_len = read_u32()
        if pos + data_len > len(mv):
            return None
        arr = np.frombuffer(mv[pos : pos + data_len], dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        return (stamp_ns, bgr) if bgr is not None else None

    height = read_u32()
    width = read_u32()
    encoding = read_str().lower()
    if pos >= len(mv):
        return None
    _is_bigendian = mv[pos]
    pos += 1
    step = read_u32()
    data_len = read_u32()
    if height <= 0 or width <= 0 or pos + data_len > len(mv):
        return None
    buf = np.frombuffer(mv[pos : pos + data_len], dtype=np.uint8)
    if encoding in ("rgb8", "bgr8", "8uc3"):
        row_bytes = width * 3
        if step < row_bytes or buf.size < height * step:
            return None
        img = np.ndarray((height, width, 3), dtype=np.uint8, buffer=buf, strides=(step, 3, 1))
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if encoding == "rgb8" else img.copy()
        return stamp_ns, bgr
    if encoding in ("rgba8", "bgra8", "8uc4"):
        row_bytes = width * 4
        if step < row_bytes or buf.size < height * step:
            return None
        img = np.ndarray((height, width, 4), dtype=np.uint8, buffer=buf, strides=(step, 4, 1))
        code = cv2.COLOR_RGBA2BGR if encoding == "rgba8" else cv2.COLOR_BGRA2BGR
        return stamp_ns, cv2.cvtColor(img, code)
    if encoding in ("mono8", "8uc1"):
        if step < width or buf.size < height * step:
            return None
        img = np.ndarray((height, width), dtype=np.uint8, buffer=buf, strides=(step, 1))
        return stamp_ns, cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return None


def _open_ffmpeg_writer(out_mp4: Path, width: int, height: int, fps: float) -> sp.Popen:
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{width}x{height}", "-pix_fmt", "bgr24",
        "-r", f"{fps:.2f}", "-i", "-",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "26",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_mp4),
    ]
    return sp.Popen(cmd, stdin=sp.PIPE, stdout=sp.DEVNULL, stderr=sp.PIPE)


def _close_ffmpeg_writer(proc: sp.Popen) -> None:
    if proc.stdin is not None:
        try:
            proc.stdin.close()
        except Exception:
            pass
    stderr_bytes = proc.stderr.read() if proc.stderr is not None else b""
    rc = proc.wait(timeout=30)
    if rc != 0:
        err_msg = stderr_bytes.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"ffmpeg exited with code {rc}: {err_msg}")


def extract_bag_video(
    bag_dir: str | Path,
    out_mp4: str | Path,
    key_frames_dir: str | Path | None = None,
    fps: float = 10.0,
    *,
    topic: str = "/wildboar_sim/camera/rgb/image_rect_color",
    num_key_frames: int = 6,
) -> dict[str, Any]:
    """Extract RGB frames from a rosbag2 SQLite bag (read-only) into a compact H.264 MP4."""
    if fps <= 0 or not math.isfinite(fps):
        raise ValueError("fps must be finite and positive")
    db_files = _find_bag_db3_files(bag_dir)
    out_path = Path(out_mp4)
    key_dir = Path(key_frames_dir) if key_frames_dir is not None else None
    if key_dir is not None:
        key_dir.mkdir(parents=True, exist_ok=True)

    candidate_topics = (
        topic,
        topic + "/compressed",
        "/wildboar_sim/zed_node/image_raw/compressed",
    )

    # First pass: lightweight count & topic resolution (strictly read-only).
    total_msgs = 0
    resolved_topics: dict[Path, tuple[int, str]] = {}
    for db_file in db_files:
        with sqlite3.connect(db_file.as_uri() + "?mode=ro", uri=True) as con:
            rows = con.execute("SELECT id, name, type FROM topics").fetchall()
            by_name = {name: (tid, mtype) for tid, name, mtype in rows}
            chosen = next((by_name[t] for t in candidate_topics if t in by_name), None)
            if chosen is not None:
                cnt = con.execute("SELECT COUNT(*) FROM messages WHERE topic_id=?", (chosen[0],)).fetchone()[0]
                if cnt > 0:
                    resolved_topics[db_file] = chosen
                    total_msgs += int(cnt)

    if total_msgs == 0:
        raise ValueError(f"No RGB messages found for {topic} in {bag_dir}")

    min_step_ns = int(round(0.80 * 1e9 / fps))
    ff_proc: sp.Popen | None = None
    dims: tuple[int, int] | None = None
    encoded = 0
    last_stamp_ns = -1
    first_stamp_ns: int | None = None
    kept_frames_for_keys: list[tuple[int, int, np.ndarray]] = []
    key_indices = (
        {int(round(i)) for i in np.linspace(0, max(0, total_msgs - 1), min(num_key_frames, total_msgs))}
        if key_dir is not None
        else set()
    )
    msg_idx = 0
    last_overlay: np.ndarray | None = None

    try:
        for db_file in db_files:
            if db_file not in resolved_topics:
                continue
            tid, mtype = resolved_topics[db_file]
            with sqlite3.connect(db_file.as_uri() + "?mode=ro", uri=True) as con:
                cursor = con.execute(
                    "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp, id",
                    (tid,),
                )
                for bag_ts_ns, blob in cursor:
                    parsed = _parse_cdr_image_to_bgr(blob, mtype)
                    curr_idx = msg_idx
                    msg_idx += 1
                    if parsed is None:
                        continue
                    hdr_ns, bgr = parsed
                    stamp_ns = hdr_ns if hdr_ns > 0 else int(bag_ts_ns)
                    if first_stamp_ns is None:
                        first_stamp_ns = stamp_ns
                    h, w = bgr.shape[:2]
                    if w % 2 or h % 2:
                        bgr = bgr[: h - (h % 2), : w - (w % 2)]
                        h, w = bgr.shape[:2]
                    if dims is None:
                        dims = (w, h)
                        ff_proc = _open_ffmpeg_writer(out_path, w, h, float(fps))
                    elif (w, h) != dims:
                        bgr = cv2.resize(bgr, dims, interpolation=cv2.INTER_AREA)

                    rel_s = max(0.0, (stamp_ns - first_stamp_ns) * 1e-9)
                    overlay = bgr.copy()
                    cv2.rectangle(overlay, (6, 6), (225, 34), (15, 23, 42), -1)
                    cv2.putText(
                        overlay,
                        f"survey t={rel_s:5.2f}s",
                        (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.58,
                        (248, 250, 252),
                        1,
                        cv2.LINE_AA,
                    )
                    last_overlay = overlay
                    if curr_idx in key_indices:
                        kept_frames_for_keys.append((curr_idx, stamp_ns, overlay))

                    if last_stamp_ns >= 0 and 0 < (stamp_ns - last_stamp_ns) < min_step_ns:
                        continue
                    assert ff_proc is not None and ff_proc.stdin is not None
                    ff_proc.stdin.write(overlay.tobytes())
                    last_stamp_ns = stamp_ns
                    encoded += 1
    finally:
        if ff_proc is not None:
            _close_ffmpeg_writer(ff_proc)

    if encoded == 0:
        raise ValueError(f"No decodable RGB frames in {bag_dir}")

    saved_keys: list[str] = []
    if key_dir is not None:
        if not kept_frames_for_keys and last_overlay is not None:
            kept_frames_for_keys.append((0, last_stamp_ns, last_overlay))
        for k_idx, (_m_i, ts_ns, img) in enumerate(kept_frames_for_keys):
            kpath = key_dir / f"key_{k_idx:02d}_{max(0, ts_ns) // 1_000_000:07d}ms.png"
            cv2.imwrite(str(kpath), img)
            saved_keys.append(str(kpath))

    return {
        "bag_dir": str(Path(bag_dir)),
        "out_mp4": str(out_path),
        "frames_encoded": encoded,
        "total_messages": total_msgs,
        "fps": float(fps),
        "key_frames": saved_keys,
    }


def render_topdown_video(
    run_dir: str | Path,
    comparison_path: str | Path,
    out_mp4: str | Path,
    a_path: str | Path | None = None,
    fps: float = 10.0,
    max_frames: int = 300,
) -> dict[str, Any]:
    """Animate physical trajectory C & Estimate moving over maize plants, A, B, and boundary with live HUD."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.collections import PatchCollection
    from matplotlib.patches import Circle
    import matplotlib.pyplot as plt

    if fps <= 0 or max_frames < 2:
        raise ValueError("fps must be > 0 and max_frames >= 2")

    run = Path(run_dir)
    out_path = Path(out_mp4)
    gt = json.loads((run / "world/ground_truth.json").read_text(encoding="utf-8"))
    heading_deg = float(gt["field"]["heading_deg"])
    comp = json.loads(Path(comparison_path).read_text(encoding="utf-8"))
    b = np.asarray(comp["poses"], dtype=float)
    if b.ndim != 2 or len(b) < 2:
        raise ValueError("comparison_path has no planned B poses")

    a = np.empty((0, 3), dtype=float)
    if a_path is not None and Path(a_path).is_file():
        a_raw = json.loads(Path(a_path).read_text(encoding="utf-8"))
        if a_raw.get("status") == "PLANNED" and (a_raw.get("mission_candidate") or {}).get("waypoints"):
            a = np.array([[w["x_m"], w["y_m"], w["yaw_rad"]] for w in a_raw["mission_candidate"]["waypoints"]], float)

    events = [json.loads(s) for s in (run / "events.jsonl").read_text(encoding="utf-8").splitlines() if s.strip()]
    starts = [e for e in events if e.get("event") == "mission_start"]
    ends = [e for e in events if e.get("event") in ("mission_complete", "mission_failed", "stop_unverified")]
    if not starts or not ends:
        raise ValueError("events.jsonl missing mission_start or terminal event")
    t0, t1 = int(starts[0]["sim_stamp_ns"]), int(ends[-1]["sim_stamp_ns"])
    terminal_status = str(ends[-1]["event"])

    mission_path = run / "mission.json"
    wp_total = len(json.loads(mission_path.read_text(encoding="utf-8")).get("waypoints", [])) if mission_path.is_file() else len(b)
    wp_starts = sorted(
        [(int(e["sim_stamp_ns"]), int(e["waypoint_sequence"]), str(e.get("phase", "")), str(e.get("action", "")))
         for e in events if e.get("event") == "waypoint_started"],
        key=lambda x: x[0],
    )

    pose_rows, _ = read_numeric_csv(run / "world/poses.csv", ("stamp_ns", "bx", "by", "bqx", "bqy", "bqz", "bqw"))
    pose_rows.sort(key=lambda r: int(r["stamp_ns_int"]))
    stamps = np.array([int(r["stamp_ns_int"]) for r in pose_rows], dtype=np.int64)
    enu = np.array([
        [r["bx"], r["by"], math.atan2(2.0 * (r["bqw"] * r["bqz"] + r["bqx"] * r["bqy"]),
                                      1.0 - 2.0 * (r["bqy"] ** 2 + r["bqz"] ** 2))]
        for r in pose_rows
    ], float)
    sel = (stamps >= t0) & (stamps <= t1)
    times = stamps[sel]
    truth = pose_field(enu[sel, 0], enu[sel, 1], enu[sel, 2], heading_deg)
    if len(truth) < 2:
        raise ValueError("fewer than two ground-truth samples during mission")

    est_rows, _ = read_numeric_csv(run / "estimate.csv", ("stamp_ns", "x", "y", "yaw"))
    est_rows.sort(key=lambda r: int(r["stamp_ns_int"]))
    est_t_all = np.array([int(r["stamp_ns_int"]) for r in est_rows], dtype=np.int64)
    est_abs_all = _odom_to_field_poses(np.array([[r["x"], r["y"], r["yaw"]] for r in est_rows], float), entry_pose(comp))
    esel = (est_t_all >= t0) & (est_t_all <= t1)
    est_t = est_t_all[esel]
    estimate = est_abs_all[esel]

    errs = route_errors(truth, b)
    plants_list = gt["plants"]
    plants = np.array([p["field_xy_m"] for p in plants_list], float)
    radii = np.array([p["stem_collision"]["radius_m"] for p in plants_list], float)
    scales = np.array([float(p.get("scale", 0.25)) for p in plants_list], float)
    clearances = np.min(np.linalg.norm(truth[:, None, :2] - plants[None, :, :], axis=2) - radii[None, :], axis=1) - 0.30

    contact_rep = analyze_contacts(
        run / "world/contacts.csv",
        plant_ids={p["plant_id"] for p in plants_list},
        allow_truncated_tail=True,
    )
    ep_stamps: list[int] = []
    ep_xy_field = np.empty((0, 2), dtype=float)
    if contact_rep["plant_episodes"]:
        ep_stamps = [int(ep["first_stamp_ns"]) for ep in contact_rep["plant_episodes"]]
        ep_xy_field = field_transform(
            np.array([ep["sample_mean_position_m"][:2] for ep in contact_rep["plant_episodes"]], float),
            heading_deg,
        )

    # Pre-render static Matplotlib map background (960x540 even dimensions).
    fig = plt.figure(figsize=(9.6, 5.4), dpi=100)
    ax = fig.add_axes([0.07, 0.11, 0.61, 0.81])
    bounds = [[float(c["field_m"][0]), float(c["field_m"][1])] for c in gt["field"]["corners"]]
    bpoly = np.vstack([np.asarray(bounds, float), np.asarray(bounds[0], float)])
    ax.plot(bpoly[:, 0], bpoly[:, 1], "-", color="#334155", lw=1.3, label="Boundary")

    if len(plants):
        canopy_p = [Circle((float(px), float(py)), float(0.85 * sc)) for (px, py), sc in zip(plants, scales)]
        stem_p = [Circle((float(px), float(py)), float(max(sr, 0.032))) for (px, py), sr in zip(plants, radii)]
        ax.add_collection(PatchCollection(canopy_p, facecolor="#22c55e", edgecolor="none", alpha=0.15))
        ax.add_collection(PatchCollection(stem_p, facecolor="#166534", edgecolor="#14532d", linewidths=0.4, alpha=0.88))

    if len(a) >= 2:
        ax.plot(a[:, 0], a[:, 1], "--", color="#6b7280", lw=1.2, label="A ref")
    ax.plot(b[:, 0], b[:, 1], ":", color="#2563eb", lw=1.7, label="B plan")
    ax.set_aspect("equal", adjustable="datalim")
    pad = 0.55
    all_pts = np.vstack([bpoly, b[:, :2], truth[:, :2]])
    ax.set_xlim(float(np.min(all_pts[:, 0])) - pad, float(np.max(all_pts[:, 0])) + pad)
    ax.set_ylim(float(np.min(all_pts[:, 1])) - pad, float(np.max(all_pts[:, 1])) + pad)
    ax.set_xlabel("Field x (m)", fontsize=9)
    ax.set_ylabel("Field y (m)", fontsize=9)
    ax.set_title(f"Phase 3A Execution Top-Down ({run.name})", fontsize=10.5, fontweight="bold")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=7.5, loc="upper right", framealpha=0.9)

    fig.canvas.draw()
    w_px, h_px = fig.canvas.get_width_height()
    bg_rgba = np.frombuffer(fig.canvas.buffer_rgba(), dtype=np.uint8).reshape((h_px, w_px, 4))
    bg_bgr = cv2.cvtColor(bg_rgba, cv2.COLOR_RGBA2BGR)

    def to_px(xy: np.ndarray) -> np.ndarray:
        disp = ax.transData.transform(np.asarray(xy, dtype=float))
        px = np.empty_like(disp, dtype=np.int32)
        px[:, 0] = np.round(disp[:, 0]).astype(np.int32)
        px[:, 1] = np.round(h_px - disp[:, 1]).astype(np.int32)
        return px

    truth_px = to_px(truth[:, :2])
    est_px = to_px(estimate[:, :2]) if len(estimate) else np.empty((0, 2), dtype=np.int32)
    ep_px = to_px(ep_xy_field) if len(ep_xy_field) else np.empty((0, 2), dtype=np.int32)
    plt.close(fig)

    n_frames = min(int(max_frames), len(times))
    frame_indices = np.unique(np.round(np.linspace(0, len(times) - 1, n_frames)).astype(int))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(out_path.with_suffix(".timestamps_ns"), times[frame_indices], fmt="%d")
    total_dur_s = max(1e-6, (t1 - t0) * 1e-9)
    hull_angles = np.linspace(0.0, math.tau, 24, endpoint=False)
    unit_circle = np.column_stack((0.30 * np.cos(hull_angles), 0.30 * np.sin(hull_angles)))

    ff_proc = _open_ffmpeg_writer(out_path, w_px, h_px, float(fps))
    try:
        for idx in frame_indices:
            t_cur = int(times[idx])
            frame = bg_bgr.copy()

            if len(est_t):
                e_idx = int(np.searchsorted(est_t, t_cur, side="right"))
                if e_idx >= 2:
                    cv2.polylines(frame, [est_px[:e_idx].reshape(-1, 1, 2)], False, (11, 158, 245), 2, cv2.LINE_AA)

            if idx >= 1:
                cv2.polylines(frame, [truth_px[: idx + 1].reshape(-1, 1, 2)], False, (38, 38, 220), 2, cv2.LINE_AA)

            cur_pose = truth[idx]
            hull_world = cur_pose[:2][None, :] + unit_circle
            hull_poly_px = to_px(hull_world).reshape(-1, 1, 2)
            overlay = frame.copy()
            cv2.fillPoly(overlay, [hull_poly_px], (38, 38, 220))
            cv2.addWeighted(overlay, 0.25, frame, 0.75, 0, frame)
            cv2.polylines(frame, [hull_poly_px], True, (28, 28, 185), 2, cv2.LINE_AA)
            nose_world = cur_pose[:2] + 0.42 * np.array([math.cos(cur_pose[2]), math.sin(cur_pose[2])])
            c_pt = tuple(int(v) for v in truth_px[idx])
            n_pt = tuple(int(v) for v in to_px(nose_world[None, :])[0])
            cv2.arrowedLine(frame, c_pt, n_pt, (20, 20, 140), 2, cv2.LINE_AA, tipLength=0.35)

            active_contacts = 0
            for ep_t, pt_px in zip(ep_stamps, ep_px):
                if ep_t <= t_cur:
                    active_contacts += 1
                    cx, cy = int(pt_px[0]), int(pt_px[1])
                    cv2.line(frame, (cx - 6, cy - 6), (cx + 6, cy + 6), (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.line(frame, (cx - 6, cy + 6), (cx + 6, cy - 6), (0, 0, 0), 3, cv2.LINE_AA)

            # Right-side telemetry HUD card
            x0_hud, y0_hud = int(w_px * 0.70), 32
            x1_hud, y1_hud = w_px - 14, h_px - 32
            cv2.rectangle(frame, (x0_hud, y0_hud), (x1_hud, y1_hud), (248, 250, 252), -1)
            cv2.rectangle(frame, (x0_hud, y0_hud), (x1_hud, y1_hud), (203, 213, 225), 1)

            wp_seq, wp_phase, wp_act = 0, "row", "drive"
            for st_ns, seq_n, ph_s, act_s in wp_starts:
                if st_ns <= t_cur:
                    wp_seq, wp_phase, wp_act = seq_n, ph_s, act_s
                else:
                    break

            elapsed_s = max(0.0, (t_cur - t0) * 1e-9)
            lat_mm = float(errs["lateral_m"][idx]) * 1000.0
            clr_m = float(clearances[idx])
            is_last = idx == frame_indices[-1]
            disp_status = terminal_status if is_last else "EXECUTING"
            st_color = (22, 128, 61) if disp_status in ("EXECUTING", "mission_complete") else (30, 38, 210)

            hud_lines = [
                ("LIVE TELEMETRY", (15, 23, 42), 0.56, 2),
                (f"Status: {disp_status}", st_color, 0.46, 1),
                (f"Time: {elapsed_s:5.1f} / {total_dur_s:5.1f} s", (30, 41, 59), 0.46, 1),
                (f"WP: {wp_seq} / {wp_total} ({wp_phase}/{wp_act})", (30, 41, 59), 0.44, 1),
                (f"Lat err (C-B): {lat_mm:+5.1f} mm", (22, 128, 61) if abs(lat_mm) <= 30.0 else (30, 38, 220), 0.46, 1),
                (f"Clearance: {clr_m:+5.3f} m", (22, 128, 61) if clr_m > 0.0 else (30, 38, 220), 0.46, 1),
                (f"Plant contacts: {active_contacts}", (22, 128, 61) if active_contacts == 0 else (30, 38, 220), 0.46, 2 if active_contacts else 1),
                (f"Pose x={cur_pose[0]:+5.2f} y={cur_pose[1]:+5.2f}m", (71, 85, 105), 0.42, 1),
                (f"Yaw={math.degrees(cur_pose[2]):+6.1f} deg", (71, 85, 105), 0.42, 1),
            ]
            yy = y0_hud + 28
            for txt, col, scale, thick in hud_lines:
                cv2.putText(frame, txt, (x0_hud + 12, yy), cv2.FONT_HERSHEY_SIMPLEX, scale, col, thick, cv2.LINE_AA)
                yy += 38

            # Progress bar inside HUD
            bar_x0, bar_x1 = x0_hud + 12, x1_hud - 12
            bar_y0, bar_y1 = y1_hud - 34, y1_hud - 18
            cv2.rectangle(frame, (bar_x0, bar_y0), (bar_x1, bar_y1), (226, 232, 240), -1)
            prog = min(1.0, max(0.0, elapsed_s / total_dur_s))
            cv2.rectangle(frame, (bar_x0, bar_y0), (bar_x0 + int(round((bar_x1 - bar_x0) * prog)), bar_y1), (235, 99, 37), -1)

            assert ff_proc.stdin is not None
            ff_proc.stdin.write(frame.tobytes())
    finally:
        _close_ffmpeg_writer(ff_proc)

    return {
        "run_dir": str(run),
        "out_mp4": str(out_path),
        "frames_encoded": int(len(frame_indices)),
        "fps": float(fps),
    }


def _probe_video_duration_s(mp4_path: Path) -> float:
    cap = cv2.VideoCapture(str(mp4_path))
    try:
        fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
        frames = float(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0.0)
    finally:
        cap.release()
    if fps > 0.0 and frames > 0.0 and math.isfinite(fps) and math.isfinite(frames):
        return max(0.1, frames / fps)
    probe = sp.run(
        [
            "ffprobe", "-v", "error", "-show_entries", "format=duration",
            "-of", "default=noprint_wrappers=1:nokey=1", str(mp4_path),
        ],
        capture_output=True,
        text=True,
        timeout=15,
    )
    if probe.returncode == 0 and probe.stdout.strip():
        try:
            val = float(probe.stdout.strip())
            if math.isfinite(val) and val > 0.0:
                return val
        except ValueError:
            pass
    return 30.0


def nearest_frames(source, target):
    """Match camera frames to the physics clock, irrespective of encoding FPS."""
    source, target = np.asarray(source), np.asarray(target)
    if (not source.size or not target.size or np.any(np.diff(source) <= 0)
            or np.any(np.diff(target) <= 0)):
        raise ValueError("Missing or regressing frame stamps")
    right = np.minimum(np.searchsorted(source, target), len(source)-1)
    left = np.maximum(0, right-1)
    return np.where(abs(target-source[left]) <= abs(target-source[right]), left, right)


def align_camera(pov, overhead, output, height=540):
    source = np.atleast_1d(np.loadtxt(pov.with_suffix(".timestamps_ns"), dtype=np.int64))
    target = np.atleast_1d(np.loadtxt(overhead.with_suffix(".timestamps_ns"), dtype=np.int64))
    indices = nearest_frames(source, target)
    captures = [cv2.VideoCapture(str(p)) for p in (pov, overhead)]
    camera, top = captures
    proc = None
    try:
        for reader, stamps in zip(captures, (source, target)):
            if int(reader.get(cv2.CAP_PROP_FRAME_COUNT)) != len(stamps):
                raise ValueError("Decoded video count differs from timestamp index")
        widths = [2*round(height*c.get(cv2.CAP_PROP_FRAME_WIDTH)/c.get(cv2.CAP_PROP_FRAME_HEIGHT)/2)
                  for c in captures]
        proc = _open_ffmpeg_writer(output, sum(widths), height, top.get(cv2.CAP_PROP_FPS))
        current = -1
        for index in indices:
            while current < index:
                if not camera.grab():
                    raise ValueError("Incomplete camera stream")
                current += 1
            ok, left = camera.retrieve()
            success, right = top.read()
            if not ok or not success:
                raise ValueError("Unable to decode matched frames")
            pair = np.hstack([cv2.resize(im, (width, height), interpolation=cv2.INTER_AREA)
                              for im,width in zip((left,right), widths)])
            proc.stdin.write(pair.tobytes())
    finally:
        for cap in captures:
            cap.release()
        if proc:
            _close_ffmpeg_writer(proc)
    error = np.abs(source[indices]-target)*1e-6
    report = dict(frames=len(target), max_delta_ms=float(error.max()),
                  p95_delta_ms=float(np.percentile(error,95)), method="nearest simulation stamp")
    output.with_suffix(".alignment.json").write_text(json.dumps(report,indent=2))
    return report


def combine_side_by_side(
    pov_mp4: str | Path,
    topdown_mp4: str | Path,
    out_mp4: str | Path,
    *,
    target_height: int = 540,
    fps: float = 10.0,
) -> dict[str, Any]:
    """Combine POV and top-down MP4s side-by-side using ffmpeg hstack."""
    pov_path, top_path, out_path = Path(pov_mp4), Path(topdown_mp4), Path(out_mp4)
    if not pov_path.is_file():
        raise FileNotFoundError(f"POV MP4 not found: {pov_path}")
    if not top_path.is_file():
        raise FileNotFoundError(f"Top-down MP4 not found: {top_path}")
    h = int(target_height) - (int(target_height) % 2)
    if pov_path.name == "pov.mp4" and all(
            p.with_suffix(".timestamps_ns").is_file() for p in (pov_path, top_path)):
        report = align_camera(pov_path, top_path, out_path, h)
        return dict(report, pov_mp4=str(pov_path), topdown_mp4=str(top_path),
                    out_mp4=str(out_path), duration_s=_probe_video_duration_s(out_path))
    dur_pov = _probe_video_duration_s(pov_path)
    dur_top = _probe_video_duration_s(top_path)
    max_dur = max(dur_pov, dur_top)
    pad_pov = max(0.0, max_dur - dur_pov + 0.25)
    pad_top = max(0.0, max_dur - dur_top + 0.25)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    filter_graph = (
        f"[0:v]fps={fps:.2f},scale=-2:{h},setsar=1,tpad=stop_mode=clone:stop_duration={pad_pov:.2f}[left];"
        f"[1:v]fps={fps:.2f},scale=-2:{h},setsar=1,tpad=stop_mode=clone:stop_duration={pad_top:.2f}[right];"
        "[left][right]hstack=inputs=2:shortest=1,pad=ceil(iw/2)*2:ceil(ih/2)*2[v]"
    )
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-i", str(pov_path),
        "-i", str(top_path),
        "-filter_complex", filter_graph,
        "-map", "[v]", "-an",
        "-t", f"{max_dur:.3f}",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "26",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_path),
    ]
    res = sp.run(cmd, capture_output=True, text=True, timeout=120)
    if res.returncode != 0:
        raise RuntimeError(f"ffmpeg hstack failed ({res.returncode}): {res.stderr.strip()}")
    return {
        "pov_mp4": str(pov_path),
        "topdown_mp4": str(top_path),
        "out_mp4": str(out_path),
        "duration_s": round(max_dur, 3),
    }


def render_campaign_summary(summary_json: str | Path | Mapping[str, Any] | list[dict[str, Any]], out_dir: str | Path) -> dict[str, Any]:
    """Render publication-style multi-panel PNG + SVG campaign summary."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if isinstance(summary_json, (str, Path)):
        payload = json.loads(Path(summary_json).read_text(encoding="utf-8"))
    else:
        payload = summary_json
    scenarios = list(payload["scenarios"] if isinstance(payload, Mapping) else payload)
    if not scenarios:
        raise ValueError("summary_json contains zero scenarios")

    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    png_path = out_path / "campaign_summary.png"
    svg_path = out_path / "campaign_summary.svg"

    n = len(scenarios)
    labels = [f"{s.get('scenario_id', f'S{i+1}')}\n{str(s.get('label', ''))[:12]}" for i, s in enumerate(scenarios)]
    x = np.arange(n)

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2))
    ax_funnel, ax_recon, ax_rmse, ax_safety = axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]

    # (a) Stage Pass Funnel
    def _stage_count(pred) -> int:
        return sum(1 for s in scenarios if pred(s))

    funnel_stages = [
        ("1. Perimeter GNSS", _stage_count(lambda s: (s.get("stages") or {}).get("perimeter") == "PASS")),
        ("2. RGB-D Survey", _stage_count(lambda s: (s.get("stages") or {}).get("survey_capture") == "PASS")),
        ("3. 4-Corner Boundary", _stage_count(lambda s: (s.get("stages") or {}).get("corners") == "PASS")),
        ("4. Row Geometry", _stage_count(lambda s: (s.get("stages") or {}).get("reconstruction") == "GEOMETRY_READY")),
        ("5. Planner B", _stage_count(lambda s: (s.get("stages") or {}).get("planner_b") == "PLANNED")),
        ("6. Swept Safety Gate", _stage_count(lambda s: (s.get("stages") or {}).get("compare_gate") == "PASS")),
        ("7. Mission Complete", _stage_count(
            lambda s: (s.get("stages") or {}).get("execution") == "PASS"
            or bool((s.get("trajectory_metrics") or {}).get("completed"))
        )),
        ("8. Zero stem contacts", _stage_count(
            lambda s: (
                ((s.get("stages") or {}).get("execution") == "PASS" or bool((s.get("trajectory_metrics") or {}).get("completed")))
                and ((s.get("trajectory_metrics") or {}).get("contacts") or {}).get("distinct_plants_affected") == 0
            )
        )),
    ]
    f_names = [k for k, _ in funnel_stages][::-1]
    f_vals = [v for _, v in funnel_stages][::-1]
    f_colors = ["#1d4ed8", "#2563eb", "#3b82f6", "#0284c7", "#0d9488", "#059669", "#16a34a", "#15803d"][::-1]
    bars = ax_funnel.barh(np.arange(len(f_names)), f_vals, color=f_colors, height=0.64, alpha=0.9)
    ax_funnel.set_yticks(np.arange(len(f_names)), f_names, fontsize=8.5)
    ax_funnel.set_xlim(0, max(n * 1.29, 1.5))
    ax_funnel.set_xlabel(f"Scenarios passing (out of N={n})")
    ax_funnel.set_title("(a) Staged simulation outcomes", fontweight="bold", fontsize=10)
    ax_funnel.grid(axis="x", alpha=0.25)
    for bar, val in zip(bars, f_vals):
        ax_funnel.text(val + 0.04 * max(n, 1), bar.get_y() + bar.get_height() / 2,
                       f"{val}/{n} ({100.0 * val / n:.0f}%)", va="center", fontsize=8, fontweight="bold")

    # (b) Reconstruction Angle & Spacing Error
    dir_errs = []
    spc_errs_cm = []
    recon_notes = []
    for s in scenarios:
        cs = s.get("comparison_summary") or {}
        d_err = cs.get("direction_error_deg")
        sp_err = cs.get("spacing_error_m")
        dir_errs.append(abs(float(d_err)) if d_err is not None else np.nan)
        spc_errs_cm.append(abs(float(sp_err)) * 100.0 if sp_err is not None else np.nan)
        st_rec = (s.get("stages") or {}).get("reconstruction", "")
        w_err = cs.get("wall_count_error")
        if st_rec != "GEOMETRY_READY":
            recon_notes.append("ABST")
        elif w_err not in (None, 0):
            recon_notes.append(f"dW={w_err:+d}")
        else:
            recon_notes.append("")

    bw = 0.36
    dir_plot = [0.0 if math.isnan(v) else v for v in dir_errs]
    spc_plot = [0.0 if math.isnan(v) else v for v in spc_errs_cm]
    b1 = ax_recon.bar(x - bw / 2, dir_plot, width=bw, color="#2563eb", alpha=0.88, label="|Direction err| (deg)")
    ax_recon.set_ylabel("|Direction error| (deg)", color="#1d4ed8")
    ax_recon.tick_params(axis="y", labelcolor="#1d4ed8")
    ax_recon.set_xticks(x, labels, fontsize=7.5)
    ax_recon.grid(axis="y", alpha=0.25)

    ax_recon_r = ax_recon.twinx()
    b2 = ax_recon_r.bar(x + bw / 2, spc_plot, width=bw, color="#0d9488", alpha=0.85, label="|Spacing err| (cm)")
    ax_recon_r.set_ylabel("|Spacing error| (cm)", color="#0f766e")
    ax_recon_r.tick_params(axis="y", labelcolor="#0f766e")
    ax_recon.margins(y=0.28)
    ax_recon_r.margins(y=0.28)
    for idx_i, note in enumerate(recon_notes):
        if note:
            ax_recon.text(x[idx_i], max(dir_plot[idx_i], 0.02), note, ha="center", va="bottom",
                          fontsize=7, color="#b91c1c", fontweight="bold")
    ax_recon.set_title("(b) Blind RGB-D Row Reconstruction Accuracy", fontweight="bold", fontsize=10)
    ax_recon.legend([b1, b2], ["|Direction err| (deg)", "|Spacing err| (cm)"], fontsize=8, loc="upper right")

    # (c) A-B / B-C / Estimate-C RMSE (mm)
    ab_mm, bc_mm, ec_mm, exec_tags = [], [], [], []
    for s in scenarios:
        cs = s.get("comparison_summary") or {}
        tm = s.get("trajectory_metrics") or {}
        lanes = cs.get("lanes") or []
        if isinstance(tm.get("a_vs_b"), dict) and tm["a_vs_b"].get("lateral_rmse_m") is not None and lanes:
            ab_val = float(np.mean([ln["rmse_m"] for ln in lanes])) * 1000.0
        elif lanes:
            ab_val = float(np.mean([ln["rmse_m"] for ln in lanes])) * 1000.0
        elif isinstance(tm.get("a_vs_b"), dict) and tm["a_vs_b"].get("lateral_rmse_m") is not None:
            ab_val = float(tm["a_vs_b"]["lateral_rmse_m"]) * 1000.0
        else:
            ab_val = np.nan
        bc_dict = tm.get("b_vs_c") or tm.get("ground_truth") or {}
        ec_dict = tm.get("estimate_vs_c") or {}
        bc_val = float(bc_dict["lateral_rmse_m"]) * 1000.0 if bc_dict.get("lateral_rmse_m") is not None else np.nan
        ec_val = float(ec_dict["xy_rmse_m"]) * 1000.0 if ec_dict.get("xy_rmse_m") is not None else np.nan
        ab_mm.append(ab_val)
        bc_mm.append(bc_val)
        ec_mm.append(ec_val)
        exec_tags.append("" if not math.isnan(bc_val) else "No run")

    w3 = 0.26
    ax_rmse.bar(x - w3, [0.0 if math.isnan(v) else v for v in ab_mm], width=w3, color="#64748b", label="A–B mean aisle RMSE")
    ax_rmse.bar(x, [0.0 if math.isnan(v) else v for v in bc_mm], width=w3, color="#dc2626", label="B vs C tracking RMSE")
    ax_rmse.bar(x + w3, [0.0 if math.isnan(v) else v for v in ec_mm], width=w3, color="#f59e0b", label="Estimate vs C XY RMSE")
    ax_rmse.margins(y=0.25)
    for idx_i, tag in enumerate(exec_tags):
        if tag:
            base_h = 0.0 if math.isnan(ab_mm[idx_i]) else ab_mm[idx_i]
            ax_rmse.text(x[idx_i] + 0.08, base_h + 1.0, tag, rotation=25, ha="left", va="bottom",
                         fontsize=6.8, color="#6b7280")
    ax_rmse.set_xticks(x, labels, fontsize=7.5)
    ax_rmse.set_ylabel("RMSE (mm)")
    ax_rmse.set_title("(c) Planning, Tracking & Localization RMSE", fontweight="bold", fontsize=10)
    ax_rmse.grid(axis="y", alpha=0.25)
    ax_rmse.legend(fontsize=7.8, loc="upper right")

    # (d) Swept Clearance & Crop Contacts
    b_clr, c_clr, c_plants = [], [], []
    for s in scenarios:
        cs = s.get("comparison_summary") or {}
        tm = s.get("trajectory_metrics") or {}
        sw_b = (cs.get("sweep") or {}).get("minimum_clearance_m")
        sw_c = (tm.get("sweep_c") or {}).get("minimum_clearance_m")
        if sw_c is None:
            sw_c = (tm.get("plant_clearance") or {}).get("minimum_after_robot_envelope_m")
        b_clr.append(float(sw_b) if sw_b is not None else np.nan)
        c_clr.append(float(sw_c) if sw_c is not None else np.nan)
        cnt_dict = tm.get("contacts") or {}
        if cnt_dict:
            c_plants.append(int(cnt_dict.get("distinct_plants_affected", 0)))
        elif tm.get("contact_records") is not None:
            c_plants.append(int(tm["contact_records"]))
        else:
            c_plants.append(None)

    ax_safety.bar(x - bw / 2, [0.0 if math.isnan(v) else v for v in b_clr], width=bw, color="#3b82f6", alpha=0.88,
                  label="Planned B swept clearance (0.30m hull)")
    ax_safety.bar(x + bw / 2, [0.0 if math.isnan(v) else v for v in c_clr], width=bw, color="#16a34a", alpha=0.88,
                  label="Executed C swept clearance (0.30m hull)")
    ax_safety.axhline(0.063, color="#1d4ed8", ls="--", lw=1.0, label="0.063 m pre-execution gate")
    ax_safety.axhline(0.0, color="#991b1b", ls="-", lw=1.0, label="0.000 m hull contact limit")
    ax_safety.margins(y=0.32)
    for idx_i, p_cnt in enumerate(c_plants):
        if p_cnt is not None:
            top_y = max(0.0, 0.0 if math.isnan(b_clr[idx_i]) else b_clr[idx_i], 0.0 if math.isnan(c_clr[idx_i]) else c_clr[idx_i])
            badge_col = "#15803d" if p_cnt == 0 else "#dc2626"
            ax_safety.text(x[idx_i], top_y + 0.008, f"{p_cnt} hit", ha="center", va="bottom",
                           fontsize=7.5, color=badge_col, fontweight="bold")
    ax_safety.set_xticks(x, labels, fontsize=7.5)
    ax_safety.set_ylabel("Minimum conservative clearance (m)")
    ax_safety.set_title("(d) Swept Hull Clearances & Simulated Crop Contacts", fontweight="bold", fontsize=10)
    ax_safety.grid(axis="y", alpha=0.25)
    ax_safety.legend(fontsize=7.5, loc="upper right")

    fig.suptitle(f"GeoZigZag Phase 3A Multi-Scenario Campaign Summary (N={n} scenarios)", fontsize=12.5, fontweight="bold")
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.96])
    fig.savefig(png_path, dpi=160)
    fig.savefig(svg_path)
    plt.close(fig)
    return {"png": str(png_path), "svg": str(svg_path), "scenario_count": n}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_bag = sub.add_parser("bag-video", help="Extract H.264 MP4 from survey rosbag2 SQLite")
    p_bag.add_argument("bag_dir", type=Path)
    p_bag.add_argument("out_mp4", type=Path)
    p_bag.add_argument("--key-frames-dir", type=Path)
    p_bag.add_argument("--fps", type=float, default=10.0)
    p_bag.add_argument("--topic", default="/wildboar_sim/camera/rgb/image_rect_color")

    p_top = sub.add_parser("topdown-video", help="Render animated top-down execution MP4")
    p_top.add_argument("run_dir", type=Path)
    p_top.add_argument("comparison_path", type=Path)
    p_top.add_argument("out_mp4", type=Path)
    p_top.add_argument("--a-path", type=Path)
    p_top.add_argument("--fps", type=float, default=10.0)
    p_top.add_argument("--max-frames", type=int, default=300)

    p_sbs = sub.add_parser("side-by-side", help="Combine POV and top-down MP4s side-by-side")
    p_sbs.add_argument("pov_mp4", type=Path)
    p_sbs.add_argument("topdown_mp4", type=Path)
    p_sbs.add_argument("out_mp4", type=Path)

    p_sum = sub.add_parser("campaign-summary", help="Render multi-scenario summary PNG+SVG")
    p_sum.add_argument("summary_json", type=Path)
    p_sum.add_argument("out_dir", type=Path)

    args = parser.parse_args(argv)
    if args.command == "bag-video":
        res = extract_bag_video(args.bag_dir, args.out_mp4, key_frames_dir=args.key_frames_dir, fps=args.fps, topic=args.topic)
    elif args.command == "topdown-video":
        res = render_topdown_video(args.run_dir, args.comparison_path, args.out_mp4, a_path=args.a_path, fps=args.fps, max_frames=args.max_frames)
    elif args.command == "side-by-side":
        res = combine_side_by_side(args.pov_mp4, args.topdown_mp4, args.out_mp4)
    else:
        res = render_campaign_summary(args.summary_json, args.out_dir)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
