#!/usr/bin/env python3
"""Real-time 1.0x archived rosbag validation for GeoZigZag Live Guided Acquisition."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import resource
import sys
import time
from typing import Any

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from geozigzag.live_acquisition import LiveAcquisitionManager  # noqa: E402
from geozigzag.phase2_recordings import DEFAULT_PHASE2_BAG_ROOT, discover_recordings  # noqa: E402

DEFAULT_CASES: list[tuple[str, str]] = [
    ("geozigzag_straight_20261210_125000", "tf"),
    ("geozigzag_straight_20261210_125000", "zed_odom"),
    ("geozigzag_straight_20261210_125000", "wheel_imu"),
    ("geozigzag_roundtrip_20261210_125159", "tf"),
    ("geozigzag_roundtrip_20261210_125159", "zed_odom"),
    ("geozigzag_roundtrip_20261210_125243", "tf"),
    ("geozigzag_static_20261210_124935", "tf"),
]


def _extract_timeline(trace_path: Path) -> list[dict[str, Any]]:
    timeline: list[dict[str, Any]] = []
    if not trace_path.is_file():
        return timeline
    for line in trace_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        timeline.append(
            {
                "t_s": float(rec.get("session_elapsed_s") or 0.0),
                "processed_frames": int(rec.get("processed_frames") or 0),
                "geometry_status": rec.get("geometry_status"),
                "phase29_status": rec.get("guidance_status"),
                "priority_step": rec.get("priority_step"),
                "viewpoint_first_active": bool(rec.get("viewpoint_first_active")),
                "recheck_after_orientation_change": bool(rec.get("recheck_after_orientation_change")),
                "walls_displayed": int(rec.get("walls_displayed") or 0),
                "walls_model": rec.get("walls_model"),
                "common_span_m": rec.get("observed_span_m") if rec.get("observed_span_m") is not None else rec.get("common_span_m"),
                "e2e_p95_ms": rec.get("e2e_p95_ms"),
                "rss_mb": rec.get("rss_mb"),
                "mission_approved": rec.get("mission_approved"),
                "auto_stop": rec.get("auto_stop"),
                "commands_robot": rec.get("commands_robot"),
            }
        )
    return timeline


def run_case(
    mgr: LiveAcquisitionManager,
    recording_id: str,
    pose_source: str,
    playback_rate: float,
    update_interval_s: float,
    timeout_s: float,
) -> dict[str, Any]:
    t0 = time.monotonic()
    cpu0 = time.process_time()
    rss_before_mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
    sess = mgr.start_session(
        {
            "mode": "rosbag_replay",
            "recording_id": recording_id,
            "pose_source": pose_source,
            "playback_rate": playback_rate,
            "update_interval_s": update_interval_s,
            "metadata": {"field_name": f"validation_{recording_id}", "operator": "offline_benchmark"},
        }
    )
    sid = sess["session_id"]
    try:
        while True:
            cur = mgr.get_session(sid)
            if cur["status"] in ("COMPLETED", "STOPPED", "ERROR") or (time.monotonic() - t0) > timeout_s:
                if cur["status"] not in ("COMPLETED", "STOPPED", "ERROR"):
                    cur = mgr.control_session(sid, "stop")
                break
            time.sleep(0.25)
    finally:
        if mgr.get_session(sid)["status"] in ("RUNNING", "PAUSED"):
            mgr.control_session(sid, "stop")

    wall_s = time.monotonic() - t0
    cpu_s = time.process_time() - cpu0
    rss_after_mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
    final_data = mgr.get_session(sid)
    snap = final_data["snapshot"]
    diag = snap["diagnostics"]
    proc = diag["processing"]
    sync = diag["sync"]
    loc = diag["localization"]
    geo = snap.get("geographic_preview") or {}
    g29 = snap.get("guidance") or {}
    op = snap.get("operator_recommendation") or {}
    gm = snap.get("geometry_model") or {}

    trace_path = mgr.sessions_root / sid / "telemetry_trace.jsonl"
    timeline = _extract_timeline(trace_path)
    transitions: list[dict[str, Any]] = []
    prev_pair = None
    for item in timeline:
        pair = (item["phase29_status"], item["priority_step"], item["geometry_status"])
        if pair != prev_pair:
            transitions.append(item)
            prev_pair = pair

    safety_ok = all(
        (t["mission_approved"] is False and t["auto_stop"] is False and t["commands_robot"] is False)
        for t in timeline
    )

    return {
        "recording_id": recording_id,
        "pose_source_requested": pose_source,
        "pose_source_active": snap.get("pose_source"),
        "session_id": sid,
        "session_status": final_data["status"],
        "source_error": final_data.get("source_error"),
        "playback_rate": playback_rate,
        "wall_elapsed_s": round(wall_s, 3),
        "process_cpu_s": round(cpu_s, 3),
        "avg_cpu_pct": round(100.0 * cpu_s / max(wall_s, 1e-6), 1),
        "proc_ru_maxrss_before_mb": round(rss_before_mb, 2),
        "proc_ru_maxrss_after_mb": round(rss_after_mb, 2),
        "paired_frames": sync["paired_frames"],
        "processed_frames": sync["processed_frames"],
        "unpaired_rgb": sync["unpaired_rgb"],
        "unpaired_depth": sync["unpaired_depth"],
        "camera_info_mismatch": sync["camera_info_mismatch"],
        "pose_unavailable": sync["pose_unavailable"],
        "tilt_rejected": sync["tilt_rejected"],
        "dropped_backpressure_pairs": proc["dropped_backpressure_pairs"],
        "max_abs_sync_ms": sync["max_abs_sync_ms"],
        "end_to_end_latency_ms": proc["end_to_end_latency_ms"],
        "frame_proc_ms": proc["frame_proc_ms"],
        "geometry_fit_ms": proc["geometry_fit_ms"],
        "actual_update_interval_s": proc["actual_update_interval_s"],
        "live_peak_rss_mb": proc["peak_rss_mb"],
        "travel_m": loc["travel_m"],
        "jump_count": loc["jump_count"],
        "gnss_tier": loc["gnss_tier"],
        "gnss_h_acc_m": loc["gnss_h_acc_m"],
        "geographic_preview_valid": bool(geo.get("valid")),
        "geographic_alignment_rmse_m": geo.get("alignment_rmse_m"),
        "geographic_reason": geo.get("reason"),
        "final_geometry_status": snap.get("geometry_status"),
        "final_phase29_status": g29.get("status"),
        "final_priority_step": op.get("priority_step"),
        "wall_count": gm.get("wall_count"),
        "row_direction_deg": gm.get("row_direction_deg"),
        "row_spacing_m": gm.get("row_spacing_m"),
        "common_span_m": (g29.get("evidence") or {}).get("common_span_m"),
        "shadow_safety_invariant_all_frames": safety_ok,
        "snapshot_count": len(timeline),
        "phase29_transitions": transitions,
        "timeline": timeline,
    }


def plot_validation(results: list[dict[str, Any]], out_png: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(16.5, 4.8), dpi=150)

    labels = [
        f"{r.get('bag_name', r['recording_id']).replace('geozigzag_', '').replace('_20261210_', ' ')} ({r['pose_source_requested']})"
        for r in results
    ]
    x = list(range(len(results)))

    # Panel 1: E2E Latency & Geometry Fit Time
    p50 = [float((r["end_to_end_latency_ms"] or {}).get("p50") or 0.0) for r in results]
    p95 = [float((r["end_to_end_latency_ms"] or {}).get("p95") or 0.0) for r in results]
    fit_p95 = [float((r["geometry_fit_ms"] or {}).get("p95") or 0.0) for r in results]
    w = 0.27
    axes[0].bar([i - w for i in x], p50, width=w, label="E2E p50 (ms)", color="#2563eb")
    axes[0].bar(x, p95, width=w, label="E2E p95 (ms)", color="#f59e0b")
    axes[0].bar([i + w for i in x], fit_p95, width=w, label="Geom fit p95 (ms)", color="#10b981")
    axes[0].set_title("1x Replay Processing Latency")
    axes[0].set_ylabel("Milliseconds")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, fontsize=7.5, rotation=32, ha="right")
    axes[0].grid(axis="y", alpha=0.3)
    axes[0].legend(fontsize=8)

    # Panel 2: Frame throughput & backpressure drops + CPU%
    proc_cnt = [int(r["processed_frames"]) for r in results]
    drops = [int(r["dropped_backpressure_pairs"]) for r in results]
    cpu_pct = [float(r["avg_cpu_pct"]) for r in results]
    axes[1].bar([i - 0.18 for i in x], proc_cnt, width=0.36, label="Processed frames", color="#16a34a")
    axes[1].bar([i + 0.18 for i in x], drops, width=0.36, label="Queue drops", color="#dc2626")
    ax2 = axes[1].twinx()
    ax2.plot(x, cpu_pct, color="#334155", marker="o", linewidth=1.8, label="Avg CPU %")
    ax2.set_ylabel("Avg Process CPU (%)")
    axes[1].set_title("Frame Throughput, Backpressure & CPU")
    axes[1].set_ylabel("Frame pairs")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, fontsize=7.5, rotation=32, ha="right")
    axes[1].grid(axis="y", alpha=0.3)
    h1, l1 = axes[1].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    axes[1].legend(h1 + h2, l1 + l2, fontsize=7.5, loc="upper right")

    # Panel 3: Progressive Shared Longitudinal Overlap vs Time
    colors = ["#2563eb", "#16a34a", "#d97706", "#7c3aed"]
    plotted = 0
    for r in results:
        if r["pose_source_requested"] != "tf":
            continue
        ts = [pt["t_s"] for pt in r["timeline"]]
        spans = [float(pt["common_span_m"] or 0.0) for pt in r["timeline"]]
        if ts:
            tag = r.get("bag_name", r["recording_id"]).replace("geozigzag_", "").replace("_20261210_", " ")
            axes[2].plot(ts, spans, marker="o", markersize=3, linewidth=1.8, color=colors[plotted % len(colors)], label=f"{tag} ({r['final_phase29_status']})")
            plotted += 1
    axes[2].axhline(0.8, color="#dc2626", linestyle="--", linewidth=1.2, label="Phase 2.9 min overlap (0.8 m)")
    axes[2].set_title("Progressive Longitudinal Overlap vs Time")
    axes[2].set_xlabel("Session elapsed (s)")
    axes[2].set_ylabel("Observed row overlap (m)")
    axes[2].grid(alpha=0.3)
    if plotted > 0:
        axes[2].legend(fontsize=7.0, loc="upper left")

    fig.suptitle("GeoZigZag Live Guided Acquisition — Real-Time 1.0x Archived Replay Validation", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate live acquisition via 1.0x archived rosbag replay.")
    parser.add_argument("--bag-root", default=str(DEFAULT_PHASE2_BAG_ROOT))
    parser.add_argument(
        "--out-dir",
        default=str(Path.home() / ".local/share/geozigzag/phase2/artifacts/GZP2-LIVE-GUIDED-ACQ-20261216"),
    )
    parser.add_argument("--playback-rate", type=float, default=1.0)
    parser.add_argument("--update-interval", type=float, default=1.5)
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sessions_dir = out_dir / "replay_sessions"
    bag_root = Path(args.bag_root).expanduser()
    recs = discover_recordings([bag_root])
    by_name = {r["name"]: r["recording_id"] for r in recs}
    mgr = LiveAcquisitionManager(recording_roots=[bag_root], sessions_root=sessions_dir)

    results: list[dict[str, Any]] = []
    try:
        for bag_name, pose_src in DEFAULT_CASES:
            rec_id = by_name[bag_name]
            print(f"[replay] Starting {bag_name} ({pose_src}) @ {args.playback_rate}x ...", flush=True)
            res = run_case(mgr, rec_id, pose_src, args.playback_rate, args.update_interval, args.timeout)
            res["bag_name"] = bag_name
            print(
                f"  -> status={res['session_status']} processed={res['processed_frames']}/{res['paired_frames']} "
                f"drops={res['dropped_backpressure_pairs']} e2e_p95={res['end_to_end_latency_ms']['p95']}ms "
                f"geom={res['final_geometry_status']} p29={res['final_phase29_status']}",
                flush=True,
            )
            results.append(res)
    finally:
        mgr.shutdown_all()

    metrics_path = out_dir / "replay_metrics.json"
    metrics_path.write_text(json.dumps({"results": results}, indent=2), encoding="utf-8")
    plot_path = out_dir / "live_replay_validation.png"
    plot_validation(results, plot_path)
    print(f"Saved: {metrics_path}")
    print(f"Saved: {plot_path}")


if __name__ == "__main__":
    main()
