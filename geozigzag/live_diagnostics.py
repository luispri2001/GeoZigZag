"""Real-time acquisition diagnostics: stream watchdogs, sync, latency, CPU/RSS, and farmer health lights."""

from __future__ import annotations

from collections import deque
import math
import os
import threading
import time
from typing import Any

from .live_pose_interface import PoseQualitySnapshot
from .phase2_gnss_quality import (
    NAVPVT_CARR_FIXED,
    NAVPVT_CARR_FLOAT,
    NAVSTATUS_SPOOF_INDICATED,
    _extract_fix_record,
    _extract_navpvt_record,
    _extract_navstatus_record,
)

DEFAULT_STREAM_THRESHOLDS: dict[str, tuple[float, float]] = {
    "rgb": (1.5, 4.0),
    "depth": (1.5, 4.0),
    "rgb_info": (2.5, 5.0),
    "depth_info": (2.5, 5.0),
    "pose": (1.5, 4.0),
    "imu": (2.5, 5.0),
    "gnss": (3.0, 6.0),
}

_PAGE_SIZE = os.sysconf("SC_PAGE_SIZE") if hasattr(os, "sysconf") else 4096


def _read_rss_mb() -> float | None:
    try:
        parts = open("/proc/self/statm", encoding="utf-8").read().split()
        if len(parts) >= 2:
            rss_pages = int(parts[1])
            return float(rss_pages * _PAGE_SIZE / (1024.0 * 1024.0))
    except OSError:
        pass
    return None


def _percentile(sorted_vals: list[float], pct: float) -> float | None:
    if not sorted_vals:
        return None
    pos = (len(sorted_vals) - 1) * pct
    lo = math.floor(pos)
    hi = math.ceil(pos)
    if lo == hi:
        return float(sorted_vals[lo])
    return float(sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (pos - lo))


def _latency_stats(values: deque[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "latest": None, "p50": None, "p95": None, "max": None}
    arr = sorted(float(v) for v in values)
    return {
        "count": len(arr),
        "latest": float(values[-1]),
        "p50": _percentile(arr, 0.50),
        "p95": _percentile(arr, 0.95),
        "max": float(arr[-1]),
    }


class _StreamMonitor:
    """Sliding-window rate and gap tracker for one logical input stream."""

    def __init__(self, name: str, *, stale_s: float, lost_s: float, required: bool = True) -> None:
        self.name = name
        self.stale_s = float(stale_s)
        self.lost_s = float(lost_s)
        self.required = bool(required)
        self.configured = True
        self.rx_wall_s: deque[float] = deque(maxlen=256)
        self.count = 0
        self.last_wall_s: float | None = None
        self.last_header_ns: int | None = None
        self.max_gap_s = 0.0
        self.non_increasing_count = 0

    def record(self, wall_s: float, header_ns: int | None) -> None:
        self.count += 1
        if self.last_wall_s is not None:
            gap = max(0.0, wall_s - self.last_wall_s)
            if gap > self.max_gap_s:
                self.max_gap_s = gap
        self.last_wall_s = wall_s
        self.rx_wall_s.append(wall_s)
        if header_ns is not None:
            if self.last_header_ns is not None and header_ns <= self.last_header_ns:
                self.non_increasing_count += 1
            self.last_header_ns = int(header_ns)

    def snapshot(self, now_s: float, session_age_s: float) -> dict[str, Any]:
        if not self.configured:
            return {
                "state": "NOT_CONFIGURED",
                "count": 0,
                "hz": 0.0,
                "age_s": None,
                "max_gap_s": 0.0,
                "non_increasing": 0,
            }
        recent = [t for t in self.rx_wall_s if now_s - t <= 3.0]
        hz = 0.0
        if len(recent) >= 2:
            span = max(recent[-1] - recent[0], 0.25)
            hz = float((len(recent) - 1) / span)
        age = (now_s - self.last_wall_s) if self.last_wall_s is not None else None
        if self.count == 0:
            state = "LOST" if (self.required and session_age_s > self.lost_s) else "WAITING"
        elif age is not None and age > self.lost_s:
            state = "LOST"
        elif age is not None and age > self.stale_s:
            state = "STALE"
        else:
            state = "OK"
        return {
            "state": state,
            "count": self.count,
            "hz": round(hz, 2),
            "age_s": round(age, 3) if age is not None else None,
            "max_gap_s": round(self.max_gap_s, 3),
            "non_increasing": self.non_increasing_count,
        }


class LiveDiagnosticsTracker:
    """Thread-safe diagnostics, watchdog alerts, and resource measurements."""

    def __init__(self, *, has_gnss: bool = False, has_imu: bool = True) -> None:
        self._lock = threading.RLock()
        self._started_wall_s = time.monotonic()
        self._started_cpu_s = time.process_time()
        self._last_cpu_wall_s = self._started_wall_s
        self._last_cpu_s = self._started_cpu_s
        self._last_cpu_pct = 0.0
        self._paused = False
        self._ended = False

        self._streams = {
            name: _StreamMonitor(
                name,
                stale_s=stale_s,
                lost_s=lost_s,
                required=name in ("rgb", "depth", "rgb_info", "depth_info", "pose"),
            )
            for name, (stale_s, lost_s) in DEFAULT_STREAM_THRESHOLDS.items()
        }
        self._streams["imu"].configured = bool(has_imu)
        self._streams["gnss"].configured = bool(has_gnss)

        # Sync & calibration counters
        self._paired_frames = 0
        self._processed_frames = 0
        self._unpaired_rgb = 0
        self._unpaired_depth = 0
        self._camera_info_mismatch = 0
        self._pose_unavailable = 0
        self._tilt_rejected = 0
        self._last_sync_delta_ms: float | None = None
        self._max_abs_sync_ms = 0.0
        self._last_pose_age_ms: float | None = None

        # Processing & resource counters
        self._queue_depth = 0
        self._queue_capacity = 4
        self._dropped_backpressure = 0
        self._latest_processing_lag_s: float | None = None
        self._e2e_ms: deque[float] = deque(maxlen=128)
        self._frame_proc_ms: deque[float] = deque(maxlen=128)
        self._geom_fit_ms: deque[float] = deque(maxlen=128)
        self._update_wall_intervals_s: deque[float] = deque(maxlen=64)
        self._last_geometry_update_wall_s: float | None = None
        self._peak_rss_mb = _read_rss_mb() or 0.0

        # GNSS quality cache
        self._last_navpvt: dict[str, Any] | None = None
        self._last_navstatus: dict[str, Any] | None = None
        self._last_fix: dict[str, Any] | None = None
        self._gnss_tier = "none"
        self._gnss_h_acc_m: float | None = None
        self._gnss_num_sv: int | None = None
        self._gnss_accepted_epochs = 0

    def set_stream_configured(self, name: str, configured: bool) -> None:
        with self._lock:
            if name in self._streams:
                self._streams[name].configured = bool(configured)

    def set_paused(self, paused: bool) -> None:
        with self._lock:
            self._paused = bool(paused)

    def set_ended(self) -> None:
        with self._lock:
            self._ended = True

    def note_rx(self, stream_name: str, header_ns: int | None, wall_s: float | None = None) -> None:
        now = time.monotonic() if wall_s is None else float(wall_s)
        with self._lock:
            if stream_name in self._streams:
                self._streams[stream_name].record(now, header_ns)

    def note_gnss_msg(self, kind: str, msg: Any, receive_ns: int, wall_s: float | None = None) -> None:
        now = time.monotonic() if wall_s is None else float(wall_s)
        with self._lock:
            self._streams["gnss"].configured = True
            header_ns = None
            if hasattr(msg, "header"):
                header_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            self._streams["gnss"].record(now, header_ns)
            try:
                if kind == "fix":
                    self._last_fix = _extract_fix_record(msg, receive_ns)
                elif kind == "navpvt":
                    self._last_navpvt = _extract_navpvt_record(msg, receive_ns)
                elif kind == "navstatus":
                    self._last_navstatus = _extract_navstatus_record(msg, receive_ns)
            except Exception:
                return
            self._recompute_gnss_tier_locked()

    def _recompute_gnss_tier_locked(self) -> None:
        fix = self._last_fix
        pvt = self._last_navpvt
        nst = self._last_navstatus
        if fix is None and pvt is None:
            self._gnss_tier = "none"
            return
        if fix is not None and (
            fix["status"] < 0 or not math.isfinite(fix["lat_deg"]) or not math.isfinite(fix["lon_deg"])
        ):
            self._gnss_tier = "invalid"
            return
        if nst is not None and (not nst["gps_fix_ok"] or nst["spoof_state"] >= NAVSTATUS_SPOOF_INDICATED):
            self._gnss_tier = "invalid"
            return
        if pvt is not None:
            self._gnss_num_sv = int(pvt["num_sv"])
            self._gnss_h_acc_m = float(pvt["h_acc_m"])
            if not pvt["gnss_fix_ok"] or pvt["fix_type"] < 2:
                self._gnss_tier = "invalid"
                return
            if pvt["carr_soln"] == NAVPVT_CARR_FIXED and pvt["diff_soln"] and pvt["h_acc_m"] <= 0.08:
                self._gnss_tier = "rtk_fixed"
                self._gnss_accepted_epochs += 1
                return
            if pvt["carr_soln"] == NAVPVT_CARR_FLOAT and pvt["diff_soln"] and pvt["h_acc_m"] <= 0.50:
                self._gnss_tier = "rtk_float"
                self._gnss_accepted_epochs += 1
                return
            if pvt["h_acc_m"] <= 5.0:
                self._gnss_tier = "standard_gnss"
                return
            self._gnss_tier = "invalid"
            return
        if fix is not None:
            self._gnss_h_acc_m = fix["h_acc_m"]
            self._gnss_tier = "standard_gnss"
            self._gnss_accepted_epochs += 1

    def note_sync_pair(self, rgb_stamp_ns: int, depth_stamp_ns: int) -> None:
        delta_ms = abs(rgb_stamp_ns - depth_stamp_ns) / 1e6
        with self._lock:
            self._paired_frames += 1
            self._last_sync_delta_ms = delta_ms
            if delta_ms > self._max_abs_sync_ms:
                self._max_abs_sync_ms = delta_ms

    def note_unpaired(self, *, rgb_dropped: int = 0, depth_dropped: int = 0) -> None:
        with self._lock:
            self._unpaired_rgb += int(rgb_dropped)
            self._unpaired_depth += int(depth_dropped)

    def note_drop_reason(self, reason: str) -> None:
        with self._lock:
            if reason == "camera_info_mismatch":
                self._camera_info_mismatch += 1
            elif reason == "pose_unavailable":
                self._pose_unavailable += 1
            elif reason == "tilt_rejected":
                self._tilt_rejected += 1
            elif reason == "backpressure":
                self._dropped_backpressure += 1

    def note_queue_state(self, depth: int, capacity: int) -> None:
        with self._lock:
            self._queue_depth = int(depth)
            self._queue_capacity = int(capacity)

    def note_processed_frame(
        self,
        *,
        pair_enqueued_wall_s: float,
        frame_done_wall_s: float,
        frame_proc_s: float,
        pose_age_ms: float | None,
    ) -> None:
        e2e_ms = max(0.0, (frame_done_wall_s - pair_enqueued_wall_s) * 1000.0)
        lag_s = max(0.0, frame_done_wall_s - pair_enqueued_wall_s)
        proc_ms = max(0.0, frame_proc_s * 1000.0)
        with self._lock:
            self._processed_frames += 1
            self._last_pose_age_ms = pose_age_ms
            self._latest_processing_lag_s = lag_s
            self._e2e_ms.append(e2e_ms)
            self._frame_proc_ms.append(proc_ms)
            rss = _read_rss_mb()
            if rss is not None and rss > self._peak_rss_mb:
                self._peak_rss_mb = rss

    def note_geometry_fit(self, fit_duration_s: float, wall_s: float | None = None) -> None:
        now = time.monotonic() if wall_s is None else float(wall_s)
        with self._lock:
            self._geom_fit_ms.append(max(0.0, fit_duration_s * 1000.0))
            if self._last_geometry_update_wall_s is not None:
                self._update_wall_intervals_s.append(max(0.0, now - self._last_geometry_update_wall_s))
            self._last_geometry_update_wall_s = now
            rss = _read_rss_mb()
            if rss is not None and rss > self._peak_rss_mb:
                self._peak_rss_mb = rss

    def snapshot(
        self,
        *,
        pose_quality: PoseQualitySnapshot | None,
        travel_m: float,
        update_interval_s: float,
        now_wall_s: float | None = None,
    ) -> dict[str, Any]:
        now = time.monotonic() if now_wall_s is None else float(now_wall_s)
        cpu_now = time.process_time()
        with self._lock:
            dt_wall = now - self._last_cpu_wall_s
            if dt_wall >= 0.25:
                self._last_cpu_pct = max(0.0, 100.0 * (cpu_now - self._last_cpu_s) / dt_wall)
                self._last_cpu_wall_s = now
                self._last_cpu_s = cpu_now
            session_age_s = max(0.0, now - self._started_wall_s)
            streams = {
                name: mon.snapshot(now, session_age_s)
                for name, mon in self._streams.items()
            }
            rss_now = _read_rss_mb()
            if rss_now is not None and rss_now > self._peak_rss_mb:
                self._peak_rss_mb = rss_now

            e2e = _latency_stats(self._e2e_ms)
            proc = _latency_stats(self._frame_proc_ms)
            fit_ms = _latency_stats(self._geom_fit_ms)
            cadence_stats = _latency_stats(self._update_wall_intervals_s)

            # Evaluate farmer alerts & traffic lights (paused/ended suppress active disconnect alarms)
            alerts: list[dict[str, Any]] = []
            cam_states = (streams["rgb"]["state"], streams["depth"]["state"])
            pose_state = streams["pose"]["state"]

            if not self._paused and not self._ended:
                if "LOST" in cam_states or pose_state == "LOST":
                    lost = [k for k in ("rgb", "depth", "pose") if streams[k]["state"] == "LOST"]
                    alerts.append({
                        "code": "CONNECTION_LOST",
                        "severity": "error",
                        "message": f"Sensor signal lost ({', '.join(lost)}). Check cables or ROS 2 connection.",
                    })
                elif "STALE" in cam_states or pose_state == "STALE":
                    stale = [k for k in ("rgb", "depth", "pose") if streams[k]["state"] == "STALE"]
                    alerts.append({
                        "code": "STALE_DATA",
                        "severity": "warn",
                        "message": f"Delayed sensor frames ({', '.join(stale)} > 1.5 s old).",
                    })

            lag_s = self._latest_processing_lag_s or 0.0
            delayed = (
                self._queue_depth >= self._queue_capacity
                or lag_s > max(1.0, update_interval_s * 1.2)
                or (e2e["latest"] is not None and float(e2e["latest"]) > 1800.0)
            )
            if delayed:
                alerts.append({
                    "code": "PROCESSING_DELAYED",
                    "severity": "warn",
                    "message": f"Processing is falling behind live frames (lag {lag_s:.1f} s, dropped {self._dropped_backpressure}).",
                })

            if pose_quality is not None and pose_quality.jump_count > 0:
                alerts.append({
                    "code": "POSE_JUMP",
                    "severity": "warn",
                    "message": f"Detected {pose_quality.jump_count} sudden position jump(s); check wheel slip or odometry.",
                })
            if self._tilt_rejected > 0:
                alerts.append({
                    "code": "ATTITUDE_TILT",
                    "severity": "warn",
                    "message": f"Skipped {self._tilt_rejected} frame(s) due to extreme robot tilt (> 35 deg).",
                })
            if self._camera_info_mismatch > 0:
                alerts.append({
                    "code": "CALIBRATION_MISMATCH",
                    "severity": "warn",
                    "message": f"Skipped {self._camera_info_mismatch} frame(s) where RGB & depth calibrations differed.",
                })

            # Traffic-light summaries
            def _light(level: str, label: str, detail: str) -> dict[str, str]:
                return {"level": level, "label": label, "detail": detail}

            if self._ended:
                cam_light = _light("neutral", "Stopped", f"{self._paired_frames} paired frames captured")
                pose_light = _light("neutral", "Stopped", f"Travel {travel_m:.2f} m")
            elif "LOST" in cam_states:
                cam_light = _light("error", "Camera lost", "No recent RGB-D frames")
            elif "STALE" in cam_states:
                cam_light = _light("warn", "Camera slow", "Delayed RGB-D updates")
            elif "WAITING" in cam_states:
                cam_light = _light("neutral", "Waiting", "Waiting for camera frames")
            else:
                cam_light = _light("ok", "Camera OK", f"{streams['depth']['hz']:.1f} Hz depth")

            if not self._ended:
                if pose_state == "LOST":
                    pose_light = _light("error", "Pose lost", "No recent robot position")
                elif pose_state == "STALE":
                    pose_light = _light("warn", "Pose delayed", f"Age {streams['pose']['age_s']} s")
                elif pose_quality is not None and pose_quality.jump_count > 0:
                    pose_light = _light("warn", "Pose jump", f"{pose_quality.jump_count} jump(s) flagged")
                elif pose_state == "WAITING":
                    pose_light = _light("neutral", "Waiting", "Waiting for robot pose")
                else:
                    pose_light = _light("ok", "Pose OK", f"{streams['pose']['hz']:.1f} Hz · {travel_m:.2f} m")

            if self._paired_frames == 0:
                sync_light = _light("neutral", "Sync waiting", "No paired frames yet")
            elif self._pose_unavailable > max(3, self._paired_frames // 2):
                sync_light = _light("warn", "Pose sync gap", f"{self._pose_unavailable} frames missed causal pose")
            elif self._max_abs_sync_ms > 50.0:
                sync_light = _light("warn", "Sync skew", f"Max RGB-D delta {self._max_abs_sync_ms:.0f} ms")
            else:
                sync_light = _light("ok", "Synced", f"{self._processed_frames}/{self._paired_frames} matched")

            if delayed:
                proc_light = _light("warn", "Processing slow", f"{self._dropped_backpressure} queued frames skipped")
            elif self._processed_frames == 0:
                proc_light = _light("neutral", "Idle", "No frames processed yet")
            else:
                lat_p50 = e2e["p50"]
                proc_light = _light("ok", "Real-time", f"Median {lat_p50:.0f} ms" if lat_p50 is not None else "Active")

            if not self._streams["gnss"].configured:
                gnss_light = _light("neutral", "Local mode", "No live GNSS stream required")
            elif self._gnss_tier == "rtk_fixed":
                gnss_light = _light("ok", "RTK Fixed", f"Acc {self._gnss_h_acc_m:.3f} m" if self._gnss_h_acc_m else "High accuracy")
            elif self._gnss_tier == "rtk_float":
                gnss_light = _light("warn", "RTK Float", f"Acc {self._gnss_h_acc_m:.2f} m" if self._gnss_h_acc_m else "Float precision")
            elif streams["gnss"]["state"] == "LOST":
                gnss_light = _light("warn", "GNSS lost", "Using local odometry")
            else:
                gnss_light = _light("neutral", self._gnss_tier.replace("_", " ").title(), "Local frame remains primary")

            overall = "error" if any(a["severity"] == "error" for a in alerts) else (
                "warn" if any(a["severity"] == "warn" for a in alerts) else "ok"
            )

            return {
                "overall": overall,
                "session_elapsed_s": round(session_age_s, 2),
                "paused": self._paused,
                "ended": self._ended,
                "streams": streams,
                "sync": {
                    "paired_frames": self._paired_frames,
                    "processed_frames": self._processed_frames,
                    "unpaired_rgb": self._unpaired_rgb,
                    "unpaired_depth": self._unpaired_depth,
                    "camera_info_mismatch": self._camera_info_mismatch,
                    "pose_unavailable": self._pose_unavailable,
                    "tilt_rejected": self._tilt_rejected,
                    "last_sync_delta_ms": round(self._last_sync_delta_ms, 2) if self._last_sync_delta_ms is not None else None,
                    "max_abs_sync_ms": round(self._max_abs_sync_ms, 2),
                    "last_pose_age_ms": round(self._last_pose_age_ms, 2) if self._last_pose_age_ms is not None else None,
                },
                "localization": {
                    "source_id": pose_quality.source_id if pose_quality else None,
                    "available": pose_quality.available if pose_quality else False,
                    "sample_count": pose_quality.sample_count if pose_quality else 0,
                    "rate_hz": round(pose_quality.rate_hz, 2) if pose_quality else 0.0,
                    "jump_count": pose_quality.jump_count if pose_quality else 0,
                    "dropped_invalid_count": pose_quality.dropped_invalid_count if pose_quality else 0,
                    "travel_m": round(travel_m, 3),
                    "reason": pose_quality.reason if pose_quality else "uninitialized",
                    "gnss_tier": self._gnss_tier,
                    "gnss_h_acc_m": round(self._gnss_h_acc_m, 4) if self._gnss_h_acc_m is not None else None,
                    "gnss_num_sv": self._gnss_num_sv,
                    "gnss_accepted_epochs": self._gnss_accepted_epochs,
                },
                "processing": {
                    "queue_depth": self._queue_depth,
                    "queue_capacity": self._queue_capacity,
                    "dropped_backpressure_pairs": self._dropped_backpressure,
                    "processing_lag_s": round(lag_s, 3),
                    "end_to_end_latency_ms": e2e,
                    "frame_proc_ms": proc,
                    "geometry_fit_ms": fit_ms,
                    "actual_update_interval_s": cadence_stats,
                    "latency_semantics": {
                        "end_to_end_latency_ms": "pair_enqueued_wall_s (latest of rgb/depth receipt) -> frame_done_wall_s (clusters extracted); excludes periodic geometry fit wait & UI polling",
                        "frame_proc_ms": "perception worker compute time per admitted frame pair",
                        "geometry_fit_ms": "incremental field geometry + Phase 2.9 evaluation duration per snapshot",
                        "actual_update_interval_s": "wall interval between published live snapshots",
                        "ui_poll_note": "Studio web UI polls /api/phase2/live/sessions/<id> every 1.0 s",
                    },
                    "rss_mb": round(rss_now, 2) if rss_now is not None else None,
                    "peak_rss_mb": round(self._peak_rss_mb, 2),
                    "cpu_pct": round(self._last_cpu_pct, 1),
                },
                "health_lights": {
                    "camera": cam_light,
                    "pose": pose_light,
                    "sync": sync_light,
                    "processing": proc_light,
                    "gnss": gnss_light,
                },
                "alerts": alerts,
            }
