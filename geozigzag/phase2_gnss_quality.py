"""GNSS/RTK rosbag ingestion, epoch deduplication, and quality assessment for GeoZigZag Phase 2."""

from __future__ import annotations

import bisect
from collections import Counter
from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
from typing import Any

import numpy as np


DEFAULT_GNSS_TOPICS: dict[str, str] = {
    "fix": "/wildboar2/fix",
    "fix_velocity": "/wildboar2/fix_velocity",
    "navheading": "/wildboar2/navheading",
    "navpvt": "/wildboar2/navpvt",
    "navrelposned": "/wildboar2/navrelposned",
    "navsat": "/wildboar2/navstate",
    "navstatus": "/wildboar2/navstatus",
    "navsvin": "/wildboar2/navsvin",
    "rxmrtcm": "/wildboar2/rxmrtcm",
    "navclock": "/wildboar2/navclock",
    "monhw": "/wildboar2/monhw",
    "aidalm": "/wildboar2/aidalm",
    "aideph": "/wildboar2/aideph",
}

DEFAULT_GNSS_QUALITY_CONFIG: dict[str, Any] = {
    "max_rtk_fixed_h_acc_m": 0.08,
    "max_rtk_float_h_acc_m": 0.50,
    "max_standard_h_acc_m": 5.0,
    "max_gnss_speed_mps": 6.0,
    "max_jump_step_m": 3.0,
    "outage_gap_s": 2.0,
    "max_clock_skew_s": 0.5,
    "max_timestamp_jitter_s": 1.0,
    "min_satellites": 4,
    "stale_repeat_limit": 3,
    "max_heading_acc_deg": 5.0,
    "min_moving_baseline_m": 0.15,
    "max_moving_baseline_m": 10.0,
    "allow_standalone_navheading": False,
    "min_valid_rtcm_window_s": 15.0,
}

# Constants matching ROS 2 sensor_msgs/NavSatStatus & ublox_msgs definitions
NAVSAT_STATUS_NO_FIX = -1
NAVSAT_STATUS_FIX = 0
NAVSAT_STATUS_SBAS_FIX = 1
NAVSAT_STATUS_GBAS_FIX = 2
NAVSAT_COV_UNKNOWN = 0

NAVPVT_VALID_DATE = 1
NAVPVT_VALID_TIME = 2
NAVPVT_VALID_FULLY_RESOLVED = 4
NAVPVT_FIX_TYPE_NO_FIX = 0
NAVPVT_FIX_TYPE_DEAD_RECKONING_ONLY = 1
NAVPVT_FIX_TYPE_2D = 2
NAVPVT_FIX_TYPE_3D = 3
NAVPVT_FIX_TYPE_GNSS_DR = 4
NAVPVT_FIX_TYPE_TIME_ONLY = 5

NAVPVT_FLAGS_GNSS_FIX_OK = 1
NAVPVT_FLAGS_DIFF_SOLN = 2
NAVPVT_FLAGS_HEAD_VEH_VALID = 32
NAVPVT_FLAGS_CARR_MASK = 192
NAVPVT_CARR_NONE = 0
NAVPVT_CARR_FLOAT = 64
NAVPVT_CARR_FIXED = 128

RELPOS_FLAGS_GNSS_FIX_OK = 1
RELPOS_FLAGS_DIFF_SOLN = 2
RELPOS_FLAGS_REL_POS_VALID = 4
RELPOS_FLAGS_CARR_MASK = 24
RELPOS_CARR_NONE = 0
RELPOS_CARR_FLOAT = 8
RELPOS_CARR_FIXED = 16
RELPOS_FLAGS_IS_MOVING = 32
RELPOS_FLAGS_REF_POS_MISS = 64
RELPOS_FLAGS_REF_OBS_MISS = 128
RELPOS_FLAGS_REL_POS_HEAD_VALID = 256

NAVSTATUS_FLAGS_GPS_FIX_OK = 1
NAVSTATUS_FLAGS_DIFF_SOLN = 2
NAVSTATUS_SPOOF_MASK = 24
NAVSTATUS_SPOOF_INDICATED = 2  # (flags2 & 24) >> 3 == 2 or 3

NAVSV_FLAGS_USED = 8
NAVSV_FLAGS_DIFF_CORR = 64
NAVSV_FLAGS_RTCM_CORR_USED = 131072

RXMRTCM_FLAGS_CRC_FAILED = 1

MONHW_JAMMING_MASK = 12
MONHW_JAMMING_CRITICAL = 3  # (flags & 12) >> 2 == 3

QUALITY_TIERS = ("rtk_fixed", "rtk_float", "standard_gnss", "invalid", "outage", "unknown")


def resolve_gnss_topics(config: dict[str, Any] | None = None) -> dict[str, str]:
    """Resolve configurable GNSS topic names from `config['topics']` and `config['gnss']['topics']`."""
    resolved = dict(DEFAULT_GNSS_TOPICS)
    cfg = config or {}
    topics_cfg = cfg.get("topics") or {}
    for key in resolved:
        prefixed = f"gnss_{key}"
        if prefixed in topics_cfg and topics_cfg[prefixed]:
            resolved[key] = str(topics_cfg[prefixed])
        elif key in topics_cfg and topics_cfg[key]:
            resolved[key] = str(topics_cfg[key])
    gnss_topics = (cfg.get("gnss") or {}).get("topics") or {}
    for key, val in gnss_topics.items():
        if key in resolved and val:
            resolved[key] = str(val)
    return resolved


def _safe_get_message(msg_type: str) -> Any | None:
    """Import ROS message class safely, returning None when an optional ublox_msgs type is unavailable."""
    try:
        from rosidl_runtime_py.utilities import get_message
        return get_message(msg_type)
    except Exception:
        return None


def _header_ns(header: Any) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _quat_to_yaw_rad(q: Any) -> float:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _navpvt_utc_ns(msg: Any) -> int | None:
    valid_mask = NAVPVT_VALID_DATE | NAVPVT_VALID_TIME | NAVPVT_VALID_FULLY_RESOLVED
    if (int(msg.valid) & valid_mask) != valid_mask:
        return None
    year = int(msg.year)
    month = int(msg.month)
    day = int(msg.day)
    hour = int(msg.hour)
    minute = int(msg.min)
    sec = int(msg.sec)
    nano = int(msg.nano)
    if year < 1980 or not (1 <= month <= 12) or not (1 <= day <= 31):
        return None
    extra_sec = 0
    if sec == 60:
        sec = 59
        extra_sec = 1
    try:
        dt = datetime(year, month, day, hour, minute, sec, tzinfo=timezone.utc) + timedelta(seconds=extra_sec)
    except ValueError:
        return None
    base_ns = int(round(dt.timestamp())) * 1_000_000_000
    return base_ns + nano


def _wrap_deg_0_360(angle_deg: float) -> float:
    return float(angle_deg) % 360.0


def _haversine_enu_delta_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """Approximate planar horizontal distance [m] between two WGS84 coordinates."""
    lat_mid = math.radians(0.5 * (lat1_deg + lat2_deg))
    dlat_rad = math.radians(lat2_deg - lat1_deg)
    dlon_rad = math.radians(lon2_deg - lon1_deg)
    north_m = dlat_rad * 6_371_000.0
    east_m = dlon_rad * 6_378_137.0 * math.cos(lat_mid)
    return math.hypot(east_m, north_m)


def _extract_fix_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    cov = [float(v) for v in msg.position_covariance]
    cov_type = int(msg.position_covariance_type)
    diag_ok = len(cov) >= 9 and all(math.isfinite(v) for v in (cov[0], cov[4], cov[8]))
    neg_cov = any(math.isfinite(cov[i]) and cov[i] < 0.0 for i in (0, 4, 8))
    h_acc_m: float | None = None
    v_acc_m: float | None = None
    if cov_type != NAVSAT_COV_UNKNOWN and diag_ok and not neg_cov:
        h_acc_m = math.sqrt(max(cov[0], cov[4], 0.0))
        v_acc_m = math.sqrt(max(cov[8], 0.0))
    return {
        "source_type": "fix",
        "header_ns": _header_ns(msg.header),
        "bag_t_ns": int(bag_t_ns),
        "frame_id": str(msg.header.frame_id),
        "status": int(msg.status.status),
        "service": int(msg.status.service),
        "lat_deg": float(msg.latitude),
        "lon_deg": float(msg.longitude),
        "alt_m": float(msg.altitude),
        "position_covariance_type": cov_type,
        "negative_covariance": neg_cov,
        "h_acc_m": h_acc_m,
        "v_acc_m": v_acc_m,
    }


def _extract_velocity_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    lin = msg.twist.twist.linear
    vx = float(lin.x)
    vy = float(lin.y)
    vz = float(lin.z)
    cov = [float(v) for v in msg.twist.covariance]
    s_acc_mps: float | None = None
    if len(cov) >= 36 and cov[0] >= 0.0 and cov[7] >= 0.0 and math.isfinite(cov[0]) and math.isfinite(cov[7]):
        s_acc_mps = math.sqrt(max(cov[0], cov[7]))
    return {
        "source_type": "fix_velocity",
        "header_ns": _header_ns(msg.header),
        "bag_t_ns": int(bag_t_ns),
        "frame_id": str(msg.header.frame_id),
        "vel_e_mps": vx,
        "vel_n_mps": vy,
        "vel_u_mps": vz,
        "g_speed_mps": math.hypot(vx, vy) if math.isfinite(vx) and math.isfinite(vy) else float("nan"),
        "s_acc_mps": s_acc_mps,
    }


def _extract_navheading_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    cov = [float(v) for v in msg.orientation_covariance]
    orient_cov_ok = len(cov) >= 9 and cov[0] >= 0.0 and math.isfinite(cov[8]) and cov[8] >= 0.0
    yaw_rad = _quat_to_yaw_rad(msg.orientation)
    # Note: ublox_gps publishes Imu orientation with ENU yaw = pi/2 - compass_heading_rad,
    # while NavRELPOSNED9 rel_pos_heading is CW from North. Keep both represented clearly.
    yaw_std_deg = math.degrees(math.sqrt(max(cov[8], 0.0))) if orient_cov_ok else None
    return {
        "source_type": "navheading",
        "header_ns": _header_ns(msg.header),
        "bag_t_ns": int(bag_t_ns),
        "frame_id": str(msg.header.frame_id),
        "yaw_rad": yaw_rad,
        "orientation_cov_valid": orient_cov_ok,
        "yaw_std_deg": yaw_std_deg,
    }


def _extract_navpvt_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    flags = int(msg.flags)
    return {
        "source_type": "navpvt",
        "bag_t_ns": int(bag_t_ns),
        "i_tow_ms": int(msg.i_tow),
        "utc_t_ns": _navpvt_utc_ns(msg),
        "valid_time_flags": int(msg.valid),
        "t_acc_ns": int(msg.t_acc),
        "fix_type": int(msg.fix_type),
        "flags": flags,
        "flags2": int(msg.flags2),
        "gnss_fix_ok": bool(flags & NAVPVT_FLAGS_GNSS_FIX_OK),
        "diff_soln": bool(flags & NAVPVT_FLAGS_DIFF_SOLN),
        "head_veh_valid": bool(flags & NAVPVT_FLAGS_HEAD_VEH_VALID),
        "carr_soln": flags & NAVPVT_FLAGS_CARR_MASK,
        "num_sv": int(msg.num_sv),
        "lat_deg": float(msg.lat) * 1e-7,
        "lon_deg": float(msg.lon) * 1e-7,
        "height_m": float(msg.height) * 1e-3,
        "h_msl_m": float(msg.h_msl) * 1e-3,
        "h_acc_m": float(msg.h_acc) * 1e-3,
        "v_acc_m": float(msg.v_acc) * 1e-3,
        "vel_e_mps": float(msg.vel_e) * 1e-3,
        "vel_n_mps": float(msg.vel_n) * 1e-3,
        "vel_u_mps": -float(msg.vel_d) * 1e-3,
        "g_speed_mps": float(msg.g_speed) * 1e-3,
        "cog_deg": _wrap_deg_0_360(float(msg.heading) * 1e-5),
        "head_veh_deg": _wrap_deg_0_360(float(msg.head_veh) * 1e-5),
        "s_acc_mps": float(msg.s_acc) * 1e-3,
        "head_acc_deg": float(msg.head_acc) * 1e-5,
        "p_dop": float(msg.p_dop) * 0.01,
    }


def _extract_navrelposned_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    flags = int(msg.flags)
    rel_n = float(msg.rel_pos_n) * 1e-2 + float(msg.rel_pos_hpn) * 1e-4
    rel_e = float(msg.rel_pos_e) * 1e-2 + float(msg.rel_pos_hpe) * 1e-4
    rel_d = float(msg.rel_pos_d) * 1e-2 + float(msg.rel_pos_hpd) * 1e-4
    rel_len = float(msg.rel_pos_length) * 1e-2 + float(msg.rel_pos_hp_length) * 1e-4
    return {
        "source_type": "navrelposned",
        "bag_t_ns": int(bag_t_ns),
        "i_tow_ms": int(msg.i_tow),
        "ref_station_id": int(msg.ref_station_id),
        "rel_pos_n_m": rel_n,
        "rel_pos_e_m": rel_e,
        "rel_pos_d_m": rel_d,
        "rel_pos_length_m": rel_len,
        "rel_pos_heading_deg": _wrap_deg_0_360(float(msg.rel_pos_heading) * 1e-5),
        "acc_n_m": float(msg.acc_n) * 1e-4,
        "acc_e_m": float(msg.acc_e) * 1e-4,
        "acc_d_m": float(msg.acc_d) * 1e-4,
        "acc_length_m": float(msg.acc_length) * 1e-4,
        "acc_heading_deg": float(msg.acc_heading) * 1e-5,
        "flags": flags,
        "gnss_fix_ok": bool(flags & RELPOS_FLAGS_GNSS_FIX_OK),
        "diff_soln": bool(flags & RELPOS_FLAGS_DIFF_SOLN),
        "rel_pos_valid": bool(flags & RELPOS_FLAGS_REL_POS_VALID),
        "carr_soln": flags & RELPOS_FLAGS_CARR_MASK,
        "is_moving": bool(flags & RELPOS_FLAGS_IS_MOVING),
        "ref_pos_miss": bool(flags & RELPOS_FLAGS_REF_POS_MISS),
        "ref_obs_miss": bool(flags & RELPOS_FLAGS_REF_OBS_MISS),
        "rel_pos_head_valid": bool(flags & RELPOS_FLAGS_REL_POS_HEAD_VALID),
    }


def _extract_navstatus_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    flags = int(msg.flags)
    fix_stat = int(msg.fix_stat)
    flags2 = int(msg.flags2)
    return {
        "source_type": "navstatus",
        "bag_t_ns": int(bag_t_ns),
        "i_tow_ms": int(msg.i_tow),
        "gps_fix": int(msg.gps_fix),
        "gps_fix_ok": bool(flags & NAVSTATUS_FLAGS_GPS_FIX_OK),
        "diff_soln": bool(flags & NAVSTATUS_FLAGS_DIFF_SOLN),
        "diff_corr_avail": bool(fix_stat & 1),
        "spoof_state": (flags2 & NAVSTATUS_SPOOF_MASK) >> 3,
    }


def _extract_navsat_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    sv_list = getattr(msg, "sv", []) or []
    used = 0
    diff_corr = 0
    rtcm_used = 0
    cnos: list[float] = []
    for sv in sv_list:
        f = int(sv.flags)
        if f & NAVSV_FLAGS_USED:
            used += 1
            cnos.append(float(sv.cno))
        if f & NAVSV_FLAGS_DIFF_CORR:
            diff_corr += 1
        if f & NAVSV_FLAGS_RTCM_CORR_USED:
            rtcm_used += 1
    return {
        "source_type": "navsat",
        "bag_t_ns": int(bag_t_ns),
        "i_tow_ms": int(msg.i_tow),
        "num_svs": int(msg.num_svs),
        "used_svs": used,
        "diff_corr_svs": diff_corr,
        "rtcm_svs": rtcm_used,
        "mean_cno_used_dbhz": float(sum(cnos) / len(cnos)) if cnos else None,
    }


def _extract_rxmrtcm_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    return {
        "source_type": "rxmrtcm",
        "bag_t_ns": int(bag_t_ns),
        "crc_failed": bool(int(msg.flags) & RXMRTCM_FLAGS_CRC_FAILED),
        "ref_station": int(msg.ref_station),
        "msg_type": int(msg.msg_type),
    }


def _extract_monhw_record(msg: Any, bag_t_ns: int) -> dict[str, Any]:
    flags = int(msg.flags)
    return {
        "source_type": "monhw",
        "bag_t_ns": int(bag_t_ns),
        "a_status": int(msg.a_status),
        "a_power": int(msg.a_power),
        "jamming_state": (flags & MONHW_JAMMING_MASK) >> 2,
        "jam_ind": int(msg.jam_ind),
        "noise_per_ms": int(msg.noise_per_ms),
        "agc_cnt": int(msg.agc_cnt),
    }


def ingest_gnss_from_bag(
    bag_path: Path,
    *,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Read and deserialize GNSS/RTK standard and u-blox messages from a ROS 2 SQLite bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message

    resolved = Path(bag_path).expanduser().resolve(strict=True)
    storage_uri = resolved.parent if resolved.is_file() else resolved
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(storage_uri), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    bag_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    topic_map = resolve_gnss_topics(config)
    topic_to_key: dict[str, str] = {}
    for key, topic in topic_map.items():
        if topic in bag_types:
            topic_to_key[topic] = key

    if topic_to_key:
        reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(topic_to_key)))

    msg_classes: dict[str, Any] = {}
    missing_message_types: dict[str, str] = {}
    for topic, key in topic_to_key.items():
        cls = _safe_get_message(bag_types[topic])
        if cls is None:
            missing_message_types[topic] = bag_types[topic]
        else:
            msg_classes[topic] = cls

    streams: dict[str, list[dict[str, Any]]] = {key: [] for key in DEFAULT_GNSS_TOPICS}
    raw_counts: dict[str, int] = {key: 0 for key in DEFAULT_GNSS_TOPICS}
    deserialization_errors: dict[str, int] = {}

    if msg_classes:
        while reader.has_next():
            topic, raw, bag_t_ns = reader.read_next()
            cls = msg_classes.get(topic)
            if cls is None:
                continue
            key = topic_to_key[topic]
            raw_counts[key] += 1
            try:
                msg = deserialize_message(raw, cls)
            except Exception:
                deserialization_errors[topic] = deserialization_errors.get(topic, 0) + 1
                continue
            if key == "fix":
                streams[key].append(_extract_fix_record(msg, bag_t_ns))
            elif key == "fix_velocity":
                streams[key].append(_extract_velocity_record(msg, bag_t_ns))
            elif key == "navheading":
                streams[key].append(_extract_navheading_record(msg, bag_t_ns))
            elif key == "navpvt":
                streams[key].append(_extract_navpvt_record(msg, bag_t_ns))
            elif key == "navrelposned":
                streams[key].append(_extract_navrelposned_record(msg, bag_t_ns))
            elif key == "navstatus":
                streams[key].append(_extract_navstatus_record(msg, bag_t_ns))
            elif key == "navsat":
                streams[key].append(_extract_navsat_record(msg, bag_t_ns))
            elif key == "rxmrtcm":
                streams[key].append(_extract_rxmrtcm_record(msg, bag_t_ns))
            elif key == "monhw":
                streams[key].append(_extract_monhw_record(msg, bag_t_ns))
            elif key == "navsvin":
                streams[key].append({
                    "bag_t_ns": int(bag_t_ns),
                    "i_tow_ms": int(msg.i_tow),
                    "dur_s": int(msg.dur),
                    "mean_acc_m": float(msg.mean_acc) * 1e-4,
                    "obs": int(msg.obs),
                    "valid": bool(msg.valid),
                    "active": bool(msg.active),
                })
            elif key == "navclock":
                streams[key].append({
                    "bag_t_ns": int(bag_t_ns),
                    "i_tow_ms": int(msg.i_tow),
                    "t_acc_ns": int(msg.t_acc),
                })
            else:
                streams[key].append({"bag_t_ns": int(bag_t_ns)})

    return {
        "topic_map": topic_map,
        "available_topics": sorted(topic_to_key.keys()),
        "missing_message_types": missing_message_types,
        "deserialization_errors": deserialization_errors,
        "raw_counts": raw_counts,
        "streams": streams,
    }


def _find_nearest_unused(
    records: list[dict[str, Any]],
    used: set[int],
    target_t_ns: int,
    max_delta_ns: int,
    *,
    time_key: str = "bag_t_ns",
    preferred_i_tow: int | None = None,
) -> tuple[int | None, dict[str, Any] | None]:
    if preferred_i_tow is not None:
        best_i: int | None = None
        best_dt = max_delta_ns * 4 + 1
        for idx, rec in enumerate(records):
            if idx in used:
                continue
            if rec.get("i_tow_ms") == preferred_i_tow:
                dt = abs(int(rec[time_key]) - target_t_ns)
                if dt < best_dt:
                    best_dt = dt
                    best_i = idx
        if best_i is not None:
            return best_i, records[best_i]

    best_idx: int | None = None
    best_dt = max_delta_ns + 1
    for idx, rec in enumerate(records):
        if idx in used:
            continue
        t_val = rec.get(time_key)
        if t_val is None:
            continue
        dt = abs(int(t_val) - target_t_ns)
        if dt <= max_delta_ns and dt < best_dt:
            best_dt = dt
            best_idx = idx
    if best_idx is None:
        return None, None
    return best_idx, records[best_idx]


def _nearest_read_only(records: list[dict[str, Any]], bag_t_ns: int, max_delta_ns: int) -> dict[str, Any] | None:
    if not records:
        return None
    stamps = [int(r["bag_t_ns"]) for r in records]
    pos = bisect.bisect_left(stamps, bag_t_ns)
    best: dict[str, Any] | None = None
    best_dt = max_delta_ns + 1
    for probe in (pos - 1, pos):
        if 0 <= probe < len(records):
            dt = abs(int(records[probe]["bag_t_ns"]) - bag_t_ns)
            if dt <= max_delta_ns and dt < best_dt:
                best_dt = dt
                best = records[probe]
    return best


def _reconcile_clock_offset(
    fix_list: list[dict[str, Any]],
    pvt_list: list[dict[str, Any]],
    qcfg: dict[str, Any],
    reference_time_range_ns: tuple[int, int] | None,
) -> dict[str, Any]:
    """Detect systematic ROS-vs-bag clock offset and compute safe epoch clock mapping."""
    diffs: list[int] = []
    for rec in fix_list:
        diffs.append(int(rec["bag_t_ns"]) - int(rec["header_ns"]))
    if not diffs:
        for rec in pvt_list:
            if rec.get("utc_t_ns") is not None:
                diffs.append(int(rec["bag_t_ns"]) - int(rec["utc_t_ns"]))

    if not diffs:
        return {
            "clock_offset_ns": 0,
            "clock_offset_s": 0.0,
            "clock_offset_applied": False,
            "median_bag_minus_hdr_s": None,
            "mad_bag_minus_hdr_s": None,
            "warning": None,
        }

    arr = np.asarray(diffs, dtype=np.int64)
    med_ns = int(np.median(arr))
    mad_ns = int(np.median(np.abs(arr - med_ns)))
    med_s = med_ns / 1e9
    mad_s = mad_ns / 1e9
    max_skew_ns = int(round(float(qcfg["max_clock_skew_s"]) * 1e9))

    applied = False
    offset_ns = 0
    warning: str | None = None
    if abs(med_ns) > max_skew_ns and mad_ns <= 150_000_000:
        # Check if header stamps already overlap reference_time_range_ns while shifted ones do not
        header_overlaps = False
        if reference_time_range_ns is not None:
            r0, r1 = int(reference_time_range_ns[0]), int(reference_time_range_ns[1])
            hdr_stamps = [int(r["header_ns"]) for r in fix_list] or [
                int(r["utc_t_ns"]) for r in pvt_list if r.get("utc_t_ns") is not None
            ]
            if hdr_stamps and any(r0 <= t <= r1 for t in hdr_stamps):
                header_overlaps = True
        if not header_overlaps:
            applied = True
            offset_ns = med_ns
            warning = (
                f"Systematic clock offset ({med_s:+.3f} s, MAD {mad_s:.3f} s) detected between GNSS headers "
                f"and rosbag receive timestamps; shifted GNSS epochs by {offset_ns / 1e9:+.3f} s to align with odom."
            )
    return {
        "clock_offset_ns": int(offset_ns),
        "clock_offset_s": float(offset_ns / 1e9),
        "clock_offset_applied": applied,
        "median_bag_minus_hdr_s": float(med_s),
        "mad_bag_minus_hdr_s": float(mad_s),
        "median_raw_diff_ns": int(med_ns),
        "warning": warning,
    }


def _fuse_single_solution_epochs(
    streams: dict[str, list[dict[str, Any]]],
    clock_info: dict[str, Any],
    qcfg: dict[str, Any],
) -> tuple[list[dict[str, Any]], dict[str, int]]:
    """Fuse receiver-derived topics into one record per navigation epoch."""
    fix_list = sorted(streams.get("fix", []), key=lambda r: (r["bag_t_ns"], r["header_ns"]))
    pvt_list = sorted(streams.get("navpvt", []), key=lambda r: r["bag_t_ns"])
    vel_list = sorted(streams.get("fix_velocity", []), key=lambda r: (r["bag_t_ns"], r["header_ns"]))
    rel_list = sorted(streams.get("navrelposned", []), key=lambda r: r["bag_t_ns"])
    stat_list = sorted(streams.get("navstatus", []), key=lambda r: r["bag_t_ns"])
    sat_list = sorted(streams.get("navsat", []), key=lambda r: r["bag_t_ns"])
    head_list = sorted(streams.get("navheading", []), key=lambda r: (r["bag_t_ns"], r["header_ns"]))
    hw_list = sorted(streams.get("monhw", []), key=lambda r: r["bag_t_ns"])
    rtcm_list = sorted(streams.get("rxmrtcm", []), key=lambda r: r["bag_t_ns"])

    used_pvt: set[int] = set()
    used_vel: set[int] = set()
    used_rel: set[int] = set()
    used_stat: set[int] = set()
    used_sat: set[int] = set()
    used_head: set[int] = set()

    clock_shift = int(clock_info["clock_offset_ns"])
    med_raw_diff_ns = clock_info.get("median_raw_diff_ns")
    jitter_limit_ns = int(round(float(qcfg["max_timestamp_jitter_s"]) * 1e9))

    fused: list[dict[str, Any]] = []
    paired_fix_pvt = 0
    matched_tol_ns = 90_000_000

    for fix in fix_list:
        fix_bag = int(fix["bag_t_ns"])
        fix_hdr = int(fix["header_ns"])
        # Prefer UTC match to NavPVT if within 20 ms, else bag receive time with position consistency
        pvt_idx: int | None = None
        pvt: dict[str, Any] | None = None
        best_score = 1e18
        for idx, cand in enumerate(pvt_list):
            if idx in used_pvt:
                continue
            utc = cand.get("utc_t_ns")
            dt_utc = abs(int(utc) - fix_hdr) if utc is not None else None
            dt_bag = abs(int(cand["bag_t_ns"]) - fix_bag)
            coord_ok = (
                abs(cand["lat_deg"] - fix["lat_deg"]) <= 5e-5
                and abs(cand["lon_deg"] - fix["lon_deg"]) <= 5e-5
            ) if all(math.isfinite(v) for v in (cand["lat_deg"], cand["lon_deg"], fix["lat_deg"], fix["lon_deg"])) else (dt_bag <= 30_000_000)
            if dt_utc is not None and dt_utc <= 20_000_000 and coord_ok:
                score = dt_utc
            elif dt_bag <= matched_tol_ns and coord_ok:
                score = 100_000_000 + dt_bag
            else:
                continue
            if score < best_score:
                best_score = score
                pvt_idx = idx
                pvt = cand
        if pvt_idx is not None:
            used_pvt.add(pvt_idx)
            paired_fix_pvt += 1

        i_tow = pvt["i_tow_ms"] if pvt is not None else None
        v_idx, vel = _find_nearest_unused(vel_list, used_vel, fix_hdr, 20_000_000, time_key="header_ns")
        if vel is None:
            v_idx, vel = _find_nearest_unused(vel_list, used_vel, fix_bag, matched_tol_ns)
        if v_idx is not None:
            used_vel.add(v_idx)

        rel_idx, rel = _find_nearest_unused(rel_list, used_rel, fix_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if rel_idx is not None:
            used_rel.add(rel_idx)
        st_idx, st = _find_nearest_unused(stat_list, used_stat, fix_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if st_idx is not None:
            used_stat.add(st_idx)
        sat_idx, sat = _find_nearest_unused(sat_list, used_sat, fix_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if sat_idx is not None:
            used_sat.add(sat_idx)

        head_target = int(rel["bag_t_ns"]) if rel is not None else fix_bag
        h_idx, head = _find_nearest_unused(head_list, used_head, head_target, matched_tol_ns)
        if h_idx is not None:
            used_head.add(h_idx)

        hw = _nearest_read_only(hw_list, fix_bag, 2_000_000_000)
        rtcm = _nearest_read_only(rtcm_list, fix_bag, int(round(float(qcfg["min_valid_rtcm_window_s"]) * 1e9)))

        ts_mismatch = False
        if med_raw_diff_ns is not None:
            skew_dev = abs((fix_bag - fix_hdr) - int(med_raw_diff_ns))
            if skew_dev > jitter_limit_ns:
                ts_mismatch = True

        fused.append({
            "timestamp_ns": fix_hdr + clock_shift,
            "raw_header_ns": fix_hdr,
            "bag_t_ns": fix_bag,
            "timestamp_mismatch": ts_mismatch,
            "fix": fix,
            "navpvt": pvt,
            "fix_velocity": vel,
            "navrelposned": rel,
            "navstatus": st,
            "navsat": sat,
            "navheading": head,
            "monhw": hw,
            "rxmrtcm": rtcm,
        })

    # Also ingest any remaining NavPVT messages when /fix was absent or missed
    for idx, pvt in enumerate(pvt_list):
        if idx in used_pvt:
            continue
        pvt_bag = int(pvt["bag_t_ns"])
        i_tow = pvt["i_tow_ms"]
        rel_idx, rel = _find_nearest_unused(rel_list, used_rel, pvt_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if rel_idx is not None:
            used_rel.add(rel_idx)
        st_idx, st = _find_nearest_unused(stat_list, used_stat, pvt_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if st_idx is not None:
            used_stat.add(st_idx)
        sat_idx, sat = _find_nearest_unused(sat_list, used_sat, pvt_bag, matched_tol_ns, preferred_i_tow=i_tow)
        if sat_idx is not None:
            used_sat.add(sat_idx)
        v_idx, vel = _find_nearest_unused(vel_list, used_vel, pvt_bag, matched_tol_ns)
        if v_idx is not None:
            used_vel.add(v_idx)
        head_target = int(rel["bag_t_ns"]) if rel is not None else pvt_bag
        h_idx, head = _find_nearest_unused(head_list, used_head, head_target, matched_tol_ns)
        if h_idx is not None:
            used_head.add(h_idx)

        utc = pvt.get("utc_t_ns")
        ts_mismatch = False
        if utc is not None:
            ts_ns = int(utc) + clock_shift
            if med_raw_diff_ns is not None and abs((pvt_bag - int(utc)) - int(med_raw_diff_ns)) > jitter_limit_ns:
                ts_mismatch = True
        else:
            ts_ns = pvt_bag

        fused.append({
            "timestamp_ns": ts_ns,
            "raw_header_ns": utc,
            "bag_t_ns": pvt_bag,
            "timestamp_mismatch": ts_mismatch,
            "fix": None,
            "navpvt": pvt,
            "fix_velocity": vel,
            "navrelposned": rel,
            "navstatus": st,
            "navsat": sat,
            "navheading": head,
            "monhw": _nearest_read_only(hw_list, pvt_bag, 2_000_000_000),
            "rxmrtcm": _nearest_read_only(rtcm_list, pvt_bag, int(round(float(qcfg["min_valid_rtcm_window_s"]) * 1e9))),
        })

    fused.sort(key=lambda ep: (int(ep["timestamp_ns"]), int(ep["bag_t_ns"])))
    dedup_stats = {
        "navsatfix_count": len(fix_list),
        "navpvt_count": len(pvt_list),
        "fix_velocity_count": len(vel_list),
        "navrelposned_count": len(rel_list),
        "paired_fix_pvt_same_solution": paired_fix_pvt,
        "unique_fused_epochs": len(fused),
    }
    return fused, dedup_stats


def _evaluate_epoch_heading(epoch: dict[str, Any], qcfg: dict[str, Any]) -> tuple[float | None, float | None, str | None, str | None]:
    """Validate optional vehicle heading ONLY when true heading observability exists."""
    max_head_acc = float(qcfg["max_heading_acc_deg"])
    min_bl = float(qcfg["min_moving_baseline_m"])
    max_bl = float(qcfg["max_moving_baseline_m"])

    rel = epoch.get("navrelposned")
    if rel is not None:
        if (
            rel["gnss_fix_ok"]
            and rel["rel_pos_valid"]
            and rel["is_moving"]
            and rel["rel_pos_head_valid"]
            and not rel["ref_pos_miss"]
            and not rel["ref_obs_miss"]
            and rel["carr_soln"] in (RELPOS_CARR_FIXED, RELPOS_CARR_FLOAT)
            and min_bl <= float(rel["rel_pos_length_m"]) <= max_bl
            and math.isfinite(float(rel["rel_pos_heading_deg"]))
            and 0.0 < float(rel["acc_heading_deg"]) <= max_head_acc
        ):
            return (
                float(rel["rel_pos_heading_deg"]),
                float(rel["acc_heading_deg"]),
                "navrelposned_moving_baseline",
                None,
            )

    pvt = epoch.get("navpvt")
    if pvt is not None and pvt.get("head_veh_valid"):
        acc_deg = float(pvt["head_acc_deg"])
        if math.isfinite(float(pvt["head_veh_deg"])) and 0.0 < acc_deg <= max_head_acc:
            return (
                float(pvt["head_veh_deg"]),
                acc_deg,
                "navpvt_head_veh",
                None,
            )

    head = epoch.get("navheading")
    if head is not None:
        if rel is not None and not rel["is_moving"]:
            return None, None, None, "navheading_fixed_base_baseline_not_vehicle_heading"
        if not bool(qcfg.get("allow_standalone_navheading", False)):
            return None, None, None, "navheading_unverified_without_moving_baseline_flags"
        if head["orientation_cov_valid"] and head["yaw_std_deg"] is not None and head["yaw_std_deg"] <= max_head_acc:
            heading_cw_north = _wrap_deg_0_360(90.0 - math.degrees(head["yaw_rad"]))
            return heading_cw_north, float(head["yaw_std_deg"]), "navheading_imu_configured", None

    if rel is not None and not rel["is_moving"]:
        return None, None, None, "static_base_relposned_is_not_vehicle_heading"
    if pvt is not None:
        return None, None, None, "cog_only_not_vehicle_heading"
    return None, None, None, "no_heading_sensor"


def assess_gnss_observations(
    raw_gnss: dict[str, Any],
    *,
    config: dict[str, Any] | None = None,
    time_window_ns: tuple[int, int] | None = None,
    reference_time_range_ns: tuple[int, int] | None = None,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """Assess ingested GNSS/RTK messages and classify epochs into quality tiers."""
    gnss_cfg = dict((config or {}).get("gnss") or {})
    qcfg = {**DEFAULT_GNSS_QUALITY_CONFIG, **(gnss_cfg.get("quality") or {})}
    streams = raw_gnss.get("streams") or {}

    fix_list = streams.get("fix", [])
    pvt_list = streams.get("navpvt", [])
    clock_info = _reconcile_clock_offset(fix_list, pvt_list, qcfg, reference_time_range_ns)
    fused_all, dedup_stats = _fuse_single_solution_epochs(streams, clock_info, qcfg)

    if time_window_ns is not None:
        w0, w1 = int(time_window_ns[0]), int(time_window_ns[1])
        fused = [ep for ep in fused_all if w0 <= int(ep["timestamp_ns"]) < w1]
    else:
        fused = fused_all

    tier_counts: Counter[str] = Counter()
    rejection_reasons: Counter[str] = Counter()
    heading_rejection_reasons: Counter[str] = Counter()
    assessed_epochs: list[dict[str, Any]] = []

    seen_stamps: set[int] = set()
    last_ts_ns: int | None = None

    for idx, ep in enumerate(fused):
        ts_ns = int(ep["timestamp_ns"])
        fix = ep["fix"]
        pvt = ep["navpvt"]
        vel = ep["fix_velocity"]
        rel = ep["navrelposned"]
        stat = ep["navstatus"]
        sat = ep["navsat"]
        hw = ep["monhw"]
        rtcm = ep["rxmrtcm"]

        lat = float(fix["lat_deg"]) if fix is not None else float(pvt["lat_deg"])
        lon = float(fix["lon_deg"]) if fix is not None else float(pvt["lon_deg"])
        alt = float(fix["alt_m"]) if fix is not None else float(pvt["height_m"])

        h_acc_m: float | None = None
        if pvt is not None and math.isfinite(pvt["h_acc_m"]) and pvt["h_acc_m"] > 0.0:
            h_acc_m = float(pvt["h_acc_m"])
        elif fix is not None and fix["h_acc_m"] is not None:
            h_acc_m = float(fix["h_acc_m"])

        v_acc_m: float | None = None
        if pvt is not None and math.isfinite(pvt["v_acc_m"]) and pvt["v_acc_m"] > 0.0:
            v_acc_m = float(pvt["v_acc_m"])
        elif fix is not None and fix["v_acc_m"] is not None:
            v_acc_m = float(fix["v_acc_m"])

        num_sv = int(pvt["num_sv"]) if pvt is not None else (int(sat["used_svs"]) if sat is not None else None)
        reasons: list[str] = []
        notes: list[str] = []

        if ep["timestamp_mismatch"]:
            reasons.append("timestamp_mismatch")
        if ts_ns in seen_stamps or (last_ts_ns is not None and ts_ns < last_ts_ns):
            reasons.append("non_monotonic_or_duplicate_stamp")
        seen_stamps.add(ts_ns)
        last_ts_ns = max(last_ts_ns, ts_ns) if last_ts_ns is not None else ts_ns

        if not (math.isfinite(lat) and math.isfinite(lon)):
            reasons.append("non_finite_coords")
        elif not (-85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0):
            reasons.append("out_of_range_coords")
        elif abs(lat) < 1e-6 and abs(lon) < 1e-6:
            reasons.append("null_island_coords")

        if fix is not None:
            if fix["negative_covariance"]:
                reasons.append("negative_covariance")
            if fix["status"] == NAVSAT_STATUS_NO_FIX:
                reasons.append("navsatfix_no_fix")
            if not math.isfinite(alt):
                notes.append("altitude_non_finite")

        if pvt is not None:
            if not pvt["gnss_fix_ok"]:
                reasons.append("ubx_navpvt_fix_not_ok")
            if pvt["fix_type"] not in (NAVPVT_FIX_TYPE_2D, NAVPVT_FIX_TYPE_3D, NAVPVT_FIX_TYPE_GNSS_DR):
                reasons.append("ubx_navpvt_invalid_fix_type")

        if stat is not None:
            if not stat["gps_fix_ok"]:
                reasons.append("ubx_navstatus_fix_not_ok")
            if stat["spoof_state"] >= NAVSTATUS_SPOOF_INDICATED:
                reasons.append("spoofing_detected")

        if hw is not None and hw["jamming_state"] >= MONHW_JAMMING_CRITICAL:
            reasons.append("critical_rf_jamming")

        if num_sv is not None and num_sv < int(qcfg["min_satellites"]):
            reasons.append("low_satellite_count")

        if h_acc_m is not None and h_acc_m > float(qcfg["max_standard_h_acc_m"]):
            reasons.append("h_acc_exceeds_standard_limit")

        # Determine carrier-phase / solution tier strictly (NEVER infer rtk_fixed from NavSatFix alone!)
        tier: str
        if reasons:
            tier = "invalid"
        else:
            pvt_carr = pvt["carr_soln"] if pvt is not None else None
            rel_carr = (
                rel["carr_soln"]
                if (rel is not None and rel["gnss_fix_ok"] and rel["rel_pos_valid"] and not rel["is_moving"])
                else None
            )
            # Detect disagreement between NavPVT and stationary-base NavRELPOSNED9
            carr_disagree = (
                pvt_carr is not None
                and rel_carr is not None
                and ((pvt_carr == NAVPVT_CARR_FIXED) != (rel_carr == RELPOS_CARR_FIXED)
                     or (pvt_carr == NAVPVT_CARR_FLOAT) != (rel_carr == RELPOS_CARR_FLOAT))
            )
            is_fixed_ubx = (
                (pvt_carr == NAVPVT_CARR_FIXED or rel_carr == RELPOS_CARR_FIXED)
                and not carr_disagree
            )
            is_float_ubx = (
                (pvt_carr == NAVPVT_CARR_FLOAT or rel_carr == RELPOS_CARR_FLOAT)
                and not is_fixed_ubx
            )
            if carr_disagree:
                notes.append("ubx_carrier_phase_disagreement_downgraded")

            if is_fixed_ubx:
                if h_acc_m is not None and h_acc_m <= float(qcfg["max_rtk_fixed_h_acc_m"]):
                    tier = "rtk_fixed"
                elif h_acc_m is not None and h_acc_m <= float(qcfg["max_rtk_float_h_acc_m"]):
                    tier = "rtk_float"
                    notes.append("rtk_fixed_downgraded_by_h_acc")
                else:
                    tier = "standard_gnss"
                    notes.append("rtk_fixed_downgraded_by_h_acc")
            elif is_float_ubx:
                if h_acc_m is not None and h_acc_m <= float(qcfg["max_rtk_float_h_acc_m"]):
                    tier = "rtk_float"
                else:
                    tier = "standard_gnss"
                    notes.append("rtk_float_downgraded_by_h_acc")
            elif pvt is None and fix is not None:
                if fix["position_covariance_type"] == NAVSAT_COV_UNKNOWN or h_acc_m is None:
                    tier = "unknown"
                    reasons.append("unknown_covariance_without_ubx")
                else:
                    tier = "standard_gnss"
                    notes.append("navsatfix_only_no_ubx_carrier_phase_proof")
            elif h_acc_m is None:
                tier = "unknown"
                reasons.append("missing_horizontal_accuracy")
            else:
                tier = "standard_gnss"

        veh_head_deg, veh_head_unc, veh_head_src, veh_head_rej = _evaluate_epoch_heading(ep, qcfg)
        if veh_head_rej:
            heading_rejection_reasons[veh_head_rej] += 1

        speed_mps = (
            float(pvt["g_speed_mps"])
            if pvt is not None
            else (float(vel["g_speed_mps"]) if vel is not None else None)
        )
        assessed_epochs.append({
            "epoch_index": idx,
            "timestamp_ns": ts_ns,
            "bag_t_ns": int(ep["bag_t_ns"]),
            "i_tow_ms": pvt["i_tow_ms"] if pvt is not None else (rel["i_tow_ms"] if rel is not None else None),
            "lat_deg": lat,
            "lon_deg": lon,
            "alt_m": alt if math.isfinite(alt) else None,
            "h_acc_m": h_acc_m,
            "v_acc_m": v_acc_m,
            "num_sv": num_sv,
            "g_speed_mps": speed_mps,
            "vel_enu_mps": (
                [float(pvt["vel_e_mps"]), float(pvt["vel_n_mps"]), float(pvt["vel_u_mps"])]
                if pvt is not None
                else ([float(vel["vel_e_mps"]), float(vel["vel_n_mps"]), float(vel["vel_u_mps"])] if vel is not None else None)
            ),
            "cog_deg": pvt["cog_deg"] if pvt is not None else None,
            "valid_vehicle_heading_deg_cw_north": veh_head_deg,
            "heading_uncertainty_deg": veh_head_unc,
            "heading_source": veh_head_src,
            "heading_rejection_reason": veh_head_rej,
            "rtcm_recent": bool(rtcm is not None and not rtcm["crc_failed"]),
            "rtcm_crc_failed": bool(rtcm is not None and rtcm["crc_failed"]),
            "tier": tier,
            "accepted": tier in ("rtk_fixed", "rtk_float", "standard_gnss"),
            "rejection_reasons": list(reasons),
            "notes": notes,
        })

    # Pass 2: Detect stale/frozen epochs and kinematic jumps / spikes on currently accepted epochs
    stale_limit = max(2, int(qcfg["stale_repeat_limit"]))
    max_speed = float(qcfg["max_gnss_speed_mps"])
    max_step = float(qcfg["max_jump_step_m"])

    repeat_run: list[int] = []
    prev_key: tuple[int | None, float, float] | None = None
    for idx, ep in enumerate(assessed_epochs):
        if not ep["accepted"]:
            repeat_run = []
            prev_key = None
            continue
        cur_key = (ep["i_tow_ms"], round(ep["lat_deg"], 9), round(ep["lon_deg"], 9))
        moving_claimed = ep["g_speed_mps"] is not None and ep["g_speed_mps"] > 0.25
        same_itow = prev_key is not None and ep["i_tow_ms"] is not None and ep["i_tow_ms"] == prev_key[0]
        same_pos = prev_key is not None and cur_key[1:] == prev_key[1:]
        if same_itow or (same_pos and moving_claimed):
            repeat_run.append(idx)
            if len(repeat_run) >= stale_limit - 1:
                ep["tier"] = "invalid"
                ep["accepted"] = False
                ep["rejection_reasons"].append("stale_repeated_measurement")
        else:
            repeat_run = []
            prev_key = cur_key

    # Spike & discontinuity check across accepted epochs
    valid_idxs = [i for i, ep in enumerate(assessed_epochs) if ep["accepted"]]
    pos_cursor = 0
    while pos_cursor < len(valid_idxs):
        if pos_cursor == 0:
            # Handle outlier at index 0 if index 1 & 2 agree far away
            if len(valid_idxs) >= 3:
                e0 = assessed_epochs[valid_idxs[0]]
                e1 = assessed_epochs[valid_idxs[1]]
                e2 = assessed_epochs[valid_idxs[2]]
                dt01 = max(1e-3, (e1["timestamp_ns"] - e0["timestamp_ns"]) / 1e9)
                dt12 = max(1e-3, (e2["timestamp_ns"] - e1["timestamp_ns"]) / 1e9)
                d01 = _haversine_enu_delta_m(e0["lat_deg"], e0["lon_deg"], e1["lat_deg"], e1["lon_deg"])
                d12 = _haversine_enu_delta_m(e1["lat_deg"], e1["lon_deg"], e2["lat_deg"], e2["lon_deg"])
                lim01 = max_step + max_speed * dt01
                lim12 = max_step + max_speed * dt12
                if d01 > lim01 and d12 <= lim12:
                    e0["tier"] = "invalid"
                    e0["accepted"] = False
                    e0["rejection_reasons"].append("position_jump_spike")
                    valid_idxs.pop(0)
                    continue
            pos_cursor += 1
            continue

        prev_ep = assessed_epochs[valid_idxs[pos_cursor - 1]]
        cur_ep = assessed_epochs[valid_idxs[pos_cursor]]
        dt_s = max(1e-3, (cur_ep["timestamp_ns"] - prev_ep["timestamp_ns"]) / 1e9)
        dist_m = _haversine_enu_delta_m(prev_ep["lat_deg"], prev_ep["lon_deg"], cur_ep["lat_deg"], cur_ep["lon_deg"])
        limit_m = max_step + max_speed * dt_s
        if dist_m > limit_m:
            # Check if this is an isolated spike (next epoch matches prev_ep continuity)
            cur_ep["tier"] = "invalid"
            cur_ep["accepted"] = False
            cur_ep["rejection_reasons"].append("position_jump_outlier")
            valid_idxs.pop(pos_cursor)
            continue
        pos_cursor += 1

    # Tally counts, transitions, outages
    transitions: list[dict[str, Any]] = []
    prev_tier: str | None = None
    for ep in assessed_epochs:
        t = ep["tier"]
        tier_counts[t] += 1
        for r in ep["rejection_reasons"]:
            rejection_reasons[r] += 1
        if prev_tier is not None and t != prev_tier:
            transitions.append({
                "timestamp_ns": int(ep["timestamp_ns"]),
                "from_tier": prev_tier,
                "to_tier": t,
            })
        prev_tier = t

    accepted_epochs = [ep for ep in assessed_epochs if ep["accepted"]]
    outage_gap_ns = int(round(float(qcfg["outage_gap_s"]) * 1e9))
    outages: list[dict[str, Any]] = []
    if len(accepted_epochs) == 0:
        span_t0 = int(reference_time_range_ns[0]) if reference_time_range_ns else (int(fused[0]["timestamp_ns"]) if fused else None)
        span_t1 = int(reference_time_range_ns[1]) if reference_time_range_ns else (int(fused[-1]["timestamp_ns"]) if fused else None)
        if span_t0 is not None and span_t1 is not None and span_t1 > span_t0:
            outages.append({
                "start_ns": span_t0,
                "end_ns": span_t1,
                "duration_s": (span_t1 - span_t0) / 1e9,
                "kind": "no_accepted_gnss",
            })
    else:
        if reference_time_range_ns is not None:
            r0, r1 = int(reference_time_range_ns[0]), int(reference_time_range_ns[1])
            if accepted_epochs[0]["timestamp_ns"] - r0 > outage_gap_ns:
                outages.append({
                    "start_ns": r0,
                    "end_ns": int(accepted_epochs[0]["timestamp_ns"]),
                    "duration_s": (int(accepted_epochs[0]["timestamp_ns"]) - r0) / 1e9,
                    "kind": "survey_start_outage",
                })
        for a, b in zip(accepted_epochs, accepted_epochs[1:]):
            dt_ns = int(b["timestamp_ns"]) - int(a["timestamp_ns"])
            if dt_ns > outage_gap_ns:
                outages.append({
                    "start_ns": int(a["timestamp_ns"]),
                    "end_ns": int(b["timestamp_ns"]),
                    "duration_s": dt_ns / 1e9,
                    "kind": "mid_survey_outage",
                })
        if reference_time_range_ns is not None:
            r0, r1 = int(reference_time_range_ns[0]), int(reference_time_range_ns[1])
            if r1 - accepted_epochs[-1]["timestamp_ns"] > outage_gap_ns:
                outages.append({
                    "start_ns": int(accepted_epochs[-1]["timestamp_ns"]),
                    "end_ns": r1,
                    "duration_s": (r1 - int(accepted_epochs[-1]["timestamp_ns"])) / 1e9,
                    "kind": "survey_end_outage",
                })

    # Availability ratio against reference survey span (or fused span)
    survey_dur_s = 0.0
    if reference_time_range_ns is not None:
        survey_dur_s = max(0.0, (int(reference_time_range_ns[1]) - int(reference_time_range_ns[0])) / 1e9)
    elif len(fused) >= 2:
        survey_dur_s = max(0.0, (int(fused[-1]["timestamp_ns"]) - int(fused[0]["timestamp_ns"])) / 1e9)
    total_outage_s = sum(float(o["duration_s"]) for o in outages)
    availability_fraction = (
        max(0.0, min(1.0, (survey_dur_s - total_outage_s) / survey_dur_s))
        if survey_dur_s > 0.0
        else (1.0 if accepted_epochs else 0.0)
    )

    h_accs = [float(ep["h_acc_m"]) for ep in accepted_epochs if ep["h_acc_m"] is not None]
    rtcm_recs = streams.get("rxmrtcm", [])
    hw_recs = streams.get("monhw", [])
    sat_recs = streams.get("navsat", [])
    svin_recs = streams.get("navsvin", [])
    clock_recs = streams.get("navclock", [])

    total_epochs = len(assessed_epochs)
    accepted_count = len(accepted_epochs)
    rejected_count = total_epochs - accepted_count
    valid_heading_epochs = sum(1 for ep in accepted_epochs if ep["valid_vehicle_heading_deg_cw_north"] is not None)

    if tier_counts["rtk_fixed"] > 0:
        dominant_tier = "rtk_fixed"
    elif tier_counts["rtk_float"] > 0:
        dominant_tier = "rtk_float"
    elif tier_counts["standard_gnss"] > 0:
        dominant_tier = "standard_gnss"
    elif tier_counts["unknown"] > 0:
        dominant_tier = "unknown"
    elif total_epochs == 0:
        dominant_tier = "outage"
    else:
        dominant_tier = "invalid"

    report: dict[str, Any] = {
        "available": accepted_count > 0 or total_epochs > 0,
        "has_usable_fixes": accepted_count > 0,
        "dominant_usable_tier": dominant_tier,
        "topic_map": raw_gnss.get("topic_map", {}),
        "available_topics": raw_gnss.get("available_topics", []),
        "missing_message_types": raw_gnss.get("missing_message_types", {}),
        "deserialization_errors": raw_gnss.get("deserialization_errors", {}),
        "raw_message_counts": raw_gnss.get("raw_counts", {}),
        "single_solution_deduplication": dedup_stats,
        "clock_reconciliation": clock_info,
        "thresholds": qcfg,
        "counts": {
            "total_epochs": total_epochs,
            "accepted_epochs": accepted_count,
            "rejected_epochs": rejected_count,
            "valid_vehicle_heading_epochs": valid_heading_epochs,
            "outage_intervals": len(outages),
        },
        "tier_counts": {tier: int(tier_counts.get(tier, 0)) for tier in QUALITY_TIERS},
        "rejection_reasons": dict(rejection_reasons),
        "heading_rejection_reasons": dict(heading_rejection_reasons),
        "quality_transitions": transitions,
        "outages": outages,
        "total_outage_s": float(total_outage_s),
        "survey_duration_s": float(survey_dur_s),
        "availability_fraction": float(availability_fraction),
        "horizontal_accuracy_m": {
            "min": float(min(h_accs)) if h_accs else None,
            "median": float(np.median(h_accs)) if h_accs else None,
            "max": float(max(h_accs)) if h_accs else None,
        },
        "correction_diagnostics": {
            "rtcm_messages": len(rtcm_recs),
            "rtcm_crc_failed": sum(1 for r in rtcm_recs if r["crc_failed"]),
            "rtcm_msg_types": dict(Counter(r["msg_type"] for r in rtcm_recs)),
            "rtcm_ref_stations": sorted({int(r["ref_station"]) for r in rtcm_recs}),
            "navsat_mean_used_svs": (
                float(np.mean([r["used_svs"] for r in sat_recs])) if sat_recs else None
            ),
            "navsat_mean_rtcm_svs": (
                float(np.mean([r["rtcm_svs"] for r in sat_recs])) if sat_recs else None
            ),
            "monhw_jamming_states": dict(Counter(r["jamming_state"] for r in hw_recs)),
            "monhw_antenna_statuses": dict(Counter(r["a_status"] for r in hw_recs)),
            "navsvin_messages": len(svin_recs),
            "navsvin_last": svin_recs[-1] if svin_recs else None,
            "navclock_messages": len(clock_recs),
            "aidalm_messages": len(streams.get("aidalm", [])),
            "aideph_messages": len(streams.get("aideph", [])),
        },
    }
    return report, assessed_epochs


def analyze_bag_gnss_quality(
    bag_path: Path,
    *,
    config: dict[str, Any] | None = None,
    time_window_ns: tuple[int, int] | None = None,
    reference_time_range_ns: tuple[int, int] | None = None,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """Ingest GNSS/RTK messages from `bag_path` and produce quality report + fused epochs."""
    raw = ingest_gnss_from_bag(bag_path, config=config)
    return assess_gnss_observations(
        raw,
        config=config,
        time_window_ns=time_window_ns,
        reference_time_range_ns=reference_time_range_ns,
    )
