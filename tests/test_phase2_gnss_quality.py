"""Unit and ROS 2 bag tests for GNSS/RTK ingestion, UBX decoding, and quality assessment."""

from __future__ import annotations

import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import geozigzag.phase2_gnss_quality as gq

try:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
    from ublox_msgs.msg import MonHW, NavPVT, NavRELPOSNED9, NavSAT, NavSATSV, NavSTATUS, RxmRTCM
    HAS_ROS2_UBLOX = True
except ImportError:
    HAS_ROS2_UBLOX = False


def _epoch_raw(
    *,
    bag_t_ns: int,
    header_ns: int,
    lat: float = 40.416775,
    lon: float = -3.703790,
    fix_status: int = 0,
    cov_xx: float = 0.01,
    cov_yy: float = 0.01,
    cov_type: int = 2,
    include_pvt: bool = True,
    pvt_carr_soln: int = gq.NAVPVT_CARR_FIXED,
    pvt_fix_ok: bool = True,
    pvt_fix_type: int = 3,
    h_acc_m: float = 0.015,
    num_sv: int = 18,
    i_tow_ms: int = 1000,
    g_speed_mps: float = 0.8,
    cog_deg: float = 90.0,
    relpos: dict | None = None,
    navstatus: dict | None = None,
    monhw: dict | None = None,
    navheading: dict | None = None,
) -> dict:
    raw = {
        "topic_map": gq.DEFAULT_GNSS_TOPICS,
        "available_topics": ["/wildboar2/fix"],
        "missing_message_types": {},
        "deserialization_errors": {},
        "raw_counts": {"fix": 1, "navpvt": 1 if include_pvt else 0},
        "streams": {k: [] for k in gq.DEFAULT_GNSS_TOPICS},
    }
    raw["streams"]["fix"].append({
        "source_type": "fix",
        "header_ns": header_ns,
        "bag_t_ns": bag_t_ns,
        "frame_id": "ublox_rtk_link",
        "status": fix_status,
        "service": 1,
        "lat_deg": lat,
        "lon_deg": lon,
        "alt_m": 650.0,
        "position_covariance_type": cov_type,
        "negative_covariance": cov_xx < 0 or cov_yy < 0,
        "h_acc_m": math.sqrt(max(cov_xx, cov_yy)) if (cov_type > 0 and cov_xx >= 0 and cov_yy >= 0) else None,
        "v_acc_m": 0.03 if cov_type > 0 else None,
    })
    if include_pvt:
        flags = (gq.NAVPVT_FLAGS_GNSS_FIX_OK if pvt_fix_ok else 0) | pvt_carr_soln
        raw["streams"]["navpvt"].append({
            "source_type": "navpvt",
            "bag_t_ns": bag_t_ns,
            "i_tow_ms": i_tow_ms,
            "utc_t_ns": header_ns,
            "valid_time_flags": 7,
            "t_acc_ns": 20,
            "fix_type": pvt_fix_type,
            "flags": flags,
            "flags2": 0,
            "gnss_fix_ok": pvt_fix_ok,
            "diff_soln": bool(pvt_carr_soln),
            "head_veh_valid": False,
            "carr_soln": pvt_carr_soln,
            "num_sv": num_sv,
            "lat_deg": lat,
            "lon_deg": lon,
            "height_m": 650.0,
            "h_msl_m": 600.0,
            "h_acc_m": h_acc_m,
            "v_acc_m": h_acc_m * 1.5,
            "vel_e_mps": g_speed_mps,
            "vel_n_mps": 0.0,
            "vel_u_mps": 0.0,
            "g_speed_mps": g_speed_mps,
            "cog_deg": cog_deg,
            "head_veh_deg": 0.0,
            "s_acc_mps": 0.05,
            "head_acc_deg": 1.0,
            "p_dop": 1.1,
        })
    if relpos is not None:
        raw["streams"]["navrelposned"].append({"source_type": "navrelposned", "bag_t_ns": bag_t_ns, **relpos})
    if navstatus is not None:
        raw["streams"]["navstatus"].append({"source_type": "navstatus", "bag_t_ns": bag_t_ns, **navstatus})
    if monhw is not None:
        raw["streams"]["monhw"].append({"source_type": "monhw", "bag_t_ns": bag_t_ns, **monhw})
    if navheading is not None:
        raw["streams"]["navheading"].append({"source_type": "navheading", "bag_t_ns": bag_t_ns, "header_ns": header_ns, **navheading})
    return raw


class GnssQualityUnitTests(unittest.TestCase):
    def test_tier_classification_and_never_infer_rtk_fixed_from_navsatfix_alone(self) -> None:
        t0 = 1_700_000_000_000_000_000
        # 1. Valid RTK fixed with UBX carrier-phase fixed
        raw1 = _epoch_raw(bag_t_ns=t0, header_ns=t0, fix_status=2, pvt_carr_soln=gq.NAVPVT_CARR_FIXED, h_acc_m=0.015)
        rep1, eps1 = gq.assess_gnss_observations(raw1)
        self.assertEqual(eps1[0]["tier"], "rtk_fixed")
        self.assertEqual(rep1["dominant_usable_tier"], "rtk_fixed")

        # 2. NavSatFix STATUS_GBAS_FIX WITHOUT NavPVT/NavRELPOSNED -> MUST NOT classify as rtk_fixed
        raw2 = _epoch_raw(
            bag_t_ns=t0, header_ns=t0, fix_status=2, cov_xx=0.01, cov_yy=0.01, cov_type=2, include_pvt=False
        )
        _, eps2 = gq.assess_gnss_observations(raw2)
        self.assertEqual(eps2[0]["tier"], "standard_gnss")
        self.assertIn("navsatfix_only_no_ubx_carrier_phase_proof", eps2[0]["notes"])

        # 3. RTK float with good accuracy vs float downgraded when hAcc exceeds float threshold
        raw3 = _epoch_raw(bag_t_ns=t0, header_ns=t0, fix_status=0, pvt_carr_soln=gq.NAVPVT_CARR_FLOAT, h_acc_m=0.22)
        _, eps3 = gq.assess_gnss_observations(raw3)
        self.assertEqual(eps3[0]["tier"], "rtk_float")

        raw4 = _epoch_raw(bag_t_ns=t0, header_ns=t0, fix_status=0, pvt_carr_soln=gq.NAVPVT_CARR_FLOAT, h_acc_m=1.40)
        _, eps4 = gq.assess_gnss_observations(raw4)
        self.assertEqual(eps4[0]["tier"], "standard_gnss")
        self.assertIn("rtk_float_downgraded_by_h_acc", eps4[0]["notes"])

        # 4. Unknown covariance without UBX -> unknown
        raw5 = _epoch_raw(bag_t_ns=t0, header_ns=t0, cov_type=0, include_pvt=False)
        _, eps5 = gq.assess_gnss_observations(raw5)
        self.assertEqual(eps5[0]["tier"], "unknown")
        self.assertFalse(eps5[0]["accepted"])

        # 5. Spoofing / critical jamming / null island / fix_not_ok -> invalid
        for label, kw in (
            ("null_island", {"lat": 0.0, "lon": 0.0}),
            ("fix_not_ok", {"pvt_fix_ok": False}),
            ("low_sv", {"num_sv": 2}),
            ("huge_hacc", {"h_acc_m": 15.0}),
            ("spoof", {"navstatus": {"i_tow_ms": 1000, "gps_fix": 3, "gps_fix_ok": True, "diff_soln": True, "diff_corr_avail": True, "spoof_state": 2}}),
            ("jamming", {"monhw": {"a_status": 2, "a_power": 1, "jamming_state": 3, "jam_ind": 240, "noise_per_ms": 99, "agc_cnt": 100}}),
        ):
            r = _epoch_raw(bag_t_ns=t0, header_ns=t0, **kw)
            _, eps_bad = gq.assess_gnss_observations(r)
            self.assertEqual(eps_bad[0]["tier"], "invalid", msg=label)
            self.assertFalse(eps_bad[0]["accepted"], msg=label)

    def test_clock_offset_reconciliation_jitter_stale_spike_and_outage(self) -> None:
        t0 = 1_700_000_000_000_000_000
        host_offset_ns = 3600 * 1_000_000_000  # systematic 1-hour offset between GPS UTC and bag receive time
        raw = {
            "topic_map": gq.DEFAULT_GNSS_TOPICS,
            "available_topics": ["/wildboar2/fix", "/wildboar2/navpvt"],
            "missing_message_types": {},
            "deserialization_errors": {},
            "raw_counts": {},
            "streams": {k: [] for k in gq.DEFAULT_GNSS_TOPICS},
        }
        # Build sequence at 2 Hz across [0..14 s], with outage gap [5..9 s], stale run [10..11.5], spike at 3s, jitter at 2s
        for step in range(29):
            t_s = step * 0.5
            if 5.5 <= t_s <= 8.5:
                continue  # 4s outage gap
            hdr = t0 + int(round(t_s * 1e9))
            bag_t = hdr + host_offset_ns
            lat = 40.4167 + t_s * 1e-5
            lon = -3.7037
            i_tow = 10_000 + step * 500
            if step == 4:  # timestamp jitter mismatch (+8s)
                bag_t += 8_000_000_000
            if step == 6:  # isolated 30m position jump spike
                lat += 3e-4
            if step in (21, 22, 23):  # stale frozen repeated i_tow + identical coords while speed=0.8 m/s
                i_tow = 10_000 + 20 * 500
                lat = 40.4167 + 10.0 * 1e-5

            ep = _epoch_raw(
                bag_t_ns=bag_t,
                header_ns=hdr,
                lat=lat,
                lon=lon,
                fix_status=2,
                pvt_carr_soln=gq.NAVPVT_CARR_FIXED,
                h_acc_m=0.02,
                i_tow_ms=i_tow,
                g_speed_mps=0.8,
            )
            raw["streams"]["fix"].extend(ep["streams"]["fix"])
            raw["streams"]["navpvt"].extend(ep["streams"]["navpvt"])

        ref_range = (t0 + host_offset_ns, t0 + host_offset_ns + 14_000_000_000)
        report, epochs = gq.assess_gnss_observations(raw, reference_time_range_ns=ref_range)
        self.assertTrue(report["clock_reconciliation"]["clock_offset_applied"])
        self.assertAlmostEqual(report["clock_reconciliation"]["clock_offset_s"], 3600.0, places=2)
        self.assertEqual(report["single_solution_deduplication"]["paired_fix_pvt_same_solution"], len(raw["streams"]["fix"]))
        self.assertGreaterEqual(report["rejection_reasons"].get("timestamp_mismatch", 0), 1)
        self.assertGreaterEqual(report["rejection_reasons"].get("position_jump_outlier", 0), 1)
        self.assertGreaterEqual(report["rejection_reasons"].get("stale_repeated_measurement", 0), 2)
        self.assertGreaterEqual(len(report["outages"]), 1)
        self.assertTrue(all(o["duration_s"] > 2.0 for o in report["outages"]))
        self.assertGreater(report["tier_counts"]["rtk_fixed"], 10)
        self.assertGreater(len(report["quality_transitions"]), 0)

    def test_heading_observability_static_base_rejected_moving_baseline_accepted(self) -> None:
        t0 = 1_700_000_000_000_000_000
        # Case A: Static-base NavRELPOSNED (is_moving=False) + navheading + COG -> ALL rejected
        raw_static = _epoch_raw(
            bag_t_ns=t0, header_ns=t0, cog_deg=123.4,
            relpos={
                "i_tow_ms": 1000, "ref_station_id": 0,
                "rel_pos_n_m": 120.0, "rel_pos_e_m": 40.0, "rel_pos_d_m": 0.0,
                "rel_pos_length_m": 126.5, "rel_pos_heading_deg": 18.4,
                "acc_n_m": 0.01, "acc_e_m": 0.01, "acc_d_m": 0.02,
                "acc_length_m": 0.01, "acc_heading_deg": 0.5,
                "flags": gq.RELPOS_FLAGS_GNSS_FIX_OK | gq.RELPOS_FLAGS_REL_POS_VALID | gq.RELPOS_CARR_FIXED,
                "gnss_fix_ok": True, "diff_soln": True, "rel_pos_valid": True,
                "carr_soln": gq.RELPOS_CARR_FIXED, "is_moving": False,
                "ref_pos_miss": False, "ref_obs_miss": False, "rel_pos_head_valid": True,
            },
            navheading={"frame_id": "ublox_rtk_link", "yaw_rad": 0.4, "orientation_cov_valid": True, "yaw_std_deg": 0.5},
        )
        rep_a, eps_a = gq.assess_gnss_observations(raw_static)
        self.assertIsNone(eps_a[0]["valid_vehicle_heading_deg_cw_north"])
        self.assertEqual(eps_a[0]["heading_rejection_reason"], "navheading_fixed_base_baseline_not_vehicle_heading")

        # Case B: Dual-antenna moving baseline (is_moving=True, length=0.68 m, head_valid=True) -> accepted
        raw_moving = _epoch_raw(
            bag_t_ns=t0, header_ns=t0, cog_deg=180.0,  # e.g. robot reversing! COG != heading
            relpos={
                "i_tow_ms": 1000, "ref_station_id": 0,
                "rel_pos_n_m": 0.48, "rel_pos_e_m": 0.48, "rel_pos_d_m": 0.0,
                "rel_pos_length_m": 0.68, "rel_pos_heading_deg": 45.0,
                "acc_n_m": 0.01, "acc_e_m": 0.01, "acc_d_m": 0.02,
                "acc_length_m": 0.01, "acc_heading_deg": 1.1,
                "flags": (
                    gq.RELPOS_FLAGS_GNSS_FIX_OK | gq.RELPOS_FLAGS_REL_POS_VALID | gq.RELPOS_CARR_FIXED
                    | gq.RELPOS_FLAGS_IS_MOVING | gq.RELPOS_FLAGS_REL_POS_HEAD_VALID
                ),
                "gnss_fix_ok": True, "diff_soln": True, "rel_pos_valid": True,
                "carr_soln": gq.RELPOS_CARR_FIXED, "is_moving": True,
                "ref_pos_miss": False, "ref_obs_miss": False, "rel_pos_head_valid": True,
            },
        )
        _, eps_b = gq.assess_gnss_observations(raw_moving)
        self.assertAlmostEqual(eps_b[0]["valid_vehicle_heading_deg_cw_north"], 45.0, places=3)
        self.assertEqual(eps_b[0]["heading_source"], "navrelposned_moving_baseline")

    @unittest.skipUnless(HAS_ROS2_UBLOX, "ROS 2 + ublox_msgs required for bag deserialization test")
    def test_real_rosbag_ubx_cdr_roundtrip_and_missing_ublox_fallback(self) -> None:
        t0 = 1_700_000_000_000_000_000
        with tempfile.TemporaryDirectory() as tmp:
            bag_dir = Path(tmp) / "ubx_bag"
            writer = rosbag2_py.SequentialWriter()
            writer.open(
                rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
            )
            for topic, mtype in (
                ("/wildboar2/fix", "sensor_msgs/msg/NavSatFix"),
                ("/wildboar2/fix_velocity", "geometry_msgs/msg/TwistWithCovarianceStamped"),
                ("/wildboar2/navheading", "sensor_msgs/msg/Imu"),
                ("/wildboar2/navpvt", "ublox_msgs/msg/NavPVT"),
                ("/wildboar2/navrelposned", "ublox_msgs/msg/NavRELPOSNED9"),
                ("/wildboar2/navstate", "ublox_msgs/msg/NavSAT"),
                ("/wildboar2/navstatus", "ublox_msgs/msg/NavSTATUS"),
                ("/wildboar2/rxmrtcm", "ublox_msgs/msg/RxmRTCM"),
                ("/wildboar2/monhw", "ublox_msgs/msg/MonHW"),
            ):
                writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=mtype, serialization_format="cdr"))

            for k in range(4):
                ns = t0 + k * 500_000_000
                st = RosTime(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))
                lat = 40.4167 + k * 1e-5
                lon = -3.7037 + k * 1e-5

                fix = NavSatFix()
                fix.header.stamp = st
                fix.header.frame_id = "ublox_rtk_link"
                fix.status.status = NavSatStatus.STATUS_GBAS_FIX
                fix.status.service = 1
                fix.latitude = lat
                fix.longitude = lon
                fix.altitude = 650.0
                fix.position_covariance = [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0009]
                fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                writer.write("/wildboar2/fix", serialize_message(fix), ns)

                vel = TwistWithCovarianceStamped()
                vel.header.stamp = st
                vel.header.frame_id = "ublox_rtk_link"
                vel.twist.twist.linear.x = 0.6
                vel.twist.twist.linear.y = 0.8
                vel.twist.covariance[0] = 0.0025
                vel.twist.covariance[7] = 0.0025
                writer.write("/wildboar2/fix_velocity", serialize_message(vel), ns)

                pvt = NavPVT()
                pvt.i_tow = 1000 + k * 500
                pvt.year, pvt.month, pvt.day = 2023, 11, 14
                pvt.hour, pvt.min, pvt.sec = 22, 13, 20 + (k // 2)
                pvt.nano = 0 if (k % 2 == 0) else 500_000_000
                pvt.valid = NavPVT.VALID_DATE | NavPVT.VALID_TIME | NavPVT.VALID_FULLY_RESOLVED
                pvt.fix_type = NavPVT.FIX_TYPE_3D
                pvt.flags = NavPVT.FLAGS_GNSS_FIX_OK | NavPVT.FLAGS_DIFF_SOLN | NavPVT.CARRIER_PHASE_FIXED
                pvt.num_sv = 20
                pvt.lat = int(round(lat * 1e7))
                pvt.lon = int(round(lon * 1e7))
                pvt.height = 650_000
                pvt.h_acc = 16
                pvt.v_acc = 24
                pvt.vel_e = 600
                pvt.vel_n = 800
                pvt.g_speed = 1000
                writer.write("/wildboar2/navpvt", serialize_message(pvt), ns)

                rel = NavRELPOSNED9()
                rel.i_tow = pvt.i_tow
                rel.rel_pos_n = 1500
                rel.rel_pos_e = -500
                rel.rel_pos_length = 1581
                rel.acc_n = 150
                rel.acc_e = 150
                rel.flags = NavRELPOSNED9.FLAGS_GNSS_FIX_OK | NavRELPOSNED9.FLAGS_REL_POS_VALID | NavRELPOSNED9.FLAGS_CARR_SOLN_FIXED
                writer.write("/wildboar2/navrelposned", serialize_message(rel), ns)

                nst = NavSTATUS()
                nst.i_tow = pvt.i_tow
                nst.gps_fix = NavSTATUS.GPS_3D_FIX
                nst.flags = NavSTATUS.FLAGS_GPS_FIX_OK | NavSTATUS.FLAGS_DIFF_SOLN
                writer.write("/wildboar2/navstatus", serialize_message(nst), ns)

                nsat = NavSAT()
                nsat.i_tow = pvt.i_tow
                nsat.num_svs = 1
                sv = NavSATSV()
                sv.cno = 42
                sv.flags = NavSATSV.FLAGS_SV_USED | NavSATSV.FLAGS_RTCM_CORR_USED
                nsat.sv = [sv]
                writer.write("/wildboar2/navstate", serialize_message(nsat), ns)

                rtcm = RxmRTCM()
                rtcm.ref_station = 12
                rtcm.msg_type = 1077
                rtcm.flags = 0
                writer.write("/wildboar2/rxmrtcm", serialize_message(rtcm), ns)

                hw = MonHW()
                hw.a_status = MonHW.A_STATUS_OK
                hw.a_power = MonHW.A_POWER_ON
                hw.flags = MonHW.JAMMING_STATE_OK
                writer.write("/wildboar2/monhw", serialize_message(hw), ns)

            del writer

            rep, eps = gq.analyze_bag_gnss_quality(bag_dir)
            self.assertEqual(rep["counts"]["accepted_epochs"], 4)
            self.assertEqual(rep["tier_counts"]["rtk_fixed"], 4)
            self.assertEqual(rep["single_solution_deduplication"]["paired_fix_pvt_same_solution"], 4)
            self.assertEqual(rep["correction_diagnostics"]["rtcm_messages"], 4)
            self.assertAlmostEqual(rep["horizontal_accuracy_m"]["median"], 0.016, places=4)

            # Simulate missing optional ublox_msgs on workstation: must NOT fail
            orig_get_msg = gq._safe_get_message
            with mock.patch.object(
                gq,
                "_safe_get_message",
                side_effect=lambda mtype: None if mtype.startswith("ublox_msgs/") else orig_get_msg(mtype),
            ):
                rep_no_ubx, eps_no_ubx = gq.analyze_bag_gnss_quality(bag_dir)
            self.assertEqual(rep_no_ubx["counts"]["accepted_epochs"], 4)
            self.assertEqual(rep_no_ubx["tier_counts"]["standard_gnss"], 4)
            self.assertEqual(rep_no_ubx["tier_counts"]["rtk_fixed"], 0)
            self.assertIn("/wildboar2/navpvt", rep_no_ubx["missing_message_types"])


if __name__ == "__main__":
    unittest.main()
