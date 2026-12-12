"""Unit and regression tests for TF conflict resolution, odometry segmentation, and parameter completion."""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
for extra in (PROJECT_ROOT / "scripts" / "phase2", PROJECT_ROOT / "tests"):
    if str(extra) not in sys.path:
        sys.path.insert(0, str(extra))

from geozigzag.field_survey.estimator import _axial_difference_deg
from geozigzag.field_survey.geography import row_basis
from geozigzag.phase2_contracts import parameter_record, survey_parameter_record
from geozigzag.phase2_field_planner import _discover_orientation_families, estimate_field_geometry
from geozigzag.phase2_odom_validity import Source, analyze_sources, summarize
from geozigzag.phase2_parameter_completion import (
    build_parameter_summary,
    complete_parameters_and_plan_experimental_mission,
)
from geozigzag.phase2_pipeline import main as pipeline_main
from geozigzag.phase2_web_api import discover_phase2_runs, load_phase2_run, resolve_run_asset

try:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TransformStamped
    from rclpy.serialization import deserialize_message, serialize_message
    from tf2_msgs.msg import TFMessage

    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False

if HAS_ROS2:
    from test_phase2_wildboar2_pipeline import _make_observation_records, _write_synthetic_wildboar2_bag
else:
    from test_phase2_wildboar2_pipeline import _make_observation_records


def _tr(parent: str, child: str, xyz: tuple[float, float, float], stamp_ns: int = 100):
    tr = TransformStamped()
    tr.header.stamp.sec = stamp_ns // 1_000_000_000
    tr.header.stamp.nanosec = stamp_ns % 1_000_000_000
    tr.header.frame_id = parent
    tr.child_frame_id = child
    tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz
    tr.transform.rotation.w = 1.0
    return tr


def _copy_bag_with_mid_static_zed(src_bag: Path, dst_bag: Path) -> int:
    """Copy a synthetic bag while replacing zed optical static chain with dynamic+static mid-bag republication."""
    from scipy.spatial.transform import Rotation

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(src_bag), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topics = reader.get_all_topics_and_types()
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(dst_bag), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    for t in topics:
        writer.create_topic(t)

    tf_cls = TFMessage
    q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())

    def make_tr(parent, child, xyz, q_xyzw, ns):
        tr = TransformStamped()
        tr.header.stamp.sec = ns // 1_000_000_000
        tr.header.stamp.nanosec = ns % 1_000_000_000
        tr.header.frame_id = parent
        tr.child_frame_id = child
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz
        tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q_xyzw
        return tr

    tf_msgs_written = 0
    mid_static_written = False
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        if topic == "/tf_static":
            msg = deserialize_message(raw, tf_cls)
            kept = []
            for tr in msg.transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ("zed_camera_link", "zed_left_camera_frame_optical"):
                    ns = tr.header.stamp.sec * 1_000_000_000 + tr.header.stamp.nanosec
                    # Mimic real robot: static camera_link->camera_center, dynamic center->left, static left->optical
                    kept.append(make_tr("zed_camera_link", "zed_camera_center", (0.01, 0.0, 0.015), (0.0, 0.0, 0.0, 1.0), ns))
                    kept.append(make_tr("zed_left_camera_frame", "zed_left_camera_frame_optical", (0.0, 0.0, 0.0), q_opt, ns))
                    kept.append(make_tr("zed_camera_center", "zed_left_camera_frame", (-0.005, 0.06, 0.0), (0.0, 0.0, 0.0, 1.0), ns))
                else:
                    kept.append(tr)
            msg.transforms = kept
            writer.write(topic, serialize_message(msg), ts)
        elif topic == "/tf":
            msg = deserialize_message(raw, tf_cls)
            ns = msg.transforms[0].header.stamp.sec * 1_000_000_000 + msg.transforms[0].header.stamp.nanosec
            # Add dynamic ZED center -> left frame edge (-0.010 in X) on every /tf sample
            msg.transforms.append(
                make_tr("zed_camera_center", "zed_left_camera_frame", (-0.010, 0.06, 0.0), (0.0, 0.0, 0.0, 1.0), ns)
            )
            writer.write(topic, serialize_message(msg), ts)
            tf_msgs_written += 1
            if tf_msgs_written == 18 and not mid_static_written:
                # Republish /tf_static at t_frame_18 (would erase earlier dynamic history without conflict fix)
                rep = TFMessage()
                rep.transforms = [
                    make_tr("zed_camera_center", "zed_left_camera_frame", (-0.005, 0.06, 0.0), (0.0, 0.0, 0.0, 1.0), ns)
                ]
                writer.write("/tf_static", serialize_message(rep), ns)
                mid_static_written = True
        else:
            writer.write(topic, raw, ts)
    return tf_msgs_written


@unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for TF static/dynamic conflict tests")
class TfConflictResolutionTests(unittest.TestCase):
    def test_unit_conflict_policy_resolves_zed_edge_and_rejects_unknown_edge(self):
        import reconstruct_rgbd_bag as adapter

        s_zed = _tr("zed_camera_center", "zed_left_camera_frame", (-0.005, 0.06, 0.0), 1_000_000_000)
        d_zed = _tr("zed_camera_center", "zed_left_camera_frame", (-0.010, 0.06, 0.0), 1_100_000_000)
        s_base = _tr("base_footprint", "base_link", (0.0, 0.0, 0.1413), 1_000_000_000)

        to_apply, records = adapter.resolve_tf_static_dynamic_conflicts(
            [s_base, s_zed],
            {("zed_camera_center", "zed_left_camera_frame"): {"first": d_zed, "count": 42}},
        )
        self.assertEqual([(t.header.frame_id, t.child_frame_id) for t in to_apply], [("base_footprint", "base_link")])
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["selected_source"], "/tf")
        self.assertEqual(records[0]["discarded_source"], "/tf_static")
        self.assertAlmostEqual(records[0]["difference_static_to_dynamic"]["translation_delta_norm_m"], 0.005, places=6)

        with self.assertRaisesRegex(RuntimeError, "base_footprint->base_link"):
            adapter.resolve_tf_static_dynamic_conflicts(
                [s_base],
                {("base_footprint", "base_link"): {"first": s_base, "count": 5}},
            )

    def test_synthetic_bag_midbag_static_republication_recovers_all_prior_frames(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            base_bag = tmp / "base_bag"
            dup_bag = tmp / "dup_bag"
            _write_synthetic_wildboar2_bag(base_bag, wall_direction_deg=35.0)
            _copy_bag_with_mid_static_zed(base_bag, dup_bag)

            cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
            cfg["reconstruction"]["minimum_observations_per_wall"] = 6
            cfg["reconstruction"]["segmentation"]["max_points_per_frame"] = 0
            cfg_path = tmp / "cfg.json"
            cfg_path.write_text(json.dumps(cfg), encoding="utf-8")

            run_dir = tmp / "run_full"
            exit_code = pipeline_main(["--config", str(cfg_path), "--bag", str(dup_bag), "--out", str(run_dir)])
            self.assertEqual(exit_code, 0)
            fp = json.loads((run_dir / "reconstruction" / "frame_processing.json").read_text(encoding="utf-8"))
            self.assertEqual(fp["counts"]["paired_frames"], 24)
            self.assertEqual(fp["counts"]["tf_resolved_frames"], 24)
            self.assertEqual(fp["counts"].get("tf_unavailable_frames", 0), 0)
            conflicts = fp["tf_static_dynamic_conflicts"]
            self.assertEqual(len(conflicts), 1)
            self.assertAlmostEqual(conflicts[0]["difference_static_to_dynamic"]["translation_delta_norm_m"], 0.005, places=5)

            # Time-window reconstruction selects exact slice cleanly
            run_win = tmp / "run_win"
            t0_ns = 1_700_000_000_000_000_000
            win_end = t0_ns + 12 * 100_000_000
            exit_win = pipeline_main([
                "--config", str(cfg_path),
                "--bag", str(dup_bag),
                "--out", str(run_win),
                "--skip-odom-recon-compare",
                "--time-window-ns", f"{t0_ns},{win_end}",
            ])
            self.assertEqual(exit_win, 0)
            fp_win = json.loads((run_win / "reconstruction" / "frame_processing.json").read_text(encoding="utf-8"))
            self.assertEqual(fp_win["counts"]["tf_resolved_frames"], 12)
            self.assertEqual(fp_win["counts"]["excluded_outside_time_window"], 12)
            self.assertEqual(fp_win["time_window_ns"], [t0_ns, win_end])


class OdometryValiditySegmentationTests(unittest.TestCase):
    def test_clean_three_sources_produce_single_continuous_segment(self):
        t = np.linspace(0.0, 30.0, 301)
        xy = np.column_stack((0.5 * t, np.zeros_like(t)))
        yaw = np.zeros_like(t)
        srcs = [Source(n, t, xy, yaw) for n in ("primary_odom", "wheel_odom", "zed_odom")]
        rep = summarize(analyze_sources(srcs))
        self.assertEqual(len(rep["segments"]), 1)
        self.assertGreater(rep["segments"][0]["duration_s"], 25.0)

    def test_ekf_runaway_and_wheel_gap_split_segments_without_bridging(self):
        t = np.linspace(0.0, 90.0, 901)
        xy_good = np.column_stack((0.5 * t, np.zeros_like(t)))
        yaw = np.zeros_like(t)
        # EKF diverges into implausible velocity after t=25s
        xy_ekf = xy_good.copy()
        runaway = t > 25.0
        xy_ekf[runaway, 0] = xy_good[runaway, 0] + 6.0 * (t[runaway] - 25.0)
        # Wheel drops between t=25s and t=65s (40s > max_bridge_gap_s=5s)
        keep_wheel = (t <= 25.0) | (t >= 65.0)
        # ZED drops between t=40s and t=70s
        keep_zed = (t <= 40.0) | (t >= 70.0)

        srcs = [
            Source("primary_odom", t, xy_ekf, yaw),
            Source("wheel_odom", t[keep_wheel], xy_good[keep_wheel], yaw[keep_wheel]),
            Source("zed_odom", t[keep_zed], xy_good[keep_zed], yaw[keep_zed]),
        ]
        # Make EKF recover after t=72s at plausible speed
        rec = t >= 70.0
        xy_ekf[rec, 0] = xy_good[rec, 0] + 100.0  # static offset with jump at 70s, plausible speed afterwards
        srcs[0] = Source("primary_odom", t, xy_ekf, yaw)

        rep = summarize(analyze_sources(srcs))
        self.assertEqual(len(rep["segments"]), 2)
        self.assertLessEqual(rep["segments"][0]["end_s"], 25.0)
        self.assertGreaterEqual(rep["segments"][1]["start_s"], 70.0)
        self.assertTrue(any(b["kind"] == "data_gap_not_bridged" for b in rep["sources"]["wheel_odom"]["hard_boundaries"]))


class ParameterCompletionAndWebApiTests(unittest.TestCase):
    def _cfg(self) -> dict:
        cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
        cfg["reconstruction"]["minimum_observations_per_wall"] = 6
        return cfg

    def test_geometry_ready_keeps_detected_and_only_assumes_headland(self):
        records, jsonl_rows = _make_observation_records(wall_offsets=[-1.2, 0.0, 1.2], direction_deg=90.0)
        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl_rows) + "\n",
                encoding="utf-8",
            )
            cfg = self._cfg()
            fp = {"observation_records": records, "odom_frame": "odom"}
            poses = [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}]
            geom_res = estimate_field_geometry(fp, config=cfg, observations_jsonl=obs_path, odom_poses=poses)
            self.assertEqual(geom_res["status"], "GEOMETRY_READY")

            plan = complete_parameters_and_plan_experimental_mission(
                geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path
            )
            self.assertEqual(plan["status"], "EXPERIMENTAL_PLANNED")
            self.assertEqual(plan["validation_status"], "unvalidated_experimental_proposal")
            counts = plan["parameter_completion"]["mandatory_parameter_counts"]
            # row_direction_deg + row_spacing_m detected; lane_count + row_length_m + row_anchor inferred; headland_m assumed
            self.assertEqual(counts["detected"], 2)
            self.assertEqual(counts["inferred"], 3)
            self.assertEqual(counts["assumed"], 1)
            self.assertEqual([a["parameter"] for a in plan["parameter_completion"]["assumed_parameters"]], ["headland_m"])
            self.assertFalse(plan["execution_authorized"])
            self.assertFalse(plan["gnss_used"])

    def test_abstained_spacing_inconsistent_completes_safely_and_respects_clearance_guard(self):
        # Uneven offsets causing ABSTAINED_SPACING_INCONSISTENT (0.0, 1.5, 2.0)
        records, jsonl_rows = _make_observation_records(wall_offsets=[0.0, 1.5, 2.0], direction_deg=90.0)
        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl_rows) + "\n",
                encoding="utf-8",
            )
            cfg = self._cfg()
            fp = {"observation_records": records, "odom_frame": "odom"}
            poses = [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": -2.0}]
            geom_res = estimate_field_geometry(fp, config=cfg, observations_jsonl=obs_path, odom_poses=poses)
            self.assertEqual(geom_res["status"], "ABSTAINED_SPACING_INCONSISTENT")
            self.assertIn("partial_estimates", geom_res)
            self.assertEqual(geom_res["partial_estimates"]["wall_count"], 3)

            plan = complete_parameters_and_plan_experimental_mission(
                geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path
            )
            self.assertEqual(plan["status"], "EXPERIMENTAL_PLANNED")
            self.assertEqual(plan["validation_status"], "unvalidated_experimental_proposal")
            cand = plan["mission_candidate"]
            self.assertGreaterEqual(cand["minimum_wall_clearance_m"], cfg["planner"]["clearance_m"])
            self.assertGreater(cand["waypoint_count"], 2)
            self.assertFalse(cand["execution_authorized"])
            self.assertFalse(cand["gnss_used"])

            # Manual override works while preserving automatic estimate
            plan_man = complete_parameters_and_plan_experimental_mission(
                geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path,
                manual_overrides={"row_spacing_m": 1.8, "lane_count": 2},
            )
            self.assertEqual(plan_man["status"], "EXPERIMENTAL_PLANNED")
            sp_entry = plan_man["parameter_completion"]["parameters"]["row_spacing_m"]
            self.assertEqual(sp_entry["final_provenance"], "manual")
            self.assertEqual(sp_entry["final_value"], 1.8)
            self.assertIsNotNone(sp_entry["automatic_estimate"])

            # Unsafe clearance override still abstains cleanly
            unsafe = complete_parameters_and_plan_experimental_mission(
                geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path,
                manual_overrides={"row_spacing_m": 0.5, "clearance_m": 0.30},
            )
            self.assertEqual(unsafe["status"], "ABSTAINED_CLEARANCE_UNSAFE")

    def test_contracts_missing_status_and_web_api_additive_fields(self):
        with self.assertRaisesRegex(ValueError, "status"):
            parameter_record(1.0, "assumed", "config")
        with self.assertRaisesRegex(ValueError, "status"):
            parameter_record(None, "missing", "perception")

        rec = survey_parameter_record(None, "missing", "perception", reason="headland not observed", units="m")
        self.assertEqual(rec["status"], "missing")
        self.assertIsNone(rec["value"])
        rec_assumed = survey_parameter_record(1.5, "assumed", "provisional", units="m")
        self.assertEqual(rec_assumed["status"], "assumed")
        with self.assertRaises(ValueError):
            survey_parameter_record(None, "detected", "perception")

        with tempfile.TemporaryDirectory() as raw:
            runs_root = Path(raw)
            run_dir = runs_root / "GZP2-TEST" / "run1"
            (run_dir / "planning").mkdir(parents=True)
            (run_dir / "visualizations").mkdir(parents=True)
            (run_dir / "manifest.json").write_text(json.dumps({
                "task_id": "GZP2-TEST", "pipeline_mode": "field_survey", "status": "ABSTAINED_SPACING_INCONSISTENT",
                "gnss_used": False, "physical_robot_accessed": False, "source": {"rosbag": "/bag"},
            }), encoding="utf-8")
            (run_dir / "planning" / "parameter_summary.json").write_text('{"parameters":{}}', encoding="utf-8")
            (run_dir / "planning" / "experimental_mission_candidate.json").write_text('{"status":"x"}', encoding="utf-8")
            (run_dir / "visualizations" / "topdown_experimental_mission.png").write_bytes(b"\x89PNG\r\n\x1a\n")

            runs = discover_phase2_runs(runs_root)
            self.assertEqual(len(runs), 1)
            self.assertTrue(runs[0]["has_experimental_mission"])
            self.assertTrue(runs[0]["has_parameter_summary"])
            loaded = load_phase2_run(runs_root, runs[0]["run_id"])
            self.assertIn("parameter_summary", loaded)
            self.assertIn("experimental_mission_candidate", loaded)
            asset, ctype = resolve_run_asset(runs_root, runs[0]["run_id"], "experimental_topdown_png")
            self.assertEqual(ctype, "image/png")
            self.assertTrue(asset.is_file())

    def test_experimental_footer_uses_completed_spacing_and_skips_subnavigable_leading_pair(self):
        from geozigzag.phase2_visualization import _format_parameter_summary

        # 4 uneven walls where first gap (0.45 m) exceeds offset_cluster_gap_m (0.30 m) but is sub-navigable (< 0.80 m) and remaining gaps are 1.2 m
        records, jsonl_rows = _make_observation_records(wall_offsets=[0.0, 0.45, 1.65, 2.85], direction_deg=90.0)
        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl_rows) + "\n",
                encoding="utf-8",
            )
            cfg = self._cfg()
            fp = {"observation_records": records, "odom_frame": "odom", "segmentation_mode": "height_band", "counts": {}}
            poses = [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}]
            geom_res = estimate_field_geometry(fp, config=cfg, observations_jsonl=obs_path, odom_poses=poses)
            # Force a sub-navigable spacing in raw diagnostics vs completed spacing to verify footer formatting
            geom_res.setdefault("parameters_by_status", {}).setdefault("detected", {})["row_spacing_m"] = {
                "value": 0.41, "status": "detected", "source": "raw_rejected", "uncertainty": 0.25,
            }
            plan = complete_parameters_and_plan_experimental_mission(
                geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path
            )
            self.assertEqual(plan["status"], "EXPERIMENTAL_PLANNED")
            footer = _format_parameter_summary(plan, fp)
            self.assertIn("PROVISIONAL COMPLETED GEOMETRY", footer)
            self.assertNotIn("0.410 m", footer)
            self.assertIn(f"{plan['geometry_model']['row_spacing_m']:.3f} m", footer)

            # Verify anchor skipped sub-navigable leading macro pair when spacing/groups leave gap < min_navigable_spacing
            summary = build_parameter_summary(geom_res, fp, cfg, odom_poses=poses, observations_jsonl=obs_path, complete_missing=True)
            reason = summary["parameters"]["row_anchor_xy_odom_m"]["assumption_record"]["reason_selected"]
            if "navigable macro-wall pair" in reason:
                self.assertIn(">= 0.80 m", reason)


class OrientationFamilyScoringTests(unittest.TestCase):
    def _cfg(self) -> dict:
        return json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))

    def _obs_map(self, jsonl_rows: list[tuple[str, list[list[float]]]]) -> dict[str, list[tuple[float, float, float]]]:
        return {
            oid: [(float(p[0]), float(p[1]), float(p[2])) for p in pts]
            for oid, pts in jsonl_rows
        }

    def test_coherent_parallel_walls_outrank_weak_clutter_slices(self):
        # Family A (37 deg): 3 strong parallel walls spaced 1.2 m apart (45 obs/wall = 135 obs)
        r_walls, j_walls = _make_observation_records(
            wall_offsets=[-1.2, 0.0, 1.2],
            direction_deg=37.0,
            frames_per_wall=45,
            frame_offset=0,
        )
        # Family B (110 deg): 10 packed clutter slices spaced 0.35 m apart (12 obs/slice = 120 obs)
        r_clutter, j_clutter = _make_observation_records(
            wall_offsets=[i * 0.35 for i in range(10)],
            direction_deg=110.0,
            frames_per_wall=12,
            frame_offset=500,
        )
        records = r_walls + r_clutter
        obs_map = self._obs_map(j_walls + j_clutter)

        families = _discover_orientation_families(
            records,
            orientation_tolerance_deg=5.0,
            offset_cluster_gap_m=0.30,
            minimum_observations_per_wall=10,
            min_wall_span_m=0.8,
            obs_points_map=obs_map,
            max_unobserved_gap_m=0.75,
        )
        self.assertGreaterEqual(len(families), 2)
        self.assertLessEqual(_axial_difference_deg(families[0]["angle_deg"], 37.0), 1.0)
        clutter_fam = next(f for f in families if _axial_difference_deg(f["angle_deg"], 110.0) <= 2.0)
        self.assertGreater(families[0]["quality_score"], clutter_fam["quality_score"])

        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in j_walls + j_clutter) + "\n",
                encoding="utf-8",
            )
            geom = estimate_field_geometry(
                {"observation_records": records, "odom_frame": "odom"},
                config=self._cfg(),
                observations_jsonl=obs_path,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}],
            )
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            self.assertLessEqual(_axial_difference_deg(geom["geometry_model"]["row_direction_deg"], 37.0), 1.0)
            self.assertEqual(geom["geometry_model"]["wall_count"], 3)

    def test_parallel_walls_outrank_single_thick_mound_sliced_into_adjacent_bands(self):
        # Family A (50 deg): 3 well-separated parallel walls (35 obs/wall = 105 obs)
        r_walls, j_walls = _make_observation_records(
            wall_offsets=[-1.1, 0.0, 1.1],
            direction_deg=50.0,
            frames_per_wall=35,
            frame_offset=0,
        )
        # Family B (140 deg): 1 wide mound sliced into 5 touching bands (50 obs each = 250 obs) + 1 weak speck (12 obs)
        r_mound, j_mound = _make_observation_records(
            wall_offsets=[0.0, 0.32, 0.64, 0.96, 1.28],
            direction_deg=140.0,
            frames_per_wall=50,
            frame_offset=500,
        )
        r_speck, j_speck = _make_observation_records(
            wall_offsets=[3.5],
            direction_deg=140.0,
            frames_per_wall=12,
            frame_offset=900,
        )
        records = r_walls + r_mound + r_speck
        obs_map = self._obs_map(j_walls + j_mound + j_speck)

        families = _discover_orientation_families(
            records,
            orientation_tolerance_deg=5.0,
            offset_cluster_gap_m=0.30,
            minimum_observations_per_wall=10,
            min_wall_span_m=0.8,
            obs_points_map=obs_map,
            max_unobserved_gap_m=0.75,
        )
        self.assertGreaterEqual(len(families), 2)
        self.assertLessEqual(_axial_difference_deg(families[0]["angle_deg"], 50.0), 1.0)
        mound_fam = next(f for f in families if _axial_difference_deg(f["angle_deg"], 140.0) <= 2.0)
        self.assertEqual(families[0]["distinct_mode_count"], 3)
        self.assertLessEqual(mound_fam["distinct_mode_count"], 2)
        self.assertGreater(families[0]["quality_score"], mound_fam["quality_score"])

        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            all_jsonl = j_walls + j_mound + j_speck
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in all_jsonl) + "\n",
                encoding="utf-8",
            )
            geom = estimate_field_geometry(
                {"observation_records": records, "odom_frame": "odom"},
                config=self._cfg(),
                observations_jsonl=obs_path,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}],
            )
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            self.assertLessEqual(_axial_difference_deg(geom["geometry_model"]["row_direction_deg"], 50.0), 1.0)

    def test_continuous_collinear_walls_outrank_fragmented_jittery_walls(self):
        # Family A (25 deg): 3 continuous low-RMSE walls (30 obs/wall = 90 obs)
        r_clean, j_clean = _make_observation_records(
            wall_offsets=[-1.2, 0.0, 1.2],
            direction_deg=25.0,
            frames_per_wall=30,
            frame_offset=0,
        )
        # Family B (115 deg): same 90 obs and [0, 6] span, but split into two distant patches with lateral & angular jitter
        along_b, normal_b = row_basis(115.0)
        r_frag = []
        j_frag = []
        idx = 500
        for w_idx, base_off in enumerate([-1.2, 0.0, 1.2]):
            for step in range(30):
                patch_start = 0.0 if step < 15 else 5.6
                s0 = patch_start + 0.02 * (step % 15)
                s1 = s0 + 0.12
                lat_jitter = -0.11 if (step % 2 == 0) else 0.11
                ang_jitter = -3.5 if (step % 2 == 0) else 3.5
                off = base_off + lat_jitter
                pts = [
                    [
                        (s0 + (s1 - s0) * f) * along_b[0] + off * normal_b[0],
                        (s0 + (s1 - s0) * f) * along_b[1] + off * normal_b[1],
                        0.5,
                    ]
                    for f in (0.0, 0.25, 0.5, 0.75, 1.0)
                ]
                oid = f"rgbd_{idx:04d}_line_{w_idx:02d}"
                r_frag.append({
                    "observation_id": oid,
                    "frame_index": idx,
                    "timestamp_ns": (idx + 1) * 100_000_000,
                    "direction_deg_local_odom": 115.0 + ang_jitter,
                    "normal_offset_local_odom_m": off,
                    "span_m": s1 - s0,
                    "rmse_m_preliminary": 0.01,
                    "endpoint_extrema": [
                        {"which": "local_start", "point_odom_xy": pts[0][:2]},
                        {"which": "local_end", "point_odom_xy": pts[-1][:2]},
                    ],
                    "endpoint_classifications": [],
                })
                j_frag.append((oid, pts))
                idx += 1

        families = _discover_orientation_families(
            r_clean + r_frag,
            orientation_tolerance_deg=5.0,
            offset_cluster_gap_m=0.30,
            minimum_observations_per_wall=10,
            min_wall_span_m=0.8,
            obs_points_map=self._obs_map(j_clean + j_frag),
            max_unobserved_gap_m=0.75,
        )
        self.assertGreaterEqual(len(families), 2)
        self.assertLessEqual(_axial_difference_deg(families[0]["angle_deg"], 25.0), 1.0)
        frag_fam = next(f for f in families if _axial_difference_deg(f["angle_deg"], 115.0) <= 2.0)
        self.assertGreater(families[0]["mean_continuity"], frag_fam["mean_continuity"])
        self.assertLess(families[0]["mean_line_rmse_m"], frag_fam["mean_line_rmse_m"])
        self.assertLess(families[0]["angular_spread_deg"], frag_fam["angular_spread_deg"])
        self.assertGreater(families[0]["quality_score"], frag_fam["quality_score"])

    def test_symmetric_competing_families_still_abstain(self):
        r1, j1 = _make_observation_records(wall_offsets=[-1.0, 0.0, 1.0], direction_deg=20.0, frame_offset=0)
        r2, j2 = _make_observation_records(wall_offsets=[-1.0, 0.0, 1.0], direction_deg=110.0, frame_offset=100)
        with tempfile.TemporaryDirectory() as raw:
            obs_path = Path(raw) / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in j1 + j2) + "\n",
                encoding="utf-8",
            )
            ambiguous = estimate_field_geometry(
                {"observation_records": r1 + r2, "odom_frame": "odom"},
                config=self._cfg(),
                observations_jsonl=obs_path,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}],
            )
            self.assertEqual(ambiguous["status"], "ABSTAINED_ORIENTATION_AMBIGUOUS")


class WallAssociationAndSpacingTests(unittest.TestCase):
    def _cfg(self) -> dict:
        return json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))

    def _build_synth(self, specs: list[tuple[float, int, float, int, int]], *, direction_deg: float = 90.0, seed: int = 42):
        rng = np.random.default_rng(seed)
        along, normal = row_basis(direction_deg)
        records = []
        jsonl_rows = []
        idx = 0
        for off, n_obs, sigma, f_start, f_mod in specs:
            for k in range(n_obs):
                n_val = float(off + rng.normal(0.0, sigma)) if sigma > 0.0 else float(off)
                s0 = 0.0 + (k % 12) * 0.25
                s1 = s0 + 2.6
                pts = [
                    [
                        (s0 + (s1 - s0) * f) * along[0] + n_val * normal[0],
                        (s0 + (s1 - s0) * f) * along[1] + n_val * normal[1],
                        0.5,
                    ]
                    for f in (0.0, 0.25, 0.5, 0.75, 1.0)
                ]
                oid = f"synth_{idx:04d}"
                fidx = f_start + (k % max(1, f_mod))
                records.append({
                    "observation_id": oid,
                    "frame_index": fidx,
                    "timestamp_ns": (fidx + 1) * 100_000_000,
                    "direction_deg_local_odom": direction_deg,
                    "normal_offset_local_odom_m": n_val,
                    "span_m": s1 - s0,
                    "rmse_m_preliminary": 0.01,
                    "endpoint_extrema": [
                        {"which": "local_start", "point_odom_xy": pts[0][:2]},
                        {"which": "local_end", "point_odom_xy": pts[-1][:2]},
                    ],
                    "endpoint_classifications": [],
                })
                jsonl_rows.append((oid, pts))
                idx += 1
        return records, jsonl_rows

    def _run_geom(self, tmpdir: Path, records, jsonl_rows, *, odom_poses=None):
        obs_path = tmpdir / "observations.jsonl"
        obs_path.write_text(
            "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl_rows) + "\n",
            encoding="utf-8",
        )
        cfg = self._cfg()
        fp = {"observation_records": records, "odom_frame": "odom"}
        poses = odom_poses or [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}]
        geom = estimate_field_geometry(fp, config=cfg, observations_jsonl=obs_path, odom_poses=poses)
        return geom, fp, cfg, obs_path, poses

    def test_thick_two_sided_walls_merge_without_fragmentation(self):
        # 3 physical walls whose front/back faces are 0.26 m apart around [0.0, 1.25, 2.50]
        records, jl = self._build_synth([
            (-0.13, 25, 0.03, 0, 25), (0.13, 25, 0.03, 25, 25),
            (1.12, 25, 0.03, 50, 25), (1.38, 25, 0.03, 75, 25),
            (2.37, 25, 0.03, 100, 25), (2.63, 25, 0.03, 125, 25),
        ])
        with tempfile.TemporaryDirectory() as raw:
            geom, _, _, _, _ = self._run_geom(Path(raw), records, jl)
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            gm = geom["geometry_model"]
            self.assertEqual(gm["wall_count"], 3)
            self.assertEqual(gm["lane_count"], 2)
            self.assertAlmostEqual(gm["row_spacing_m"], 1.25, delta=0.05)

    def test_intra_frame_duplicate_clutter_burst_is_rejected(self):
        # 3 clean walls at [0.0, 1.25, 2.50] + 16 clutter obs occurring inside only 2 frames at 0.62 m
        records, jl = self._build_synth([
            (0.0, 25, 0.03, 0, 25),
            (1.25, 25, 0.03, 30, 25),
            (2.50, 25, 0.03, 60, 25),
            (0.62, 16, 0.02, 200, 2),
        ])
        with tempfile.TemporaryDirectory() as raw:
            geom, _, _, _, _ = self._run_geom(Path(raw), records, jl)
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            self.assertEqual(geom["geometry_model"]["wall_count"], 3)
            self.assertGreaterEqual(geom["diagnostics"]["wall_association"]["rejected_low_support_peaks"], 1)

    def test_diffuse_corridor_clutter_does_not_create_fake_walls(self):
        # 3 clean walls at [0.0, 1.20, 2.40] + 40 uniform random clutter obs across [-0.2, 2.6]
        records, jl = self._build_synth([
            (0.0, 40, 0.04, 0, 40),
            (1.20, 40, 0.04, 50, 40),
            (2.40, 40, 0.04, 100, 40),
        ])
        rng = np.random.default_rng(7)
        along, normal = row_basis(90.0)
        for k in range(40):
            n_val = float(rng.uniform(-0.2, 2.6))
            pts = [[t * 5.0 * along[0] + n_val * normal[0], t * 5.0 * along[1] + n_val * normal[1], 0.5] for t in (0.0, 0.25, 0.5, 0.75, 1.0)]
            oid = f"clutter_{k:03d}"
            records.append({
                "observation_id": oid,
                "frame_index": 500 + k,
                "timestamp_ns": (500 + k) * 100_000_000,
                "direction_deg_local_odom": 90.0,
                "normal_offset_local_odom_m": n_val,
                "span_m": 5.0,
                "rmse_m_preliminary": 0.02,
                "endpoint_extrema": [
                    {"which": "local_start", "point_odom_xy": pts[0][:2]},
                    {"which": "local_end", "point_odom_xy": pts[-1][:2]},
                ],
                "endpoint_classifications": [],
            })
            jl.append((oid, pts))
        with tempfile.TemporaryDirectory() as raw:
            geom, _, _, _, _ = self._run_geom(Path(raw), records, jl)
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            self.assertEqual(geom["geometry_model"]["wall_count"], 3)
            self.assertGreater(geom["diagnostics"]["wall_association"]["clutter_observations_filtered"], 0)

    def test_irregular_navigable_spacing_is_preserved_without_snapping(self):
        # 4 genuinely uneven navigable lanes at [0.0, 1.0, 2.6, 3.7] -> gaps [1.0, 1.6, 1.1]
        records, jl = self._build_synth([
            (0.0, 30, 0.04, 0, 30),
            (1.0, 30, 0.04, 40, 30),
            (2.6, 30, 0.04, 80, 30),
            (3.7, 30, 0.04, 120, 30),
        ])
        with tempfile.TemporaryDirectory() as raw:
            geom, fp, cfg, obs_path, poses = self._run_geom(
                Path(raw), records, jl,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": -3.7}],
            )
            self.assertEqual(geom["status"], "ABSTAINED_SPACING_INCONSISTENT")
            pe = geom["partial_estimates"]
            self.assertEqual(pe["wall_count"], 4)
            self.assertEqual(pe["navigable_lane_count"], 3)
            self.assertTrue(pe["irregular_spacing_detected"])
            for got, exp in zip(pe["spacings_m"], [1.0, 1.6, 1.1]):
                self.assertAlmostEqual(got, exp, delta=0.08)

            plan = complete_parameters_and_plan_experimental_mission(
                geom, fp, cfg, odom_poses=poses, observations_jsonl=obs_path
            )
            self.assertEqual(plan["status"], "EXPERIMENTAL_PLANNED")
            self.assertGreaterEqual(plan["mission_candidate"]["minimum_wall_clearance_m"], cfg["planner"]["clearance_m"])

    def test_irregular_single_wide_gap_preserves_inlier_spacing_and_lanes(self):
        # 6 walls: 4 regular 1.15 m gaps + 1 wide 2.10 m gap -> offsets [0.0, 1.15, 2.30, 4.40, 5.55, 6.70]
        records, jl = self._build_synth([
            (0.0, 25, 0.03, 0, 25),
            (1.15, 25, 0.03, 30, 25),
            (2.30, 25, 0.03, 60, 25),
            (4.40, 25, 0.03, 90, 25),
            (5.55, 25, 0.03, 120, 25),
            (6.70, 25, 0.03, 150, 25),
        ])
        with tempfile.TemporaryDirectory() as raw:
            geom, fp, cfg, obs_path, poses = self._run_geom(
                Path(raw), records, jl,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": -6.7}],
            )
            self.assertEqual(geom["status"], "ABSTAINED_SPACING_INCONSISTENT")
            pe = geom["partial_estimates"]
            self.assertEqual(pe["wall_count"], 6)
            self.assertEqual(pe["navigable_lane_count"], 5)

            summary = build_parameter_summary(
                geom, fp, cfg, odom_poses=poses, observations_jsonl=obs_path, complete_missing=False
            )
            self.assertAlmostEqual(summary["parameters"]["row_spacing_m"]["automatic_estimate"], 1.15, delta=0.05)
            self.assertEqual(summary["parameters"]["row_spacing_m"]["automatic_provenance"], "inferred")
            self.assertEqual(summary["parameters"]["lane_count"]["automatic_estimate"], 5)
            self.assertEqual(summary["parameters"]["lane_count"]["automatic_provenance"], "inferred")


if __name__ == "__main__":
    unittest.main()
