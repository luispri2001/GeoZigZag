"""Regression tests for the reusable GeoZigZag Phase 2 pipeline."""

import hashlib
import math
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from geozigzag.phase2_pipeline import (
    _reconstruction_environment,
    _run_interactive_controller,
    build_execution_mission,
    compare_regression_mission,
    derive_pilot_geometry,
    main,
    parameter_record,
    runtime_rotation_anchor,
)


def make_record(frame, offset, *, direction_deg=45.0, endpoint=True):
    theta = math.radians(direction_deg)
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))

    def point(station):
        return [station * along[0] + offset * normal[0],
                station * along[1] + offset * normal[1], 0.4]

    endpoints = [point(2.0), point(3.0)]
    classifications = []
    if endpoint:
        classifications.append({
            "endpoint_class": "physical_endpoint",
            "status": "observed",
            "visibility": "visible",
            "which": "local_start",
            "odom_xyz_m": point(2.0),
            "uncertainty_1sigma_m": 0.02,
        })
    return {
        "observation_id": f"frame-{frame}-offset-{offset}",
        "frame_index": frame,
        "timestamp_ns": frame * 100_000_000,
        "direction_deg_local_odom": direction_deg,
        "normal_offset_local_odom_m": offset,
        "endpoint_extrema": [
            {"point_odom_xy": endpoints[0][:2]},
            {"point_odom_xy": endpoints[1][:2]},
        ],
        "endpoint_classifications": classifications,
    }


def make_geometry_model(
    *,
    bag_pose=(0.0, 0.0, 0.0),
    row_direction_deg=0.0,
    wall_offsets=(1.0, 2.0, 3.0),
    wall_interval=(-1.0, 1.0),
    truth_context=True,
):
    """Build a geometry model with observed wall modes for entry-connection checks."""
    return {
        "source": {"bag_sha256": "a" * 64},
        "parameter_provenance": {
            "row_start_s_m": {"status": "detected"},
            "row_spacing_m": {"status": "detected"},
            "row_direction_deg": {"status": "configured"},
            "lane_offsets_m": {"status": "inferred"},
        },
        "assumptions": {"row_direction_deg_local_odom": row_direction_deg},
        "data_derived": {
            "wall_modes": [
                {
                    "mode_index": index,
                    "offset_m": offset,
                    "robust_observed_s_interval_m": list(wall_interval),
                }
                for index, offset in enumerate(wall_offsets)
            ],
        },
        "planner_request_assumptions": {
            "initial_odom_pose_measured_from_bag": {
                "x_m": bag_pose[0], "y_m": bag_pose[1], "yaw_rad": bag_pose[2],
            },
            "axis_assumption_informed_by_prior_ground_truth_context": truth_context,
        },
    }


def make_route(*, frame_id="odom", waypoints=None):
    return {
        "frame_id": frame_id,
        "row_count": 2,
        "status": "provisional_entry_inclusive_route_not_execution_authorized",
        "waypoints": waypoints if waypoints is not None else [
            {"sequence": 0, "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0,
             "action": "rotate", "phase": "entry_connector"},
            {"sequence": 1, "x_m": 0.0, "y_m": 1.0, "yaw_rad": 0.0,
             "action": "drive", "phase": "row"},
        ],
        "wall_clearances_m": [0.31, 0.32],
        "working_route_within_planner_envelope": True,
        "initial_entry_station_limit_s_m": -0.5,
        "initial_entry_corridor": {
            "from_measured_bag_pose_to_open_headland_approach": True,
            "maximum_station_s_m": -0.6,
        },
    }


def make_preflight(*, live_pose=(0.0, 0.0, 0.0)):
    return {
        "status": "PASS",
        "gates": {
            "quiet": True,
            "odom_frames_are_odom_to_base_link": True,
            "odom_to_base_link_tf_available": True,
        },
        "median_live_pose_odom": {
            "x_m": live_pose[0], "y_m": live_pose[1], "yaw_rad": live_pose[2],
        },
    }


class Phase2PipelineGeometryTests(unittest.TestCase):
    def test_extracts_start_spacing_and_provenance_from_rgbd_ledger(self):
        records = [
            make_record(frame, offset)
            for offset in (-1.0, 0.0, 1.0)
            for frame in range(1, 5)
        ]
        estimate = derive_pilot_geometry(
            {"observation_records": records},
            row_direction_deg=45.0,
            orientation_tolerance_deg=1.0,
            offset_cluster_gap_m=0.25,
            minimum_observations_per_wall=3,
            maximum_pilot_distance_m=0.8,
            support_margin_m=0.1,
        )

        self.assertEqual(len(estimate["wall_modes"]), 3)
        self.assertAlmostEqual(estimate["row_spacing_m"], 1.0)
        self.assertAlmostEqual(estimate["row_start_s_m"], 2.0)
        self.assertEqual(estimate["start_view_count"], 4)
        self.assertEqual(estimate["provenance"]["row_spacing_m"]["status"], "detected")
        self.assertEqual(estimate["provenance"]["row_direction_deg"]["status"], "configured")

    def test_configured_orientation_filters_competing_family(self):
        records = [
            make_record(frame, offset, direction_deg=0.0)
            for offset in (-1.0, 0.0, 1.0)
            for frame in range(1, 5)
        ] + [
            make_record(frame + 20, offset, direction_deg=90.0)
            for offset in (-4.0, 4.0)
            for frame in range(1, 5)
        ]
        estimate = derive_pilot_geometry(
            {"observation_records": records},
            row_direction_deg=0.0,
            orientation_tolerance_deg=1.0,
            offset_cluster_gap_m=0.25,
            minimum_observations_per_wall=3,
            maximum_pilot_distance_m=0.8,
            support_margin_m=0.1,
        )
        self.assertEqual(estimate["selected_observation_count"], 12)
        self.assertEqual(len(estimate["wall_modes"]), 3)
        self.assertAlmostEqual(estimate["row_spacing_m"], 1.0)

    def test_offset_clustering_does_not_chain_across_distinct_walls(self):
        # Three real walls at -1.0, 0.0 and +1.0 m, each with four observations.
        # Three sparse intermediate observations at -0.75, -0.5 and -0.25 m bridge
        # the -1.0 -> 0.0 gap. Single-linkage clustering chains all of them into a
        # single 1.0 m wide mode and reports a 1.5 m spacing; bounded-width
        # clustering must keep the three real walls separate and report 1.0 m.
        records = [
            make_record(frame, offset)
            for offset in (-1.0, 0.0, 1.0)
            for frame in range(1, 5)
        ] + [
            make_record(200 + index, offset, endpoint=False)
            for index, offset in enumerate((-0.75, -0.5, -0.25))
        ]
        estimate = derive_pilot_geometry(
            {"observation_records": records},
            row_direction_deg=45.0,
            orientation_tolerance_deg=1.0,
            offset_cluster_gap_m=0.30,
            minimum_observations_per_wall=3,
            maximum_pilot_distance_m=0.8,
            support_margin_m=0.1,
        )
        offsets = sorted(mode["offset_m"] for mode in estimate["wall_modes"])
        self.assertEqual(len(offsets), 3)
        self.assertAlmostEqual(offsets[0], -1.0, places=6)
        self.assertAlmostEqual(offsets[1], 0.0, places=6)
        self.assertAlmostEqual(offsets[2], 1.0, places=6)
        self.assertAlmostEqual(estimate["row_spacing_m"], 1.0, places=6)

    def test_offset_clustering_keeps_every_mode_within_the_configured_width(self):
        # A single wall observed with a bounded offset spread must stay one mode,
        # and no accepted mode may exceed the configured cluster width.
        records = [
            make_record(frame, offset)
            for offset in (-1.0, 1.0)
            for frame in range(1, 5)
        ] + [
            make_record(50 + index, -1.0 + index * 0.05)
            for index in range(1, 5)
        ]
        estimate = derive_pilot_geometry(
            {"observation_records": records},
            row_direction_deg=45.0,
            orientation_tolerance_deg=1.0,
            offset_cluster_gap_m=0.30,
            minimum_observations_per_wall=3,
            maximum_pilot_distance_m=0.8,
            support_margin_m=0.1,
        )
        self.assertEqual(len(estimate["wall_modes"]), 2)
        for mode in estimate["wall_modes"]:
            self.assertLessEqual(
                abs(mode["offset_m"] - (-1.0)) if mode["offset_m"] < 0 else abs(mode["offset_m"] - 1.0),
                0.30 + 1e-9,
            )
        self.assertAlmostEqual(estimate["row_spacing_m"], 1.975, places=6)

    def test_does_not_infer_start_from_image_or_segmentation_boundaries(self):
        records = [
            make_record(frame, offset, endpoint=False)
            for offset in (-1.0, 0.0, 1.0)
            for frame in range(1, 5)
        ]
        with self.assertRaisesRegex(ValueError, "physical endpoint"):
            derive_pilot_geometry(
                {"observation_records": records},
                row_direction_deg=45.0,
                orientation_tolerance_deg=1.0,
                offset_cluster_gap_m=0.25,
                minimum_observations_per_wall=3,
                maximum_pilot_distance_m=0.8,
                support_margin_m=0.1,
            )

    def test_runtime_rotation_anchor_uses_current_pose_and_stays_bounded(self):
        anchor = runtime_rotation_anchor(
            planned_xy=(1.0, 2.0),
            current_xy=(1.018, 2.0),
            position_tolerance_m=0.02,
            hard_cross_track_bound_m=0.03,
        )
        self.assertEqual(anchor, (1.009, 2.0))

        with self.assertRaisesRegex(ValueError, "outside position tolerance"):
            runtime_rotation_anchor(
                planned_xy=(1.0, 2.0),
                current_xy=(1.021, 2.0),
                position_tolerance_m=0.02,
                hard_cross_track_bound_m=0.03,
            )

    def test_parameter_record_requires_explicit_status(self):
        self.assertEqual(parameter_record(1.0, "detected", "rgbd"), {
            "value": 1.0,
            "status": "detected",
            "source": "rgbd",
        })
        with self.assertRaisesRegex(ValueError, "status"):
            parameter_record(1.0, "assumed", "config")

    def test_mission_export_keeps_provenance_and_safety_limits(self):
        root = Path(__file__).resolve().parents[1]
        config = json.loads((root / "configs/phase2_nominal_mvp.json").read_text())
        route = make_route()
        model = make_geometry_model()
        mission = build_execution_mission(
            route, model, config, preflight=make_preflight(),
        )
        self.assertEqual(mission["status"], "provisional_simulation_only")
        self.assertEqual(mission["execution_limits"]["position_tolerance_m"], 0.02)
        self.assertEqual(mission["execution_limits"]["hard_cross_track_bound_m"], 0.03)
        self.assertEqual(mission["rotation_anchor_policy"], "runtime_midpoint")
        self.assertTrue(mission["entry_gate"]["open_headland_verified"])
        self.assertTrue(mission["geometry_status"]["axis_informed_by_prior_truth_context"])
        self.assertFalse(mission["geometry_status"]["turn_adjustments_from_previous_execution_used"])
        connection = mission["entry_gate"]["entry_connection"]
        self.assertTrue(connection["accepted"])
        self.assertTrue(connection["origin_identity_verified"])
        self.assertEqual(connection["frame_id"], "odom")
        self.assertEqual(connection["entry_position_tolerance_m"], 0.03)
        self.assertEqual(connection["hard_cross_track_bound_m"], 0.03)
        self.assertEqual(connection["clearance_required_m"], 0.30)
        self.assertEqual(
            mission["entry_gate"]["recognition_reference_pose_odom"]["source"],
            "survey_bag_initial_odom",
        )
        self.assertEqual(
            mission["entry_gate"]["reference_pose_odom"]["source"],
            "fresh_no_command_preflight",
        )

    def test_mission_export_refuses_unchecked_wall_clearance(self):
        root = Path(__file__).resolve().parents[1]
        config = json.loads((root / "configs/phase2_nominal_mvp.json").read_text())
        route = make_route()
        route["wall_clearances_m"] = [0.1]
        model = make_geometry_model()
        with self.assertRaisesRegex(ValueError, "crop-wall clearance"):
            build_execution_mission(route, model, config)

    def test_reference_comparison_never_mutates_candidate_route(self):
        candidate = [
            {"sequence": 0, "x_m": 0.0, "y_m": 0.0},
            {"sequence": 1, "x_m": 0.0, "y_m": 1.0},
        ]
        reference = {"waypoints": [
            {"sequence": 0, "x_m": 0.0, "y_m": 0.0},
            {"sequence": 1, "x_m": 0.01, "y_m": 1.0},
        ]}
        before = json.dumps(candidate, sort_keys=True)
        result = compare_regression_mission(candidate, reference)
        self.assertEqual(result["differing_sequences"][0]["sequence"], 1)
        self.assertEqual(json.dumps(candidate, sort_keys=True), before)


class Phase2PipelineEntryConnectionTests(unittest.TestCase):
    """Option B: the recognition pose and the execution start pose are separated."""

    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.config = json.loads((root / "configs/phase2_nominal_mvp.json").read_text())

    def _mission(self, *, bag_pose, live_pose, route=None, model=None, preflight=None):
        return build_execution_mission(
            route if route is not None else make_route(),
            model if model is not None else make_geometry_model(bag_pose=bag_pose),
            self.config,
            preflight=preflight if preflight is not None else make_preflight(live_pose=live_pose),
        )

    def test_accepts_entry_displacements_within_the_entry_tolerance(self):
        for displacement in (0.0, 0.010, 0.020, 0.029):
            with self.subTest(displacement=displacement):
                mission = self._mission(
                    bag_pose=(0.0, 0.0, 0.0),
                    live_pose=(displacement, 0.0, 0.0),
                )
                connection = mission["entry_gate"]["entry_connection"]
                self.assertTrue(connection["accepted"])
                self.assertAlmostEqual(connection["connection_distance_m"], displacement, places=9)
                self.assertLessEqual(connection["connection_distance_m"], 0.03)
                self.assertEqual(mission["status"], "provisional_simulation_only")

    def test_rejects_entry_displacements_beyond_the_entry_tolerance(self):
        with self.assertRaisesRegex(ValueError, "shared Odom origin cannot be verified"):
            self._mission(bag_pose=(0.0, 0.0, 0.0), live_pose=(0.031, 0.0, 0.0))

    def test_accepts_entry_yaw_offsets_within_the_entry_tolerance(self):
        for yaw in (0.0, 0.010, 0.029):
            with self.subTest(yaw=yaw):
                mission = self._mission(
                    bag_pose=(0.0, 0.0, 0.0),
                    live_pose=(0.0, 0.0, yaw),
                )
                connection = mission["entry_gate"]["entry_connection"]
                self.assertTrue(connection["origin_identity_verified"])
                self.assertAlmostEqual(
                    connection["frame_identity_residual_yaw_rad"], yaw, places=9
                )

    def test_rejects_entry_yaw_offsets_beyond_the_entry_tolerance(self):
        with self.assertRaisesRegex(ValueError, "shared Odom origin cannot be verified"):
            self._mission(bag_pose=(0.0, 0.0, 0.0), live_pose=(0.0, 0.0, 0.031))

    def test_rejects_a_route_that_is_not_in_the_odom_frame(self):
        with self.assertRaisesRegex(ValueError, "local-odom"):
            self._mission(
                bag_pose=(0.0, 0.0, 0.0),
                live_pose=(0.0, 0.0, 0.0),
                route=make_route(frame_id="map"),
            )

    def test_rejects_a_preflight_without_verified_odom_frames(self):
        preflight = make_preflight()
        preflight["gates"]["odom_frames_are_odom_to_base_link"] = False
        with self.assertRaisesRegex(ValueError, "preflight did not pass all gates"):
            self._mission(
                bag_pose=(0.0, 0.0, 0.0),
                live_pose=(0.0, 0.0, 0.0),
                preflight=preflight,
            )

    def test_rejects_an_entry_connection_that_crosses_a_crop_wall(self):
        # Walls at x = 0.0, 1.0, 2.0 running along y in [-1, 1]. The execution pose
        # sits on the far side of the x = 0.0 wall from the first route waypoint, so
        # the connecting segment crosses it and the clearance gate must reject.
        model = make_geometry_model(
            bag_pose=(-0.01, 0.0, 0.0), wall_offsets=(0.0, 1.0, 2.0),
        )
        route = make_route(waypoints=[
            {"sequence": 0, "x_m": 0.01, "y_m": 0.0, "yaw_rad": 0.0,
             "action": "rotate", "phase": "entry_connector"},
            {"sequence": 1, "x_m": 0.01, "y_m": 1.0, "yaw_rad": 0.0,
             "action": "drive", "phase": "row"},
        ])
        with self.assertRaisesRegex(ValueError, "observed crop wall"):
            self._mission(
                bag_pose=(-0.01, 0.0, 0.0),
                live_pose=(-0.01, 0.0, 0.0),
                route=route,
                model=model,
            )

    def test_entry_connection_never_changes_the_route_geometry(self):
        route = make_route()
        before = json.dumps(route, sort_keys=True)
        mission = self._mission(bag_pose=(0.0, 0.0, 0.0), live_pose=(0.02, 0.0, 0.0))
        self.assertEqual(json.dumps(route, sort_keys=True), before)
        self.assertEqual(mission["waypoints"], route["waypoints"])

    def test_plan_only_export_falls_back_to_the_bag_pose(self):
        mission = build_execution_mission(
            make_route(), make_geometry_model(bag_pose=(0.0, 0.0, 0.0)), self.config,
        )
        self.assertEqual(mission["status"], "provisional_candidate_not_execution_authorized")
        connection = mission["entry_gate"]["entry_connection"]
        self.assertTrue(connection["accepted"])
        self.assertEqual(
            connection["execution_pose_odom"]["source"], "survey_bag_initial_odom"
        )
        self.assertEqual(
            mission["entry_gate"]["reference_pose_odom"]["source"], "survey_bag_initial_odom"
        )

    def test_registration_transform_maps_the_recognition_pose_into_the_execution_frame(self):
        # A future real session may not share the survey Odom origin. A configured
        # registration transform must map the recognition pose onto the live pose
        # and leave a residual inside the entry tolerance.
        self.config["execution"]["registration_transform"] = {
            "x_m": 0.5, "y_m": -0.25, "yaw_rad": 0.0,
        }
        mission = self._mission(
            bag_pose=(0.0, 0.0, 0.0),
            live_pose=(0.5, -0.25, 0.0),
            route=make_route(waypoints=[
                {"sequence": 0, "x_m": 0.5, "y_m": -0.25, "yaw_rad": 0.0,
                 "action": "rotate", "phase": "entry_connector"},
                {"sequence": 1, "x_m": 0.5, "y_m": 0.75, "yaw_rad": 0.0,
                 "action": "drive", "phase": "row"},
            ]),
        )
        connection = mission["entry_gate"]["entry_connection"]
        self.assertEqual(connection["origin_identity_method"], "registration_transform")
        self.assertTrue(connection["origin_identity_verified"])
        self.assertAlmostEqual(connection["frame_identity_residual_xy_m"], 0.0, places=9)
        self.assertEqual(
            connection["recognition_in_execution_frame_odom"],
            {"x_m": 0.5, "y_m": -0.25, "yaw_rad": 0.0},
        )

    def test_registration_transform_with_a_large_residual_is_rejected(self):
        self.config["execution"]["registration_transform"] = {
            "x_m": 0.5, "y_m": -0.25, "yaw_rad": 0.0,
        }
        with self.assertRaisesRegex(ValueError, "shared Odom origin cannot be verified"):
            self._mission(
                bag_pose=(0.0, 0.0, 0.0),
                live_pose=(0.6, -0.25, 0.0),
                route=make_route(waypoints=[
                    {"sequence": 0, "x_m": 0.6, "y_m": -0.25, "yaw_rad": 0.0,
                     "action": "rotate", "phase": "entry_connector"},
                    {"sequence": 1, "x_m": 0.6, "y_m": 0.75, "yaw_rad": 0.0,
                     "action": "drive", "phase": "row"},
                ]),
            )


class Phase2PipelineEntryPointTests(unittest.TestCase):
    """Integration coverage for the single pipeline entry point."""

    def test_reconstruction_environment_caps_native_threads_before_spawn(self):
        names = (
            "OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
            "NUMEXPR_NUM_THREADS", "OPENCV_NUM_THREADS",
        )
        env = dict.fromkeys(names, "24")
        env["ROS_LOCALHOST_ONLY"] = "1"

        _reconstruction_environment(env, {})

        self.assertEqual([env[name] for name in names], ["1"] * len(names))
        self.assertEqual(env["ROS_LOCALHOST_ONLY"], "1")

    def _config(self, tmp_path, *, rosbag):
        config = json.loads(
            (Path(__file__).resolve().parents[1] / "configs/phase2_nominal_mvp.json")
            .read_text(encoding="utf-8")
        )
        config["source"]["rosbag"] = str(rosbag)
        config["source"].pop("expected_db3_sha256", None)
        config["experiment"]["output_root"] = str(tmp_path / "artifacts")
        config.pop("regression_reference", None)
        path = tmp_path / "config.json"
        path.write_text(json.dumps(config, indent=2, sort_keys=True), encoding="utf-8")
        return path

    def test_entry_point_fails_closed_when_the_source_bag_is_missing(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            config_path = self._config(tmp_path, rosbag=tmp_path / "absent_bag")
            run_dir = tmp_path / "run"
            exit_code = main(["--config", str(config_path), "--out", str(run_dir)])
            self.assertEqual(exit_code, 2)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "FAILED")
            self.assertEqual(manifest["error"]["type"], "FileNotFoundError")
            self.assertFalse(manifest["ground_truth_used_as_reconstruction_or_planner_input"])
            self.assertFalse(manifest["simulator_ground_truth_loaded_by_pipeline"])
            self.assertFalse(manifest["physical_robot_accessed"])
            self.assertEqual(manifest["stages"]["failure"]["status"], "FAIL")

    def test_entry_point_refuses_to_reuse_an_existing_run_directory(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            config_path = self._config(tmp_path, rosbag=tmp_path / "absent_bag")
            run_dir = tmp_path / "run"
            run_dir.mkdir()
            with self.assertRaises(FileExistsError):
                main(["--config", str(config_path), "--out", str(run_dir)])

    def test_entry_point_never_runs_execution_without_an_explicit_flag(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            config_path = self._config(tmp_path, rosbag=tmp_path / "absent_bag")
            run_dir = tmp_path / "run"
            with mock.patch("geozigzag.phase2_pipeline._execute_gazebo") as execute:
                main(["--config", str(config_path), "--out", str(run_dir)])
            execute.assert_not_called()
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "FAILED")
            self.assertNotIn("execution_result", manifest)

    def test_plan_only_entry_point_reproduces_the_attempt_019_reference(self):
        config_path = Path(__file__).resolve().parents[1] / "configs/phase2_nominal_mvp.json"
        config = json.loads(config_path.read_text(encoding="utf-8"))
        rosbag = Path(config["source"]["rosbag"]).expanduser()
        if not rosbag.exists():
            self.skipTest(f"Accepted rosbag is unavailable: {rosbag}")
        with tempfile.TemporaryDirectory() as raw:
            run_dir = Path(raw) / "run"
            exit_code = main(["--config", str(config_path), "--out", str(run_dir)])
            self.assertEqual(exit_code, 0)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "PLAN_READY_EXECUTION_DISABLED")
            self.assertEqual(
                {name: value["status"] for name, value in manifest["stages"].items()},
                {
                    "reconstruction": "PASS",
                    "planner": "PASS",
                    "regression_reference": "PASS",
                    "mission_export": "PASS_PLAN_ONLY",
                },
            )
            self.assertFalse(manifest["ground_truth_used_as_reconstruction_or_planner_input"])
            self.assertFalse(manifest["simulator_ground_truth_loaded_by_pipeline"])
            self.assertFalse(manifest["physical_robot_accessed"])
            self.assertEqual(manifest["execution_result"]["status"], "not_run")

            comparison = json.loads(
                (run_dir / "planning/regression_comparison.json").read_text(encoding="utf-8")
            )
            self.assertTrue(comparison["waypoint_count_matches"])
            self.assertTrue(comparison["expected_difference_set_matches"])
            self.assertEqual(
                [item["sequence"] for item in comparison["differing_sequences"]], [16, 20]
            )
            self.assertLess(comparison["max_position_delta_m"], 0.02)

            mission = json.loads(
                (run_dir / "planning/mission_candidate.json").read_text(encoding="utf-8")
            )
            self.assertEqual(mission["rotation_anchor_policy"], "runtime_midpoint")
            self.assertEqual(
                mission["status"], "provisional_candidate_not_execution_authorized"
            )
            self.assertFalse(
                mission["geometry_status"]["turn_adjustments_from_previous_execution_used"]
            )
            self.assertFalse(
                mission["geometry_status"]["ground_truth_used_as_reconstruction_or_planner_input"]
            )

    def test_execution_requires_a_tty_for_the_arm_handshake(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            with mock.patch("sys.stdin") as stdin:
                stdin.isatty.return_value = False
                with self.assertRaisesRegex(RuntimeError, "TTY"):
                    _run_interactive_controller(
                        ["true"],
                        tmp_path / "controller.log",
                        env=dict(os.environ),
                        cwd=tmp_path,
                        overlay_setup=None,
                    )
            self.assertFalse((tmp_path / "controller.log").exists())


class Phase2ControllerEntryLegTests(unittest.TestCase):
    """The controller must accept the validated entry connection but keep 2 cm arrivals."""

    def setUp(self):
        import sys
        root = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(root / "scripts/phase2"))
        import mission_controller
        self.controller = mission_controller
        self.root = root
        self._original_root = mission_controller.ARTIFACT_ROOT

    def tearDown(self):
        self.controller.ARTIFACT_ROOT = self._original_root

    def _write_mission(self, tmp_path, *, entry_pose, first_waypoint, second_waypoint,
                       include_connection=True):
        route_length = (
            math.dist((entry_pose[0], entry_pose[1]), first_waypoint)
            + math.dist(first_waypoint, second_waypoint)
        )
        mission = {
            "status": "provisional_simulation_only",
            "frame_id": "odom",
            "units": {"position": "m", "yaw": "rad"},
            "row_count": 2,
            "route_length_m": route_length,
            "entry_gate": {
                "open_headland_verified": True,
                "position_tolerance_m": 0.03,
                "yaw_tolerance_rad": 0.03,
                "reference_pose_odom": {
                    "x_m": entry_pose[0], "y_m": entry_pose[1], "yaw_rad": entry_pose[2],
                },
                "entry_connection": {
                    "accepted": True,
                    "frame_id": "odom",
                    "same_frame": True,
                    "origin_identity_verified": True,
                    "connection_distance_m": math.dist(
                        (entry_pose[0], entry_pose[1]), (first_waypoint[0], first_waypoint[1])
                    ),
                    "hard_cross_track_bound_m": 0.03,
                    "connection_wall_clearance_m": 0.5,
                    "clearance_required_m": 0.3,
                    "execution_pose_odom": {
                        "x_m": entry_pose[0], "y_m": entry_pose[1], "yaw_rad": entry_pose[2],
                    },
                },
            },
            "execution_limits": {"position_tolerance_m": 0.02},
            "waypoints": [
                {"sequence": 0, "x_m": first_waypoint[0], "y_m": first_waypoint[1],
                 "yaw_rad": 0.0, "action": "rotate", "phase": "entry_connector"},
                {"sequence": 1, "x_m": second_waypoint[0], "y_m": second_waypoint[1],
                 "yaw_rad": 0.0, "action": "drive", "phase": "row"},
            ],
        }
        if not include_connection:
            mission["entry_gate"].pop("entry_connection")
        path = tmp_path / "mission.json"
        path.write_text(json.dumps(mission, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        self.controller.ARTIFACT_ROOT = tmp_path.resolve()
        return path, hashlib.sha256(path.read_bytes()).hexdigest()

    def test_controller_accepts_an_entry_leg_within_the_entry_tolerance(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            path, sha = self._write_mission(
                tmp_path,
                entry_pose=(0.0, 0.0, 0.0),
                first_waypoint=(0.029, 0.0),
                second_waypoint=(0.029, 1.0),
            )
            route, waypoints, entry, _, _ = self.controller.load_route(str(path), sha, 0.03)
            self.assertEqual(entry.position_tolerance_m, 0.03)
            self.assertEqual(len(waypoints), 2)

    def test_controller_rejects_an_entry_connection_beyond_the_entry_tolerance(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            path, sha = self._write_mission(
                tmp_path,
                entry_pose=(0.0, 0.0, 0.0),
                first_waypoint=(0.031, 0.0),
                second_waypoint=(0.031, 1.0),
            )
            with self.assertRaisesRegex(
                self.controller.ControllerError, "exceeds the frozen entry position tolerance"
            ):
                self.controller.load_route(str(path), sha, 0.03)

    def test_controller_rejects_a_legacy_entry_leg_beyond_the_entry_tolerance(self):
        # A mission without an entry_connection record still has to bound its first
        # leg by the entry tolerance rather than the 2 cm arrival tolerance.
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            path, sha = self._write_mission(
                tmp_path,
                entry_pose=(0.0, 0.0, 0.0),
                first_waypoint=(0.031, 0.0),
                second_waypoint=(0.031, 1.0),
                include_connection=False,
            )
            with self.assertRaisesRegex(self.controller.ControllerError, "not in-place"):
                self.controller.load_route(str(path), sha, 0.03)

    def test_controller_keeps_the_arrival_tolerance_for_later_rotate_legs(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            path, sha = self._write_mission(
                tmp_path,
                entry_pose=(0.0, 0.0, 0.0),
                first_waypoint=(0.0, 0.0),
                second_waypoint=(0.0, 1.0),
            )
            mission = json.loads(path.read_text(encoding="utf-8"))
            mission["waypoints"].append({
                "sequence": 2, "x_m": 0.025, "y_m": 1.0, "yaw_rad": 0.0,
                "action": "rotate", "phase": "row",
            })
            mission["route_length_m"] += 0.025
            path.write_text(json.dumps(mission, indent=2, sort_keys=True) + "\n", encoding="utf-8")
            sha = hashlib.sha256(path.read_bytes()).hexdigest()
            with self.assertRaisesRegex(self.controller.ControllerError, "not in-place"):
                self.controller.load_route(str(path), sha, 0.03)

    def test_controller_rejects_an_unverified_entry_connection(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp_path = Path(raw)
            path, sha = self._write_mission(
                tmp_path,
                entry_pose=(0.0, 0.0, 0.0),
                first_waypoint=(0.0, 0.0),
                second_waypoint=(0.0, 1.0),
            )
            mission = json.loads(path.read_text(encoding="utf-8"))
            mission["entry_gate"]["entry_connection"]["origin_identity_verified"] = False
            path.write_text(json.dumps(mission, indent=2, sort_keys=True) + "\n", encoding="utf-8")
            sha = hashlib.sha256(path.read_bytes()).hexdigest()
            with self.assertRaisesRegex(self.controller.ControllerError, "shared Odom origin"):
                self.controller.load_route(str(path), sha, 0.03)


if __name__ == "__main__":
    unittest.main()
