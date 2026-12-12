"""Regression tests for the reusable GeoZigZag Phase 2 pipeline."""

import math
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from geozigzag.phase2_pipeline import (
    _reconstruction_environment,
    derive_pilot_geometry,
    main,
    parameter_record,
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

    def test_parameter_record_requires_explicit_status(self):
        self.assertEqual(parameter_record(1.0, "detected", "rgbd"), {
            "value": 1.0,
            "status": "detected",
            "source": "rgbd",
        })
        with self.assertRaisesRegex(ValueError, "status"):
            parameter_record(1.0, "assumed", "config")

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
            (Path(__file__).resolve().parents[1] / "configs/phase2_wildboar2_survey.json")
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



if __name__ == "__main__":
    unittest.main()
