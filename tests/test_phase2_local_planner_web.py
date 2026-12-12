"""Integration tests for Phase 2 local-metric planner API and Web UI assets."""

from __future__ import annotations

import json
import tempfile
import threading
import unittest
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from geozigzag import web_server
from geozigzag.phase2_field_planner import estimate_field_geometry
from geozigzag.phase2_web_api import (
    ParameterReviewError,
    discover_phase2_runs,
    load_phase2_run,
    replan_phase2_request,
    resolve_run_asset,
    validate_parameter_review,
)
from geozigzag.robot_coverage import local_coverage_request
from geozigzag.field_survey.geography import enu_to_wgs84


def _sample_geometry_model() -> dict:
    walls_offsets = [-1.25, 0.0, 1.25]
    records = []
    obs_rows = []
    idx = 0
    for w_idx, offset in enumerate(walls_offsets):
        for step in range(12):
            s0 = 0.0 + step * 0.25
            s1 = s0 + 2.5
            pts = [[s0 + (s1 - s0) * f, -offset, 0.5] for f in (0.0, 0.25, 0.5, 0.75, 1.0)]
            oid = f"obs_{idx:03d}"
            records.append({
                "observation_id": oid,
                "frame_index": idx,
                "timestamp_ns": (idx + 1) * 100_000_000,
                "direction_deg_local_odom": 90.0,
                "normal_offset_local_odom_m": offset,
                "span_m": 2.5,
                "rmse_m_preliminary": 0.005,
                "endpoint_extrema": [
                    {"which": "local_start", "point_odom_xy": pts[0][:2]},
                    {"which": "local_end", "point_odom_xy": pts[-1][:2]},
                ],
                "endpoint_classifications": [],
            })
            obs_rows.append({"observation_id": oid, "points_odom_xyz_m": pts})
            idx += 1
    with tempfile.TemporaryDirectory() as raw:
        obs_path = Path(raw) / "observations.jsonl"
        obs_path.write_text("\n".join(json.dumps(r) for r in obs_rows) + "\n", encoding="utf-8")
        cfg = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
        res = estimate_field_geometry(
            {"observation_records": records, "odom_frame": "odom"},
            config=cfg,
            observations_jsonl=obs_path,
            odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}],
        )
        assert res["status"] == "GEOMETRY_READY"
        return res["geometry_model"]


def _sample_parameter_summary() -> dict:
    values = {
        "row_direction_deg": (90.0, "detected", "passed_automatic_acceptance", "deg"),
        "row_spacing_m": (1.25, "detected", "passed_automatic_acceptance", "m"),
        "lane_count": (2, "inferred", "partial_estimate_below_automatic_gate", "count"),
        "row_length_m": (6.0, "inferred", "partial_estimate_below_automatic_gate", "m"),
        "row_anchor_xy_odom_m": ([2.0, 0.625], "missing", "missing", "m"),
        "headland_m": (0.5, "configured", "configured_default", "m"),
    }
    parameters = {}
    for name, (value, provenance, validation, units) in values.items():
        parameters[name] = {
            "mandatory": True,
            "units": units,
            "coordinate_frame": "odom",
            "automatic_estimate": None if provenance == "missing" else value,
            "automatic_provenance": provenance,
            "automatic_uncertainty": 0.15 if provenance in {"detected", "inferred"} else None,
            "automatic_source": "fixture_estimator",
            "final_value": None if provenance == "missing" else value,
            "final_provenance": provenance,
            "validation_status": validation,
        }
    return {"parameters": parameters}


def _sample_review() -> dict:
    values = {
        "row_direction_deg": 90.0,
        "row_spacing_m": 1.25,
        "lane_count": 2,
        "row_length_m": 6.0,
        "row_anchor_xy_odom_m": [2.0, 0.625],
        "headland_m": 0.75,
    }
    return {"parameters": {name: {"value": value, "confirmed": True} for name, value in values.items()}}


def _write_review_run(runs_root: Path) -> str:
    run_id = "GZP2-REVIEW-001__run_review"
    run_dir = runs_root / "GZP2-REVIEW-001" / "run_review"
    planning_dir = run_dir / "planning"
    planning_dir.mkdir(parents=True)
    (run_dir / "manifest.json").write_text(json.dumps({
        "task_id": "GZP2-REVIEW-001",
        "pipeline_mode": "field_survey",
        "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
        "source": {"rosbag": "/server/bags/field-day"},
    }), encoding="utf-8")
    config = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
    (run_dir / "configuration.json").write_text(json.dumps(config), encoding="utf-8")
    (planning_dir / "field_geometry.json").write_text(json.dumps(_sample_geometry_model()), encoding="utf-8")
    (planning_dir / "parameter_summary.json").write_text(json.dumps(_sample_parameter_summary()), encoding="utf-8")
    return run_id


class Phase2LocalPlannerWebTests(unittest.TestCase):
    def test_local_coverage_request_plans_without_gnss(self) -> None:
        result = local_coverage_request({
            "vertices_xy": [[-4.0, -4.0], [10.0, -4.0], [10.0, 4.0], [-4.0, 4.0]],
            "row_spacing_m": 1.25,
            "point_spacing_m": 0.5,
            "row_direction_deg": 90.0,
            "start_corner": "se",
            "row_anchor_xy": [2.0, 0.625],
            "lane_count": 2,
            "crop_walls_xy": [[[0.0, -1.25], [6.0, -1.25]], [[0.0, 0.0], [6.0, 0.0]], [[0.0, 1.25], [6.0, 1.25]]],
            "robot": {"kind": "differential", "clearance_m": 0.3, "headland_m": 1.5},
        })
        self.assertFalse(result["gnss_used"])
        self.assertEqual(result["frame_id"], "odom")
        self.assertEqual(result["rows"], 2)
        self.assertGreaterEqual(result["minimum_wall_clearance_m"], 0.3)
        wp0 = result["waypoints"][0]
        self.assertEqual(set(wp0), {"sequence", "x_m", "y_m", "yaw_rad", "qx", "qy", "qz", "qw", "action", "phase"})

    def test_web_api_discover_plan_overrides_and_security(self) -> None:
        geom = _sample_geometry_model()
        cfg = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as raw:
            runs_root = Path(raw)
            run_dir = runs_root / "GZP2-P2-WILDBOAR2-TEST-001" / "run_demo"
            (run_dir / "planning").mkdir(parents=True)
            (run_dir / "visualizations").mkdir(parents=True)
            (run_dir / "manifest.json").write_text(json.dumps({
                "task_id": "GZP2-P2-WILDBOAR2-TEST-001",
                "pipeline_mode": "field_survey",
                "status": "PLAN_READY_EXECUTION_DISABLED",
                "gnss_used": False,
                "physical_robot_accessed": False,
                "source": {"rosbag": "/data/bag"},
            }), encoding="utf-8")
            (run_dir / "configuration.json").write_text(json.dumps(cfg), encoding="utf-8")
            (run_dir / "planning" / "field_geometry.json").write_text(json.dumps(geom), encoding="utf-8")
            (run_dir / "planning" / "parameter_summary.json").write_text(
                json.dumps(_sample_parameter_summary()), encoding="utf-8"
            )
            (run_dir / "visualizations" / "topdown_reconstruction.png").write_bytes(b"\x89PNG\r\n\x1a\n")

            runs = discover_phase2_runs(runs_root)
            self.assertEqual(len(runs), 1)
            run_id = runs[0]["run_id"]
            loaded = load_phase2_run(runs_root, run_id)
            self.assertFalse(loaded["gnss_used"])
            asset_path, ctype = resolve_run_asset(runs_root, run_id, "topdown_png")
            self.assertEqual(ctype, "image/png")
            self.assertTrue(asset_path.is_file())

            with self.assertRaises(ValueError):
                resolve_run_asset(runs_root, "../etc", "topdown_png")

            web_server.SemanticRequestHandler.phase2_runs_dir = runs_root
            handler = partial(web_server.SemanticRequestHandler, directory=str(web_server.REPO_ROOT))
            server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            base = f"http://127.0.0.1:{server.server_port}"
            try:
                with urlopen(f"{base}/api/phase2/runs") as resp:
                    list_body = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(list_body["count"], 1)

                with urlopen(f"{base}/api/phase2/runs/{run_id}") as resp:
                    detail_body = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(detail_body["geometry_model"]["wall_count"], 3)

                req_local = Request(
                    f"{base}/api/coverage/local",
                    data=json.dumps({
                        "vertices_xy": [[-4.0, -4.0], [10.0, -4.0], [10.0, 4.0], [-4.0, 4.0]],
                        "row_spacing_m": 1.25,
                        "point_spacing_m": 0.5,
                        "row_direction_deg": 90.0,
                        "start_corner": "se",
                        "row_anchor_xy": [2.0, 0.625],
                        "lane_count": 2,
                        "robot": {"kind": "differential", "clearance_m": 0.3, "headland_m": 1.5},
                    }).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(req_local) as resp:
                    local_plan = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(local_plan["frame_id"], "odom")
                    self.assertFalse(local_plan["gnss_used"])

                # Valid override preserves original detected value under configured
                req_plan = Request(
                    f"{base}/api/phase2/plan",
                    data=json.dumps({
                        "run_id": run_id,
                        "overrides": {"row_direction_deg": 89.0, "clearance_m": 0.35},
                    }).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(req_plan) as resp:
                    planned = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(planned["status"], "PLANNED")
                    self.assertFalse(planned["gnss_used"])
                    self.assertFalse(planned["execution_authorized"])
                    cfg_dir = planned["parameters_by_status"]["configured"]["row_direction_deg"]
                    self.assertEqual(cfg_dir["status"], "configured")
                    self.assertEqual(cfg_dir["value"], 89.0)
                    self.assertAlmostEqual(cfg_dir["original_detected_value"], 90.0, delta=0.5)

                blocked_review = _sample_review()
                blocked_review["parameters"]["lane_count"]["confirmed"] = False
                req_review_blocked = Request(
                    f"{base}/api/phase2/plan",
                    data=json.dumps({"run_id": run_id, "parameter_review": blocked_review}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with self.assertRaises(HTTPError) as context:
                    urlopen(req_review_blocked)
                self.assertEqual(context.exception.code, 400)
                details = json.loads(context.exception.read().decode("utf-8"))
                self.assertIn("lane_count", details["blocking_parameters"])

                req_review_ready = Request(
                    f"{base}/api/phase2/plan",
                    data=json.dumps({"run_id": run_id, "parameter_review": _sample_review()}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(req_review_ready) as resp:
                    reviewed = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(reviewed["status"], "PLANNED")
                self.assertEqual(reviewed["parameter_review"]["status"], "READY")
                self.assertFalse(reviewed["execution_authorized"])
                self.assertFalse(reviewed["gnss_used"])

                # Unsafe clearance abstains instead of relaxing safety guards
                req_unsafe = Request(
                    f"{base}/api/phase2/plan",
                    data=json.dumps({
                        "run_id": run_id,
                        "overrides": {"clearance_m": 0.70},
                    }).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(req_unsafe) as resp:
                    abstained = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(abstained["status"], "ABSTAINED_CLEARANCE_UNSAFE")
                    self.assertEqual(abstained["geometry_model"]["wall_count"], 3)

                try:
                    urlopen(f"{base}/api/phase2/runs/%2e%2e/asset/topdown_png")
                    self.fail("Expected HTTP error for invalid run_id")
                except HTTPError as err:
                    self.assertEqual(err.code, 400)
            finally:
                server.shutdown()
                thread.join()
                server.server_close()

    def test_parameter_review_requires_confirmation_and_preserves_estimate(self) -> None:
        summary = _sample_parameter_summary()
        review = _sample_review()
        review["parameters"]["lane_count"]["confirmed"] = False
        review["parameters"]["row_anchor_xy_odom_m"] = {"value": None, "confirmed": False}

        with self.assertRaises(ParameterReviewError) as context:
            validate_parameter_review(summary, review)
        self.assertIn("lane_count", context.exception.details["blocking_parameters"])
        self.assertIn("row_anchor_xy_odom_m", context.exception.details["blocking_parameters"])

        accepted = validate_parameter_review(summary, _sample_review())
        lane = accepted["parameters"]["lane_count"]
        self.assertEqual(accepted["status"], "READY")
        self.assertEqual(lane["automatic_estimate"], 2)
        self.assertEqual(lane["automatic_provenance"], "inferred")
        self.assertEqual(lane["final_provenance"], "manual")
        self.assertTrue(lane["confirmed_by_operator"])
        self.assertIsNone(accepted["parameters"]["row_anchor_xy_odom_m"]["automatic_estimate"])

    def test_enu_review_requires_backend_endpoint_and_headland_confirmation(self) -> None:
        summary = _sample_parameter_summary()
        summary["coordinate_frame"] = "local_enu"
        for record in summary["parameters"].values():
            record["coordinate_frame"] = "local_enu"
        summary["manual_confirmation_required"] = [{"item": "row_endpoints"}, {"item": "headland_m"}]
        review = _sample_review()
        review["parameters"]["headland_m"] = {"value": 0.5, "confirmed": False}
        with self.assertRaises(ParameterReviewError) as context:
            validate_parameter_review(summary, review)
        self.assertEqual(set(context.exception.details["blocking_parameters"]), {"row_endpoints", "headland_m"})

        review["parameters"]["headland_m"]["confirmed"] = True
        review["confirmations"] = {"row_endpoints": True}
        result = validate_parameter_review(summary, review)
        self.assertEqual(result["confirmed_items"], ["row_endpoints", "headland_m"])
        self.assertEqual(result["parameters"]["headland_m"]["final_provenance"], "configured")
        self.assertTrue(result["parameters"]["headland_m"]["confirmed_by_operator"])

    def test_replan_uses_reviewed_geometry_and_leaves_run_artifacts_unchanged(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            summary_path = runs_root / "GZP2-REVIEW-001" / "run_review" / "planning" / "parameter_summary.json"
            original_summary = summary_path.read_bytes()

            result = replan_phase2_request({
                "run_id": run_id,
                "parameter_review": _sample_review(),
                "overrides": {"clearance_m": 0.3},
            }, runs_root=runs_root)

            self.assertEqual(result["status"], "PLANNED")
            self.assertFalse(result["gnss_used"])
            self.assertFalse(result["execution_authorized"])
            self.assertEqual(result["planner_request"]["frame_id"], "odom")
            self.assertEqual(result["planner_request"]["lane_count"], 2)
            self.assertEqual(result["planner_request"]["row_anchor_xy"], [2.0, 0.625])
            self.assertEqual(result["planner_request"]["row_spacing_m"], 1.25)
            self.assertEqual(result["planner_request"]["robot"]["headland_m"], 0.75)
            self.assertEqual(result["parameter_review"]["parameters"]["row_length_m"]["value"], 6.0)
            self.assertEqual(summary_path.read_bytes(), original_summary)

    def test_manual_field_dimensions_support_a_run_without_accepted_walls(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            planning_dir = runs_root / "GZP2-REVIEW-001" / "run_review" / "planning"
            (planning_dir / "field_geometry.json").rename(planning_dir / "unused_fixture_geometry.json")
            review = _sample_review()
            review["parameters"]["lane_count"]["value"] = 4
            result = replan_phase2_request(
                {"run_id": run_id, "parameter_review": review, "field_extent_reviewed": True},
                runs_root=runs_root,
            )
            self.assertEqual(result["status"], "PLANNED")
            mission = result["mission_candidate"]
            self.assertEqual(mission["row_count"], 4)
            self.assertEqual(mission["field_extent_source"], "operator")
            self.assertFalse(mission["endpoints_all_observed"])
            self.assertFalse(mission["execution_authorized"])
            self.assertEqual(result["planner_request"]["crop_walls_xy"], [])

    def test_edited_geographic_boundary_is_checked_and_available_after_abstention(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            run_dir = runs_root / "GZP2-REVIEW-001" / "run_review"
            origin = (40.0, -3.0)
            reference = {"valid": True, "origin_wgs84": origin}
            manifest_path = run_dir / "manifest.json"
            manifest = json.loads(manifest_path.read_text())
            manifest.update(gnss_used=True, geographic_reference=reference)
            manifest_path.write_text(json.dumps(manifest))
            geometry_path = run_dir / "planning" / "field_geometry.json"
            geometry = json.loads(geometry_path.read_text())
            geometry["coordinate_frame"] = "local_enu"
            geometry_path.write_text(json.dumps(geometry))
            payload = {"run_id": run_id, "parameter_review": _sample_review()}

            for south, north, status in (
                (-2.0, 2.0, "PLANNED"),
                (-1.5, 2.0, "ABSTAINED_PLANNER_INFEASIBLE"),
            ):
                with self.subTest(status=status):
                    vertices = [(-3, south), (8, south), (8, north), (-3, north)]
                    boundary = [list(enu_to_wgs84(point, origin)) for point in vertices]
                    result = replan_phase2_request(
                        {**payload, "field_boundary_wgs84": boundary}, runs_root=runs_root,
                    )
                    self.assertEqual(result["status"], status, result.get("reason"))
                    self.assertEqual(len(result["field_boundary_wgs84"]), len(boundary))
                    for actual, expected in zip(result["field_boundary_wgs84"], boundary, strict=True):
                        self.assertAlmostEqual(actual[0], expected[0], places=9)
                        self.assertAlmostEqual(actual[1], expected[1], places=9)
                    if status == "PLANNED":
                        self.assertTrue(result["gnss_used"])
                        self.assertEqual(result["mission_candidate"]["field_boundary_source"], "operator")
                    else:
                        self.assertIn("Lane count extends", result["reason"])
                        self.assertNotIn("mission_candidate", result)

    def test_reviewed_spacing_is_used_by_the_clearance_guard(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            review = _sample_review()
            review["parameters"]["row_spacing_m"]["value"] = 0.4

            result = replan_phase2_request({"run_id": run_id, "parameter_review": review}, runs_root=runs_root)
            self.assertEqual(result["status"], "ABSTAINED_CLEARANCE_UNSAFE")

    def test_direction_review_projects_wall_extents_on_the_new_axes(self) -> None:
        from geozigzag.phase2_web_api import _apply_parameter_review_to_geometry

        geometry = _sample_geometry_model()
        review = _sample_review()
        review["parameters"]["row_direction_deg"]["value"] = 84.0
        normalized = validate_parameter_review(_sample_parameter_summary(), review)
        updated = _apply_parameter_review_to_geometry(geometry, normalized)

        from geozigzag.field_survey.geography import row_basis

        along, normal = row_basis(84.0)
        for wall in updated["walls"]:
            points = wall["endpoints_xy_odom_m"]
            expected = sorted(x * along[0] + y * along[1] for x, y in points)
            self.assertEqual(wall["s_interval_m"], expected)
            self.assertAlmostEqual(wall["offset_m"], sum(x * normal[0] + y * normal[1] for x, y in points) / 2)
        self.assertEqual(updated["row_anchor_xy_odom_m"], [2.0, 0.625])
        self.assertAlmostEqual(updated["common_longitudinal_extent_m"][1] - updated["common_longitudinal_extent_m"][0], 6.0)

    def test_standalone_local_confirmation_is_recorded_without_georeferencing(self) -> None:
        geometry = _sample_geometry_model()
        geometry["endpoints_all_observed"] = False
        geometry["geographic_reference"] = {"valid": True, "origin_wgs84": [42.6, -5.57]}
        result = replan_phase2_request({"geometry_model": geometry, "local_geometry_confirmed": True})
        mission = result["mission_candidate"]
        self.assertEqual(result["status"], "PLANNED")
        self.assertFalse(mission["gnss_used"])
        self.assertFalse(mission["requires_operator_confirmation"])
        self.assertFalse(mission["endpoints_all_observed"])
        self.assertTrue(mission["local_geometry_review"]["confirmed_by_operator"])

    def test_unconfirmed_assumption_is_rejected_before_planner_and_clearance_still_abstains(self) -> None:
        summary = _sample_parameter_summary()
        summary["parameters"]["row_spacing_m"].update({
            "automatic_provenance": "assumed",
            "final_provenance": "assumed",
            "validation_status": "assumed_provisional",
        })
        review = _sample_review()
        review["parameters"]["row_spacing_m"]["confirmed"] = False
        with self.assertRaises(ParameterReviewError) as context:
            validate_parameter_review(summary, review)
        self.assertIn("row_spacing_m", context.exception.details["blocking_parameters"])

        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            summary_path = runs_root / "GZP2-REVIEW-001" / "run_review" / "planning" / "parameter_summary.json"
            summary_path.write_text(json.dumps(summary), encoding="utf-8")
            with self.assertRaises(ParameterReviewError):
                replan_phase2_request({
                    "run_id": run_id,
                    "parameter_review": review,
                }, runs_root=runs_root)

            unsafe = replan_phase2_request({
                "run_id": run_id,
                "parameter_review": _sample_review(),
                "overrides": {"clearance_m": 0.7},
            }, runs_root=runs_root)
            self.assertEqual(unsafe["status"], "ABSTAINED_CLEARANCE_UNSAFE")
            self.assertIsNone(unsafe.get("mission_candidate"))

    def test_parameter_review_rejects_out_of_range_values(self) -> None:
        review = _sample_review()
        review["parameters"]["row_direction_deg"]["value"] = 180.0
        with self.assertRaises(ParameterReviewError) as context:
            validate_parameter_review(_sample_parameter_summary(), review)
        self.assertIn("row_direction_deg", context.exception.details["blocking_parameters"])

    def test_edited_boundary_validation_and_frame_isolation(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runs_root = Path(temporary)
            run_id = _write_review_run(runs_root)
            run_dir = runs_root / "GZP2-REVIEW-001" / "run_review"
            origin = (40.0, -3.0)
            reference = {"valid": True, "origin_wgs84": origin}

            # Local-only run accepts local metric boundary and echoes it on infeasibility without WGS84 fabrication
            local_infeasible = replan_phase2_request(
                {
                    "run_id": run_id,
                    "parameter_review": _sample_review(),
                    "field_boundary_xy_m": [[-3.0, -1.5], [8.0, -1.5], [8.0, 2.0], [-3.0, 2.0]],
                },
                runs_root=runs_root,
            )
            self.assertEqual(local_infeasible["status"], "ABSTAINED_PLANNER_INFEASIBLE")
            self.assertEqual(
                local_infeasible["field_boundary_xy_m"],
                [[-3.0, -1.5], [8.0, -1.5], [8.0, 2.0], [-3.0, 2.0]],
            )
            self.assertNotIn("field_boundary_wgs84", local_infeasible)

            # Local-only run rejects WGS84 boundary
            with self.assertRaisesRegex(ValueError, "georeferenced"):
                replan_phase2_request(
                    {
                        "run_id": run_id,
                        "parameter_review": _sample_review(),
                        "field_boundary_wgs84": [[40.0, -3.0], [40.0, -2.999], [40.001, -2.999]],
                    },
                    runs_root=runs_root,
                )

            # Switch run fixture to georeferenced ENU
            manifest_path = run_dir / "manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest.update(gnss_used=True, geographic_reference=reference)
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            geometry_path = run_dir / "planning" / "field_geometry.json"
            geometry = json.loads(geometry_path.read_text(encoding="utf-8"))
            geometry["coordinate_frame"] = "local_enu"
            geometry_path.write_text(json.dumps(geometry), encoding="utf-8")

            # Georeferenced run rejects local-metric boundary and mixed frames
            with self.assertRaisesRegex(ValueError, "single coordinate frame"):
                replan_phase2_request(
                    {
                        "run_id": run_id,
                        "parameter_review": _sample_review(),
                        "field_boundary_xy_m": [[-3.0, -2.0], [8.0, -2.0], [8.0, 2.0]],
                    },
                    runs_root=runs_root,
                )
            with self.assertRaisesRegex(ValueError, "single coordinate frame"):
                replan_phase2_request(
                    {
                        "run_id": run_id,
                        "parameter_review": _sample_review(),
                        "field_boundary_xy_m": [[-3.0, -2.0], [8.0, -2.0], [8.0, 2.0]],
                        "field_boundary_wgs84": [[40.0, -3.0], [40.0, -2.999], [40.001, -2.999]],
                    },
                    runs_root=runs_root,
                )

            # Out-of-range or malformed WGS84 vertices raise clean ValueError
            for bad_boundary in (
                [[91.0, -3.0], [40.0, -2.999], [40.001, -2.999]],
                [[40.0, -3.0], ["bad", -2.999], [40.001, -2.999]],
                [[40.0, -3.0], [40.0, -2.999]],
            ):
                with self.assertRaises(ValueError):
                    replan_phase2_request(
                        {
                            "run_id": run_id,
                            "parameter_review": _sample_review(),
                            "field_boundary_wgs84": bad_boundary,
                        },
                        runs_root=runs_root,
                    )

    def test_web_ui_declares_field_survey_mode_without_gnss(self) -> None:
        html = Path("web/index.html").read_text(encoding="utf-8")
        js = Path("web/static/phase2-survey.js").read_text(encoding="utf-8")
        self.assertIn('id="surveyTab"', html)
        self.assertIn('id="metricWorkspace"', html)
        self.assertIn('id="surveyPanel"', html)
        self.assertIn("phase2-survey.js", html)
        self.assertIn("/api/phase2/plan", js)
        self.assertIn("/api/phase2/runs", js)


if __name__ == "__main__":
    unittest.main()
