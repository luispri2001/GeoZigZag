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
from geozigzag.phase2_web_api import discover_phase2_runs, load_phase2_run, resolve_run_asset
from geozigzag.robot_coverage import local_coverage_request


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
