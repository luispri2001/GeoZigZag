"""Integration tests for Phase 3C AutoReconManager, HTTP API, and Nav2 goal preparation."""

from __future__ import annotations

from functools import partial
from http.server import ThreadingHTTPServer
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import urllib.error
import urllib.request

import pytest
import yaml

from geozigzag.auto_recon import build_geographic_reconstruction, plan_gps_mission_from_recon, survey_xy_to_wgs84
from geozigzag.auto_recon_api import AutoReconManager
from geozigzag.nav2_gps_executor import prepare_nav2_gps_goals
from geozigzag.web_server import REPO_ROOT, SemanticRequestHandler


def _fake_decision() -> dict:
    origin = [42.613215, -5.560842]
    oyaw = math.radians(12.0)
    anchor = {
        "datum": "WGS84",
        "frame": "ENU",
        "origin_wgs84": origin,
        "origin_yaw_enu_rad": oyaw,
        "pose_source": "gnss_imu",
    }
    return {
        "status": "provisional_geometry",
        "longitudinal": {"status":"confirmed_observed","reason":"Synthetic terminal evidence"},
        "reason": "stable bilateral observed support and confirmed outer edges",
        "observations": 6,
        "travel_m": 5.8,
        "elapsed_wall_s": 31.4,
        "geographic_anchor": anchor,
        "final_fit": {
            "angle_rad": math.radians(-2.5),
            "offsets_m": [-1.52, -0.52, 0.50, 1.97],
            "pitches_m": [1.00, 1.02, 1.47],
            "spans_m": [[2.0, 9.0], [2.0, 9.0], [2.0, 9.0], [2.0, 9.0]],
            "uncertainty_m": [0.01, 0.01, 0.01, 0.01],
            "support": [6, 6, 6, 5],
            "bilateral": [True, True, True, False],
            "reliable": True,
        },
        "history": [
            {"view": 1, "pose": [0.0, 0.0, 0.0], "pose_wgs84": origin},
            {
                "view": 2,
                "pose": [0.2, -1.6, 0.0],
                "pose_wgs84": survey_xy_to_wgs84(0.2, -1.6, anchor),
                "yaw_enu_rad": oyaw,
            },
        ],
    }


def _http_json(url: str, *, method: str = "GET", body: dict | None = None) -> tuple[int, dict]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read().decode("utf-8"))


def test_prepare_nav2_gps_goals_collapses_stationary_rotates_and_keeps_corners():
    recon = build_geographic_reconstruction(_fake_decision())
    mission = plan_gps_mission_from_recon(recon, point_spacing_m=0.5)
    raw = mission["coverage"]["waypoints"]
    assert any(w["action"] == "rotate" for w in raw)
    goals = prepare_nav2_gps_goals(raw, min_spacing_m=1.8)
    assert 6 <= len(goals) < len(raw)
    # No consecutive duplicate XY points remain
    for a, b in zip(goals, goals[1:]):
        assert math.hypot(a["latitude"] - b["latitude"], a["longitude"] - b["longitude"]) > 1e-7
        assert math.isclose(a["qx"] ** 2 + a["qy"] ** 2 + a["qz"] ** 2 + a["qw"] ** 2, 1.0, abs_tol=1e-9)


def test_phase3c_http_api_full_lifecycle_and_exports():
    decision = _fake_decision()
    origin = decision["geographic_anchor"]["origin_wgs84"]

    def fake_probe(**cfg):
        return {
            "connected": True,
            "robot_ns": cfg["robot_ns"],
            "ros_domain_id": cfg["ros_domain_id"],
            "use_sim_time": cfg["use_sim_time"],
            "sensors": {"gnss": True, "gnss_fix": True, "imu": True, "rgbd": True, "odom": True, "cmd_vel": True},
            "fromll_ready": True,
            "nav2_ready": True,
            "robot_pose_wgs84": origin,
            "message": "Simulated test robot online.",
            "checked_at": time.time(),
        }

    def fake_start_recon(recon_dir: Path, _meta: dict):
        (recon_dir / "progress.json").write_text(
            json.dumps({"status": "completed", "observations": 6, "travel_m": 5.8, "views_wgs84": [origin]}),
            encoding="utf-8",
        )
        (recon_dir / "decision.json").write_text(json.dumps(decision), encoding="utf-8")
        return None

    def fake_start_exec(yaml_path: Path, exec_dir: Path, _cfg: dict):
        wps = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))["waypoints"]
        trace = [[w["latitude"], w["longitude"]] for w in wps[:5]]
        (exec_dir / "execution_result.json").write_text(
            json.dumps(
                {
                    "status": "MISSION_COMPLETE",
                    "reason": "All GPS waypoints completed via Nav2 followWaypoints",
                    "executor": "nav2_gps",
                    "raw_waypoint_count": len(wps),
                    "nav2_goal_count": 12,
                    "completed_goals": 12,
                    "elapsed_wall_s": 18.5,
                    "trace_wgs84": trace,
                }
            ),
            encoding="utf-8",
        )
        return None

    with tempfile.TemporaryDirectory() as tmp:
        mgr = AutoReconManager(
            sessions_root=tmp,
            robot_probe_fn=fake_probe,
            recon_starter_fn=fake_start_recon,
            exec_starter_fn=fake_start_exec,
        )
        prev_mgr = SemanticRequestHandler.auto_recon_manager
        SemanticRequestHandler.auto_recon_manager = mgr
        handler = partial(SemanticRequestHandler, directory=str(REPO_ROOT))
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{port}"
        try:
            # 1. Connect robot
            code, robot = _http_json(
                f"{base}/api/auto-recon/robot/connect",
                method="POST",
                body={"robot_ns": "/wildboar_sim", "ros_domain_id": 221, "use_sim_time": True},
            )
            assert code == 200
            assert robot["connected"] is True
            assert robot["nav2_ready"] is True

            code, cached = _http_json(f"{base}/api/auto-recon/robot/status")
            assert code == 200 and cached["robot_ns"] == "/wildboar_sim"

            # 2. Start recon session
            code, sess = _http_json(
                f"{base}/api/auto-recon/sessions",
                method="POST",
                body={"session_id": "test-e04-session"},
            )
            assert code == 202
            assert sess["status"] == "completed"
            assert sess["geometry"]["total_rows"] == 4
            assert sess["geometry"]["pitches_m"] == pytest.approx([1.00, 1.02, 1.47], abs=1e-3)

            # 3. Execute before planning must fail cleanly with 400
            code, err = _http_json(f"{base}/api/auto-recon/sessions/test-e04-session/execute", method="POST", body={})
            assert code == 400
            assert "Generate" in err["error"]

            # 4. Plan GPS mission with operator review edit
            code, mission = _http_json(
                f"{base}/api/auto-recon/sessions/test-e04-session/plan",
                method="POST",
                body={
                    "edits": {"row_length_m": 7.2,"confirm_length":True},
                    "point_spacing_m": 0.5,
                    "headland_m": 1.15,
                    "clearance_m": 0.30,
                    "robot_kind": "skid_steer",
                    "start_corner": "auto",
                },
            )
            assert code == 200
            assert mission["coordinate_system"] == "WGS84"
            assert mission["coverage"]["rows"] == 3
            assert len(mission["export_urls"]) == 4

            # 5. Download all 4 standard GPS mission exports
            for fname in ("waypoints.yaml", "waypoints.csv", "route.geojson", "mission.waypoints"):
                with urllib.request.urlopen(f"{base}/api/auto-recon/sessions/test-e04-session/export/{fname}", timeout=5) as resp:
                    assert resp.status == 200
                    text = resp.read().decode("utf-8")
                    assert len(text) > 50
                    if fname == "waypoints.yaml":
                        doc = yaml.safe_load(text)
                        assert len(doc["waypoints"]) == len(mission["coverage"]["waypoints"])
                    if fname == "mission.waypoints":
                        assert text.startswith("QGC WPL 110")

            # 6. Execute mission via Nav2 GPS executor
            code, ex = _http_json(
                f"{base}/api/auto-recon/sessions/test-e04-session/execute",
                method="POST",
                body={"executor": "nav2"},
            )
            assert code == 202
            assert ex["status"] == "completed"
            assert ex["completed_goals"] == 12
            assert len(ex["trace_wgs84"]) == 5

            # 7. Session listing & security checks
            code, listed = _http_json(f"{base}/api/auto-recon/sessions")
            assert code == 200 and listed["count"] == 1
            code, _ = _http_json(f"{base}/api/auto-recon/sessions/..%2Fescape")
            assert code == 400
            code, _ = _http_json(f"{base}/api/auto-recon/sessions/test-e04-session/export/secret.txt")
            assert code == 404
        finally:
            server.shutdown()
            server.server_close()
            SemanticRequestHandler.auto_recon_manager = prev_mgr


def test_recon_dispatch_bound_to_session_and_reviewed_yaml(tmp_path):
    import pytest
    calls = []
    def recon(folder, meta):
        (folder / "decision.json").write_text(json.dumps(_fake_decision()))
    manager = AutoReconManager(tmp_path, recon_starter_fn=recon,
                               exec_starter_fn=lambda *args: calls.append(args))
    sid = manager.start_session({})["session_id"]
    mission = manager.plan_session_mission(sid)
    with pytest.raises(ValueError):
        manager.start_execution(sid, {"use_sim_time": False})
    with pytest.raises(ValueError):
        manager.start_execution(sid, {"robot_ns": "/different"})
    with pytest.raises(ValueError):
        manager.start_execution(sid, {"mission_sha256": "wrong"})
    path = tmp_path / sid / "mission" / "waypoints.yaml"
    path.write_text(path.read_text() + "\n")
    with pytest.raises(ValueError):
        manager.start_execution(sid)
    decision = _fake_decision()
    decision["status"] = "abstained"
    (tmp_path / sid / "recon" / "decision.json").write_text(json.dumps(decision))
    with pytest.raises(ValueError):
        manager.plan_session_mission(sid)
    assert not calls


def test_reject_incompatible_geographic_metadata_and_clock_override(tmp_path):
    import pytest
    for key, value in (("datum", "NAD83"), ("frame", "NED"), ("pose_source", "wheel_imu")):
        decision = _fake_decision()
        decision["geographic_anchor"][key] = value
        with pytest.raises(ValueError):
            build_geographic_reconstruction(decision)
    manager = AutoReconManager(tmp_path, default_use_sim_time=False,
                               default_robot_ns="/example", default_ros_domain_id=42,
                               recon_starter_fn=lambda *args: None)
    with pytest.raises(ValueError):
        manager.start_session({"use_sim_time": True})


def test_hardware_rejects_external_http_listener():
    import pytest
    from geozigzag.web_server import serve
    with pytest.raises(ValueError, match="127.0.0.1"):
        serve(port=0, use_sim_time=False, host="0.0.0.0")
