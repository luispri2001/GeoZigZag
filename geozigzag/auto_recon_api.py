"""Backend session manager and ROS 2 bridge for GeoZigZag Studio automatic reconnaissance.

Manages the full operational lifecycle without ground truth:
1. Robot connection & sensor/Nav2 readiness probe (GNSS, IMU, RGB-D, odom, /fromLL, Nav2).
2. Active reconnaissance subprocess (Phase 3B adaptive bilateral sweep -> progress.json + decision.json).
3. Geographic reconstruction & operator geometry review (geozigzag.auto_recon).
4. Original WGS84 coverage planning & standard GPS export (geozigzag.robot_coverage + geozigzag.export).
5. Stock Nav2 GPS mission execution (/fromLL + BasicNavigator.followWaypoints), keeping
   Phase 3B's experimental controller strictly optional for offline evaluation.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
from typing import Any, Callable
import uuid

from .auto_recon import (
    DEFAULT_HEADLAND_M,
    DEFAULT_POINT_SPACING_M,
    DEFAULT_ROBOT_RADIUS_M,
    DEFAULT_ROW_EXIT_MARGIN_M,
    build_geographic_reconstruction,
    plan_gps_mission_from_recon,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_AUTO_RECON_ROOT = Path.home() / ".local" / "share" / "geozigzag" / "phase3c" / "sessions"
SESSION_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,80}$")
EXPORT_CONTENT_TYPES = {
    "waypoints.yaml": "application/yaml; charset=utf-8",
    "waypoints.csv": "text/csv; charset=utf-8",
    "route.geojson": "application/geo+json; charset=utf-8",
    "mission.waypoints": "text/plain; charset=utf-8",
}


def _validate_session_id(session_id: str) -> str:
    if not isinstance(session_id, str) or not SESSION_ID_RE.match(session_id):
        raise ValueError("Invalid session identifier.")
    return session_id


def _read_json_safe(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)


def _ros_subprocess_env(
    *,
    robot_ns: str,
    ros_domain_id: int,
    use_sim_time: bool,
    extra_env: dict[str, str] | None = None,
) -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(int(ros_domain_id))
    if use_sim_time:
        env["ROS_LOCALHOST_ONLY"] = "1"
        env["GAZEBO_MASTER_URI"] = os.environ.get(
            "GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI", "http://127.0.0.1:11566"
        )
        env["GAZEBO_IP"] = "127.0.0.1"
    env["GZZ_ROBOT_NS"] = robot_ns.rstrip("/")
    env["GZZ_USE_SIM_TIME"] = "1" if use_sim_time else "0"
    py_path = env.get("PYTHONPATH", "")
    repo_str = str(REPO_ROOT)
    parts = [p for p in py_path.split(os.pathsep) if p]
    if repo_str not in parts:
        parts.insert(0, repo_str)
    env["PYTHONPATH"] = os.pathsep.join(parts)
    if extra_env:
        env.update(extra_env)
    return env


def _build_ros_shell_cmd(python_args: list[str], *, sim_setup_script: Path | None = None) -> list[str]:
    """Run a ROS 2 python module cleanly with ROS 2 Humble sourced (no login shell override)."""
    import shlex

    setup_cmds = ["source /opt/ros/humble/setup.bash"]
    if sim_setup_script is not None and sim_setup_script.is_file():
        setup_cmds.append(f"source {shlex.quote(str(sim_setup_script))}")
    py_cmd = " ".join(shlex.quote(arg) for arg in ["/usr/bin/python3", *python_args])
    script = " && ".join([*setup_cmds, f"exec {py_cmd}"])
    return ["bash", "-c", script]


def probe_ros2_robot(
    *,
    robot_ns: str = "/wildboar_sim",
    ros_domain_id: int = 221,
    use_sim_time: bool = True,
    timeout_s: float = 4.5,
    sim_setup_script: Path | None = None,
) -> dict[str, Any]:
    """Probe live ROS 2 graph for Wildboar sensors, GPS fix, and Nav2 readiness."""
    ns = robot_ns.rstrip("/")
    probe_code = r"""
import json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Imu
from robot_localization.srv import FromLL

ns = os.environ.get("GZZ_ROBOT_NS", "/wildboar_sim").rstrip("/")
sim_time = os.environ.get("GZZ_USE_SIM_TIME", "1") not in {"0", "false", "no"}
rclpy.init(args=[])
node = Node("geozigzag_robot_probe", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, sim_time)])
fix_ll = None
fix_status = None
imu_seen = False

def on_gnss(msg):
    global fix_ll, fix_status
    fix_status = int(msg.status.status)
    fix_ll = None
    if msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
        fix_ll = [float(msg.latitude), float(msg.longitude)]

def on_imu(_msg):
    global imu_seen
    imu_seen = True

node.create_subscription(NavSatFix, os.environ.get("GZZ_GNSS_TOPIC", f"{ns}/gnss/fix"), on_gnss, qos_profile_sensor_data)
node.create_subscription(Imu, os.environ.get("GZZ_IMU_TOPIC", f"{ns}/imu/data"), on_imu, qos_profile_sensor_data)
fromll_client = node.create_client(FromLL, "/fromLL")

deadline = time.monotonic() + 2.2
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.05)
    if fix_ll is not None and imu_seen and fromll_client.service_is_ready():
        break

topics = dict(node.get_topic_names_and_types())
services = dict(node.get_service_names_and_types())
has_rgb = os.environ.get("GZZ_RGB_TOPIC", f"{ns}/camera/rgb/image_rect_color") in topics
has_depth = os.environ.get("GZZ_DEPTH_TOPIC", f"{ns}/camera/depth/depth_registered") in topics
has_odom = os.environ.get("GZZ_ODOM_TOPIC", f"{ns}/odom") in topics
has_imu = imu_seen or (os.environ.get("GZZ_IMU_TOPIC", f"{ns}/imu/data") in topics)
has_gnss = (fix_ll is not None) or (os.environ.get("GZZ_GNSS_TOPIC", f"{ns}/gnss/fix") in topics)
has_cmd = node.count_subscribers(os.environ.get("GZZ_CMD_VEL_TOPIC", f"{ns}/cmd_vel")) >= 1
fromll_ready = fromll_client.service_is_ready()
nav2_ready = any("/follow_waypoints/_action/send_goal" in s for s in services) and fromll_ready
connected = has_odom and imu_seen and has_rgb and has_depth and has_cmd and fix_ll is not None
out = {
    "connected": bool(connected),
    "robot_ns": ns,
    "ros_domain_id": int(os.environ.get("ROS_DOMAIN_ID", "0")),
    "use_sim_time": sim_time,
    "sensors": {
        "gnss": bool(has_gnss),
        "gnss_fix": fix_ll is not None,
        "imu": bool(has_imu),
        "rgbd": bool(has_rgb and has_depth),
        "odom": bool(has_odom),
        "cmd_vel": bool(has_cmd),
    },
    "fromll_ready": bool(fromll_ready),
    "nav2_ready": bool(nav2_ready),
    "robot_pose_wgs84": fix_ll,
    "gnss_status": fix_status,
    "message": (
        "Robot sensors and Nav2 GPS stack online."
        if (connected and nav2_ready)
        else ("Robot sensors online (Nav2 GPS stack not active yet)." if connected else "Waiting for robot ROS 2 topics.")
    ),
}
print(json.dumps(out))
node.destroy_node()
rclpy.try_shutdown()
"""
    env = _ros_subprocess_env(
        robot_ns=ns, ros_domain_id=ros_domain_id, use_sim_time=use_sim_time
    )
    cmd = _build_ros_shell_cmd(["-c", probe_code], sim_setup_script=sim_setup_script)
    try:
        proc = subprocess.run(
            cmd,
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        lines = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
        for line in reversed(lines):
            if line.startswith("{") and line.endswith("}"):
                data = json.loads(line)
                data["checked_at"] = round(time.time(), 3)
                return data
        err = (proc.stderr or proc.stdout or f"probe exited with rc={proc.returncode}").strip()
        return {
            "connected": False,
            "robot_ns": ns,
            "ros_domain_id": int(ros_domain_id),
            "use_sim_time": bool(use_sim_time),
            "sensors": {"gnss": False, "gnss_fix": False, "imu": False, "rgbd": False, "odom": False, "cmd_vel": False},
            "fromll_ready": False,
            "nav2_ready": False,
            "robot_pose_wgs84": None,
            "message": f"ROS 2 probe failed: {err[:220]}",
            "checked_at": round(time.time(), 3),
        }
    except subprocess.TimeoutExpired:
        return {
            "connected": False,
            "robot_ns": ns,
            "ros_domain_id": int(ros_domain_id),
            "use_sim_time": bool(use_sim_time),
            "sensors": {"gnss": False, "gnss_fix": False, "imu": False, "rgbd": False, "odom": False, "cmd_vel": False},
            "fromll_ready": False,
            "nav2_ready": False,
            "robot_pose_wgs84": None,
            "message": f"ROS 2 probe timed out after {timeout_s:.1f}s (check ROS_DOMAIN_ID={ros_domain_id}).",
            "checked_at": round(time.time(), 3),
        }


class AutoReconManager:
    """Thread-safe manager for live automatic reconnaissance, planning, and GPS execution."""

    def __init__(
        self,
        sessions_root: str | Path = DEFAULT_AUTO_RECON_ROOT,
        *,
        default_robot_ns: str = "/wildboar_sim",
        default_ros_domain_id: int = 221,
        default_use_sim_time: bool = True,
        sim_setup_script: str | Path | None = None,
        robot_probe_fn: Callable[..., dict[str, Any]] | None = None,
        recon_starter_fn: Callable[[Path, dict[str, Any]], subprocess.Popen | None] | None = None,
        exec_starter_fn: Callable[[Path, Path, dict[str, Any]], subprocess.Popen | None] | None = None,
    ) -> None:
        self.sessions_root = Path(sessions_root).expanduser().resolve()
        self.sessions_root.mkdir(parents=True, exist_ok=True)
        self.sim_setup_script = Path(sim_setup_script).resolve() if sim_setup_script else None
        self._lock = threading.RLock()
        self._hardware_target = None if default_use_sim_time else (
            default_robot_ns.rstrip("/"), int(default_ros_domain_id)
        )
        self._robot_config: dict[str, Any] = {
            "robot_ns": default_robot_ns.rstrip("/"),
            "ros_domain_id": int(default_ros_domain_id),
            "use_sim_time": bool(default_use_sim_time),
        }
        self._last_robot_status: dict[str, Any] | None = None
        self._robot_probe_fn = robot_probe_fn or self._default_probe
        self._recon_starter_fn = recon_starter_fn or self._default_start_recon
        self._exec_starter_fn = exec_starter_fn or self._default_start_execution
        self._recon_procs: dict[str, subprocess.Popen] = {}
        self._exec_procs: dict[str, subprocess.Popen] = {}

    def _default_probe(self, **kwargs: Any) -> dict[str, Any]:
        return probe_ros2_robot(sim_setup_script=self.sim_setup_script, **kwargs)

    def _default_start_recon(self, recon_dir: Path, config: dict[str, Any]) -> subprocess.Popen:
        env = _ros_subprocess_env(
            robot_ns=config["robot_ns"],
            ros_domain_id=config["ros_domain_id"],
            use_sim_time=config["use_sim_time"],
        )
        cmd = _build_ros_shell_cmd(
            [
                "-m",
                "experiments.phase3b.active",
                str(recon_dir),
                "--max-views",
                str(int(config["max_views"])),
                "--max-travel",
                f"{float(config['max_travel_m']):.3f}",
                "--max-elapsed",
                f"{float(config['max_elapsed_s']):.1f}",
                "--robot-ns",
                config["robot_ns"],
            ],
            sim_setup_script=self.sim_setup_script,
        )
        log_path = recon_dir / "recon.log"
        log_fh = log_path.open("w", encoding="utf-8")
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(REPO_ROOT),
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        finally:
            log_fh.close()
        return proc

    def _default_start_execution(
        self, yaml_path: Path, exec_dir: Path, config: dict[str, Any]
    ) -> subprocess.Popen:
        executor = str(config.get("executor") or "nav2")
        if executor != "nav2":
            raise ValueError(
                f"Unsupported live executor '{executor}'. Standard GeoZigZag Studio execution uses 'nav2'."
            )
        ns = config["robot_ns"].rstrip("/")
        env = _ros_subprocess_env(
            robot_ns=ns,
            ros_domain_id=config["ros_domain_id"],
            use_sim_time=config["use_sim_time"],
        )
        sim_flag = "--use-sim-time" if config["use_sim_time"] else "--no-use-sim-time"
        cmd = _build_ros_shell_cmd(
            [
                "-m",
                "geozigzag.nav2_gps_executor",
                "--waypoints-yaml",
                str(yaml_path),
                "--output-dir",
                str(exec_dir),
                "--gnss-topic",
                env.get("GZZ_GNSS_TOPIC", f"{ns}/gnss/fix"),
                "--fromll-service",
                "/fromLL",
                sim_flag,
                "--min-spacing-m",
                f"{float(config.get('min_spacing_m', 3.5)):.3f}",
                "--timeout-s",
                f"{float(config.get('timeout_s', 420.0)):.1f}",
            ],
            sim_setup_script=self.sim_setup_script,
        )
        log_path = exec_dir / "execution.log"
        log_fh = log_path.open("w", encoding="utf-8")
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(REPO_ROOT),
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        finally:
            log_fh.close()
        return proc

    def _session_dir(self, session_id: str) -> Path:
        sid = _validate_session_id(session_id)
        return self.sessions_root / sid

    def connect_robot(self, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = payload if isinstance(payload, dict) else {}
        with self._lock:
            if body.get("robot_ns") is not None:
                ns = str(body["robot_ns"]).strip()
                if not ns or not ns.startswith("/"):
                    raise ValueError("robot_ns must be a non-empty ROS namespace starting with '/'.")
                self._robot_config["robot_ns"] = ns.rstrip("/")
            if body.get("ros_domain_id") is not None:
                domain = int(body["ros_domain_id"])
                if not 0 <= domain <= 232:
                    raise ValueError("ros_domain_id must be between 0 and 232.")
                self._robot_config["ros_domain_id"] = domain
            if body.get("use_sim_time") is not None:
                self._robot_config["use_sim_time"] = bool(body["use_sim_time"])
            cfg = dict(self._robot_config)
        status = self._robot_probe_fn(**cfg)
        with self._lock:
            self._last_robot_status = status
        return status

    def get_robot_status(self, *, refresh: bool = False) -> dict[str, Any]:
        with self._lock:
            cached = self._last_robot_status
            cfg = dict(self._robot_config)
        if cached is not None and not refresh:
            return cached
        status = self._robot_probe_fn(**cfg)
        with self._lock:
            self._last_robot_status = status
        return status

    def _has_active_motion(self) -> str | None:
        for sid, proc in list(self._recon_procs.items()):
            if proc.poll() is None:
                return f"reconnaissance session '{sid}' is currently running"
        for sid, proc in list(self._exec_procs.items()):
            if proc.poll() is None:
                return f"mission execution for session '{sid}' is currently running"
        return None

    def _check_target(self, cfg):
        if cfg["use_sim_time"] and self._hardware_target is not None:
            raise ValueError("Hardware server cannot switch to simulation via HTTP")
        if not cfg["use_sim_time"] and (cfg["robot_ns"], cfg["ros_domain_id"]) != self._hardware_target:
            raise ValueError("Hardware motion requires explicit server startup for this robot and domain")

    def start_session(self, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = payload if isinstance(payload, dict) else {}
        with self._lock:
            busy = self._has_active_motion()
            if busy:
                raise RuntimeError(f"Robot is busy: {busy}. Cancel or wait before starting a new session.")
            cfg = dict(self._robot_config)
            if body.get("robot_ns"):
                cfg["robot_ns"] = str(body["robot_ns"]).strip().rstrip("/")
            if body.get("ros_domain_id") is not None:
                cfg["ros_domain_id"] = int(body["ros_domain_id"])
            if body.get("use_sim_time") is not None:
                cfg["use_sim_time"] = bool(body["use_sim_time"])
            self._check_target(cfg)
            max_views = int(body.get("max_views", 44))
            max_travel_m = float(body.get("max_travel_m", 13.0))
            max_elapsed_s = float(body.get("max_elapsed_s", 300.0))
            if not (4 <= max_views <= 120):
                raise ValueError("max_views must be between 4 and 120.")
            if not (1.0 <= max_travel_m <= 60.0):
                raise ValueError("max_travel_m must be between 1.0 and 60.0 m.")
            if not (15.0 <= max_elapsed_s <= 1200.0):
                raise ValueError("max_elapsed_s must be between 15 and 1200 s.")

            session_id = str(body.get("session_id") or f"recon-{time.strftime('%Y%m%d-%H%M%S')}-{uuid.uuid4().hex[:6]}")
            _validate_session_id(session_id)
            sdir = self._session_dir(session_id)
            if sdir.exists():
                raise ValueError(f"Session '{session_id}' already exists.")
            recon_dir = sdir / "recon"
            recon_dir.mkdir(parents=True, exist_ok=True)
            meta = {
                "session_id": session_id,
                "created_at": round(time.time(), 3),
                "robot_ns": cfg["robot_ns"],
                "ros_domain_id": cfg["ros_domain_id"],
                "use_sim_time": cfg["use_sim_time"],
                "max_views": max_views,
                "max_travel_m": max_travel_m,
                "max_elapsed_s": max_elapsed_s,
            }
            _write_json_atomic(sdir / "session.json", meta)
            proc = self._recon_starter_fn(recon_dir, meta)
            if proc is not None:
                self._recon_procs[session_id] = proc
        return self.get_session(session_id)

    def _terminate_proc(self, proc: subprocess.Popen | None) -> None:
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except OSError:
            try:
                proc.terminate()
            except OSError:
                return
        try:
            proc.wait(timeout=6.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except OSError:
                proc.kill()

    def cancel_session(self, session_id: str) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        sdir = self._session_dir(sid)
        if not sdir.is_dir():
            raise KeyError(f"Unknown auto-recon session: {sid}")
        with self._lock:
            proc = self._recon_procs.get(sid)
        self._terminate_proc(proc)
        recon_dir = sdir / "recon"
        decision = _read_json_safe(recon_dir / "decision.json")
        if decision is None:
            _write_json_atomic(
                recon_dir / "progress.json",
                {
                    "status": "cancelled",
                    "reason": "cancelled_by_operator",
                    "observations": 0,
                    "travel_m": 0.0,
                },
            )
        return self.get_session(sid)

    def _build_session_snapshot(self, session_id: str) -> dict[str, Any]:
        sdir = self._session_dir(session_id)
        if not sdir.is_dir():
            raise KeyError(f"Unknown auto-recon session: {session_id}")
        meta = _read_json_safe(sdir / "session.json") or {"session_id": session_id}
        recon_dir = sdir / "recon"
        progress = _read_json_safe(recon_dir / "progress.json")
        decision = _read_json_safe(recon_dir / "decision.json")

        with self._lock:
            recon_proc = self._recon_procs.get(session_id)
            recon_alive = recon_proc is not None and recon_proc.poll() is None
            recon_rc = recon_proc.poll() if recon_proc is not None else None

        geometry: dict[str, Any] | None = None
        geo_error: str | None = None
        recon_status = "initializing"
        recon_reason = ""
        if decision is not None:
            raw_status = str(decision.get("status") or "unknown")
            recon_reason = str(decision.get("reason") or "")
            if raw_status == "provisional_geometry":
                recon_status = "completed"
            elif raw_status == "cancelled":
                recon_status = "cancelled"
            elif raw_status in {"failed_safe", "failed"}:
                recon_status = "failed"
            else:
                recon_status = raw_status
            if raw_status in {"provisional_geometry", "abstained"} and decision.get("final_fit"):
                try:
                    geometry = build_geographic_reconstruction(decision)
                except ValueError as exc:
                    geo_error = str(exc)
        elif recon_alive:
            recon_status = (progress or {}).get("status") or "running"
            recon_reason = (progress or {}).get("reason") or "running"
        elif progress is not None:
            recon_status = str(progress.get("status") or "failed")
            recon_reason = str(progress.get("reason") or "")
            if recon_status == "running":
                recon_status = "failed"
                recon_reason = f"Reconnaissance process exited unexpectedly (rc={recon_rc})."
        elif recon_rc is not None and recon_rc != 0:
            recon_status = "failed"
            recon_reason = f"Reconnaissance process exited with rc={recon_rc}."

        mission = _read_json_safe(sdir / "mission" / "mission.json")
        execution = self._build_execution_snapshot(session_id)

        return {
            "session_id": session_id,
            "meta": meta,
            "status": recon_status,
            "reason": recon_reason,
            "running": recon_alive,
            "progress": progress,
            "geometry": geometry,
            "geometry_error": geo_error,
            "mission": mission,
            "execution": execution,
        }

    def get_session(self, session_id: str) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        return self._build_session_snapshot(sid)

    def list_sessions(self) -> list[dict[str, Any]]:
        sessions: list[dict[str, Any]] = []
        if not self.sessions_root.is_dir():
            return sessions
        for entry in sorted(self.sessions_root.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            if entry.is_dir() and SESSION_ID_RE.match(entry.name) and (entry / "session.json").is_file():
                snap = self._build_session_snapshot(entry.name)
                sessions.append(
                    {
                        "session_id": snap["session_id"],
                        "created_at": snap["meta"].get("created_at"),
                        "status": snap["status"],
                        "reason": snap["reason"],
                        "running": snap["running"],
                        "has_geometry": snap["geometry"] is not None,
                        "has_mission": snap["mission"] is not None,
                        "execution_status": (snap["execution"] or {}).get("status"),
                        "rows": snap["geometry"]["total_rows"] if snap["geometry"] else 0,
                        "aisles": len(snap["geometry"]["aisles"]) if snap["geometry"] else 0,
                    }
                )
        return sessions

    def plan_session_mission(self, session_id: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        with self._lock:
            if self._has_active_motion():
                raise RuntimeError("Cannot replace a mission during motion")
            return self._plan_locked(sid, payload)

    def _plan_locked(self, sid, payload):
        snap = self.get_session(sid)
        if snap["status"] != "completed":
            raise ValueError("Only completed reconnaissance can produce a mission")
        if snap["running"]:
            raise RuntimeError("Wait for active reconnaissance to complete before planning a mission.")
        recon_geo = snap["geometry"]
        if recon_geo is None:
            raise ValueError(
                snap["geometry_error"]
                or "Session has no valid georeferenced crop reconstruction yet."
            )
        body = payload if isinstance(payload, dict) else {}
        edits = body.get("edits")
        mission_dir = self._session_dir(sid) / "mission"
        mission_dir.mkdir(parents=True, exist_ok=True)
        mission = plan_gps_mission_from_recon(
            recon_geo,
            edits=edits,
            point_spacing_m=float(body.get("point_spacing_m", DEFAULT_POINT_SPACING_M)),
            headland_m=float(body.get("headland_m", DEFAULT_HEADLAND_M)),
            clearance_m=float(body.get("clearance_m", DEFAULT_ROBOT_RADIUS_M)),
            row_exit_margin_m=float(body.get("row_exit_margin_m", DEFAULT_ROW_EXIT_MARGIN_M)),
            robot_kind=str(body.get("robot_kind", "skid_steer")),
            wheelbase_m=float(body.get("wheelbase_m", 0.65)),
            max_steering_deg=float(body.get("max_steering_deg", 30.0)),
            start_corner=body.get("start_corner", "auto"),
            export_dir=mission_dir,
        )
        mission["reviewed_at_unix_s"] = time.time()
        mission["decision_sha256"] = hashlib.sha256((mission_dir.parent / "recon/decision.json").read_bytes()).hexdigest()
        mission["mission_sha256"] = hashlib.sha256((mission_dir / "waypoints.yaml").read_bytes()).hexdigest()
        mission["export_urls"] = {
            fname: f"/api/auto-recon/sessions/{sid}/export/{fname}"
            for fname in EXPORT_CONTENT_TYPES
            if (mission_dir / fname).is_file()
        }
        _write_json_atomic(mission_dir / "mission.json", mission)
        return mission

    def resolve_export_file(self, session_id: str, filename: str) -> tuple[Path, str]:
        sid = _validate_session_id(session_id)
        if filename not in EXPORT_CONTENT_TYPES:
            raise KeyError(f"Unsupported export file: {filename}")
        path = (self._session_dir(sid) / "mission" / filename).resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Export file '{filename}' has not been generated for session '{sid}'.")
        return path, EXPORT_CONTENT_TYPES[filename]

    def start_execution(self, session_id: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        sdir = self._session_dir(sid)
        if not sdir.is_dir():
            raise KeyError(f"Unknown auto-recon session: {sid}")
        yaml_path = sdir / "mission" / "waypoints.yaml"
        if not yaml_path.is_file():
            raise ValueError("Generate and export the GPS mission before sending it to the robot.")
        body = payload if isinstance(payload, dict) else {}
        with self._lock:
            busy = self._has_active_motion()
            if busy:
                raise RuntimeError(f"Robot is busy: {busy}.")
            meta = _read_json_safe(sdir / "session.json") or {}
            cfg = {
                "robot_ns": str(body.get("robot_ns") or meta.get("robot_ns") or self._robot_config["robot_ns"]),
                "ros_domain_id": int(body.get("ros_domain_id", meta.get("ros_domain_id", self._robot_config["ros_domain_id"]))),
                "use_sim_time": bool(body.get("use_sim_time", meta.get("use_sim_time", self._robot_config["use_sim_time"]))),
                "executor": str(body.get("executor") or "nav2"),
                "min_spacing_m": float(body.get("min_spacing_m", 3.5)),
                "timeout_s": float(body.get("timeout_s", 420.0)),
            }
            self._check_target(cfg)
            if any(cfg[key] != meta.get(key) for key in ("robot_ns", "ros_domain_id", "use_sim_time")):
                raise ValueError("Execution target differs from reconnaissance")
            if self.get_session(sid)["status"] != "completed":
                raise ValueError("Reconnaissance did not complete")
            mission = _read_json_safe(sdir / "mission" / "mission.json") or {}
            evidence=(mission.get("geometry") or {}).get("longitudinal") or {}
            if (evidence.get("status") not in {"confirmed_observed","operator_confirmed"}
                or mission.get("decision_sha256") != hashlib.sha256((sdir/"recon/decision.json").read_bytes()).hexdigest()):
                raise ValueError("Revalidate row length and regenerate this mission before dispatch")
            digest = hashlib.sha256(yaml_path.read_bytes()).hexdigest()
            if mission.get("mission_sha256") != digest or body.get("mission_sha256", digest) != digest:
                raise ValueError("GPS mission changed or lacks provenance. Regenerate and review it.")
            if not cfg["use_sim_time"] and body.get("mission_sha256") != digest:
                raise ValueError("Hardware dispatch requires the reviewed mission digest")
            exec_dir = sdir / "execution"
            if exec_dir.exists():
                exec_dir.rename(sdir / f"execution-{uuid.uuid4().hex}")
            exec_dir.mkdir()
            snapshot = exec_dir / "waypoints.yaml"
            snapshot.write_bytes(yaml_path.read_bytes())
            if hashlib.sha256(snapshot.read_bytes()).hexdigest() != digest:
                raise ValueError("Mission changed during dispatch")
            _write_json_atomic(
                exec_dir / "execution_progress.json",
                {
                    "status": "starting",
                    "reason": "Launching GPS mission executor",
                    "executor": cfg["executor"],
                    "current_waypoint": 0,
                    "total_waypoints": 0,
                    "trace_wgs84": [],
                },
            )
            proc = self._exec_starter_fn(snapshot, exec_dir, cfg)
            if proc is not None:
                self._exec_procs[sid] = proc
        return self.get_execution(sid)

    def _build_execution_snapshot(self, session_id: str) -> dict[str, Any] | None:
        exec_dir = self._session_dir(session_id) / "execution"
        if not exec_dir.is_dir():
            return None
        progress = _read_json_safe(exec_dir / "execution_progress.json")
        result = _read_json_safe(exec_dir / "execution_result.json")
        with self._lock:
            proc = self._exec_procs.get(session_id)
            alive = proc is not None and proc.poll() is None
            rc = proc.poll() if proc is not None else None
        if result is not None:
            raw = str(result.get("status") or "FAILED")
            status = (
                "completed"
                if raw == "MISSION_COMPLETE"
                else ("cancelled" if raw == "CANCELLED" else "failed")
            )
            return {
                "status": status,
                "raw_status": raw,
                "running": alive,
                "reason": result.get("reason", ""),
                "executor": result.get("executor", "nav2_gps"),
                "completed_goals": result.get("completed_goals", 0),
                "total_waypoints": result.get("nav2_goal_count", 0),
                "raw_waypoint_count": result.get("raw_waypoint_count", 0),
                "elapsed_wall_s": result.get("elapsed_wall_s", 0.0),
                "robot_pose_wgs84": (progress or {}).get("robot_pose_wgs84"),
                "trace_wgs84": result.get("trace_wgs84") or (progress or {}).get("trace_wgs84") or [],
                "goals_wgs84": (progress or {}).get("goals_wgs84") or [],
                "result": result,
            }
        if progress is not None:
            st = str(progress.get("status") or "running")
            reason = str(progress.get("reason") or "")
            if not alive and st in {"starting", "connecting", "running"}:
                st = "failed"
                reason = reason or f"Execution process exited unexpectedly (rc={rc})."
            return {
                "status": st,
                "running": alive,
                "reason": reason,
                "executor": progress.get("executor", "nav2_gps"),
                "current_waypoint": progress.get("current_waypoint", 0),
                "total_waypoints": progress.get("total_waypoints", 0),
                "raw_waypoint_count": progress.get("raw_waypoint_count", 0),
                "elapsed_wall_s": progress.get("elapsed_wall_s", 0.0),
                "robot_pose_wgs84": progress.get("robot_pose_wgs84"),
                "trace_wgs84": progress.get("trace_wgs84") or [],
                "goals_wgs84": progress.get("goals_wgs84") or [],
            }
        return {"status": "running" if alive else "failed", "running": alive, "reason": ""}

    def get_execution(self, session_id: str) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        if not self._session_dir(sid).is_dir():
            raise KeyError(f"Unknown auto-recon session: {sid}")
        return self._build_execution_snapshot(sid) or {"status": "idle", "running": False, "reason": ""}

    def cancel_execution(self, session_id: str) -> dict[str, Any]:
        sid = _validate_session_id(session_id)
        sdir = self._session_dir(sid)
        if not sdir.is_dir():
            raise KeyError(f"Unknown auto-recon session: {sid}")
        with self._lock:
            proc = self._exec_procs.get(sid)
        self._terminate_proc(proc)
        exec_dir = sdir / "execution"
        if _read_json_safe(exec_dir / "execution_result.json") is None:
            _write_json_atomic(
                exec_dir / "execution_progress.json",
                {
                    "status": "failed",
                    "reason": "Nav2 stop unconfirmed. Verify emergency stop.",
                    "executor": "nav2_gps",
                },
            )
        return self.get_execution(sid)
