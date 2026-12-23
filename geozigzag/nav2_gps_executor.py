"""Execute standard GeoZigZag WGS84 YAML missions through stock Nav2 + /fromLL.

Mirrors Wildboar's ``wildboar_localization/logged_waypoint_follower.py``:
- Reads the standard GeoZigZag ``waypoints.yaml`` (``latitude``, ``longitude``, ``yaw``,
  ``orientation``) — identical for manual and automatic-reconnaissance missions.
- Converts every WGS84 waypoint into ``map``-frame ``PoseStamped`` via
  ``robot_localization/srv/FromLL`` (``/fromLL``).
- Executes via ``nav2_simple_commander.robot_navigator.BasicNavigator.followWaypoints``.
- Streams live progress + robot WGS84 trace to ``progress.json`` for GeoZigZag Studio.
- Handles ``SIGTERM`` / ``SIGINT`` cleanly via ``navigator.cancelTask()``.
- Zero operational ground truth.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Any

import yaml

from .geometry import ll_to_xy, normalize_angle, yaw_to_quaternion


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)


def prepare_nav2_gps_goals(
    waypoints: list[dict[str, Any]],
    *,
    min_spacing_m: float = 3.5,
) -> list[dict[str, Any]]:
    """Collapse stationary duplicate-XY rotate entries and thin interior straight legs.

    GeoZigZag's skid-steer planner emits ``action: "rotate"`` waypoints at the exact
    same ``(latitude, longitude)`` as the preceding corner, plus dense ``0.5 m`` samples
    along straight crop aisles. For Nav2 ``followWaypoints`` + ``RotationShimController``:
    - Every corner / phase transition is preserved exactly (with the outgoing leg heading
      so ``SimpleGoalChecker`` aligns the robot cleanly down the aisle before entering!).
    - Straight aisle interiors keep intermediate GPS anchors every ``min_spacing_m``
      (e.g., ~1.8–2.0 m) so Nav2 stays dead-center without unnecessary stop-start pauses
      every 0.5 m.
    - Pure duplicate-XY ``rotate`` entries are merged into the corner's target orientation
      rather than sent as zero-length goals.
    """
    if not waypoints:
        raise ValueError("Waypoint list is empty.")

    # Step 1: Merge consecutive identical-XY waypoints (keep the latest orientation at that point,
    # e.g. the aisle-entry heading after a stationary pivot).
    merged: list[dict[str, Any]] = []
    for idx, wp in enumerate(waypoints):
        lat = float(wp["latitude"])
        lon = float(wp["longitude"])
        yaw = float(wp["yaw"])
        phase = str(wp.get("phase") or "row")
        action = str(wp.get("action") or "drive")
        if merged:
            prev = merged[-1]
            dx, dy = ll_to_xy(lat, lon, prev["latitude"], prev["longitude"])
            if math.hypot(dx, dy) < 0.02:
                prev["yaw"] = yaw
                prev["source_indices"].append(idx)
                prev["is_corner"] = True
                continue
        merged.append(
            {
                "latitude": lat,
                "longitude": lon,
                "yaw": yaw,
                "phase": phase,
                "action": action,
                "source_indices": [idx],
                "is_corner": (idx == 0 or idx == len(waypoints) - 1),
            }
        )

    if len(merged) <= 2:
        out = []
        for k, item in enumerate(merged):
            qx, qy, qz, qw = yaw_to_quaternion(item["yaw"])
            out.append(
                {
                    "goal_index": k,
                    "latitude": item["latitude"],
                    "longitude": item["longitude"],
                    "yaw": item["yaw"],
                    "qx": qx,
                    "qy": qy,
                    "qz": qz,
                    "qw": qw,
                    "phase": item["phase"],
                    "source_indices": item["source_indices"],
                }
            )
        return out

    # Step 2: Detect geometric corners (heading change > 15 deg or phase transition)
    # and keep every corner plus spaced interior aisle anchors.
    goals: list[dict[str, Any]] = []
    last_kept = merged[0]
    goals.append(last_kept)

    for i in range(1, len(merged) - 1):
        prev = merged[i - 1]
        curr = merged[i]
        nxt = merged[i + 1]
        dx1, dy1 = ll_to_xy(curr["latitude"], curr["longitude"], prev["latitude"], prev["longitude"])
        dx2, dy2 = ll_to_xy(nxt["latitude"], nxt["longitude"], curr["latitude"], curr["longitude"])
        h1 = math.atan2(dy1, dx1)
        h2 = math.atan2(dy2, dx2)
        turn = abs(normalize_angle(h2 - h1))
        is_corner = curr["is_corner"] or turn > math.radians(15.0) or curr["phase"] != prev["phase"] or nxt["phase"] != curr["phase"]
        if is_corner:
            # Orient corner toward the outgoing leg so RotationShim + GoalChecker align cleanly.
            curr_copy = dict(curr)
            curr_copy["yaw"] = float(h2)
            goals.append(curr_copy)
            last_kept = curr_copy
            continue
        # Interior straight point: keep if far enough from last_kept and not too close to the next corner.
        dx_k, dy_k = ll_to_xy(curr["latitude"], curr["longitude"], last_kept["latitude"], last_kept["longitude"])
        dx_n, dy_n = ll_to_xy(nxt["latitude"], nxt["longitude"], curr["latitude"], curr["longitude"])
        if math.hypot(dx_k, dy_k) >= min_spacing_m and math.hypot(dx_n, dy_n) >= 0.45:
            curr_copy = dict(curr)
            curr_copy["yaw"] = float(h1)
            goals.append(curr_copy)
            last_kept = curr_copy

    # Always keep the final waypoint
    goals.append(dict(merged[-1]))

    result = []
    for k, item in enumerate(goals):
        qx, qy, qz, qw = yaw_to_quaternion(item["yaw"])
        result.append(
            {
                "goal_index": k,
                "latitude": float(item["latitude"]),
                "longitude": float(item["longitude"]),
                "yaw": float(item["yaw"]),
                "qx": float(qx),
                "qy": float(qy),
                "qz": float(qz),
                "qw": float(qw),
                "phase": item["phase"],
                "source_indices": item["source_indices"],
            }
        )
    return result


def load_yaml_waypoints(yaml_path: str | Path) -> list[dict[str, Any]]:
    doc = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or not isinstance(doc.get("waypoints"), list):
        raise ValueError(f"Invalid GeoZigZag waypoints YAML: {yaml_path}")
    return doc["waypoints"]


def execute_nav2_gps_mission(
    yaml_path: str | Path,
    output_dir: str | Path,
    *,
    gnss_topic: str = "/wildboar_sim/gnss/fix",
    fromll_service: str = "/fromLL",
    use_sim_time: bool = True,
    min_spacing_m: float = 1.8,
    timeout_s: float = 420.0,
    fromll_timeout_s: float = 20.0,
) -> dict[str, Any]:
    """Convert a GeoZigZag WGS84 YAML mission via /fromLL and execute it with stock Nav2."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from robot_localization.srv import FromLL
    from sensor_msgs.msg import NavSatFix

    out_dir = Path(output_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    progress_path = out_dir / "execution_progress.json"
    result_path = out_dir / "execution_result.json"

    raw_waypoints = load_yaml_waypoints(yaml_path)
    goals = prepare_nav2_gps_goals(raw_waypoints, min_spacing_m=min_spacing_m)

    rclpy.init(args=[])
    helper = Node(
        "geozigzag_nav2_gps_client",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, bool(use_sim_time))],
    )
    navigator = BasicNavigator("geozigzag_basic_navigator")
    if use_sim_time:
        navigator.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

    trace_wgs84: list[list[float]] = []
    last_fix: list[float] | None = None

    def _on_gnss(msg: NavSatFix) -> None:
        nonlocal last_fix
        if msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
            pt = [float(msg.latitude), float(msg.longitude)]
            last_fix = pt
            if not trace_wgs84:
                trace_wgs84.append(pt)
            else:
                dx, dy = ll_to_xy(pt[0], pt[1], trace_wgs84[-1][0], trace_wgs84[-1][1])
                if math.hypot(dx, dy) >= 0.08:
                    trace_wgs84.append(pt)

    gnss_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )
    helper.create_subscription(NavSatFix, gnss_topic, _on_gnss, gnss_qos)
    fromll_client = helper.create_client(FromLL, fromll_service)

    cancelled = [False]
    prev_sigterm = signal.getsignal(signal.SIGTERM)
    prev_sigint = signal.getsignal(signal.SIGINT)

    def _on_cancel(_signum, _frame):
        cancelled[0] = True

    signal.signal(signal.SIGTERM, _on_cancel)
    signal.signal(signal.SIGINT, _on_cancel)

    start_wall = time.monotonic()

    def _emit(status: str, current_wp: int, reason: str = "", map_goals: list[dict[str, float]] | None = None) -> None:
        payload: dict[str, Any] = {
            "status": status,
            "reason": reason,
            "executor": "nav2_gps",
            "waypoints_yaml": str(Path(yaml_path).resolve()),
            "raw_waypoint_count": len(raw_waypoints),
            "total_waypoints": len(goals),
            "current_waypoint": int(current_wp),
            "elapsed_wall_s": round(time.monotonic() - start_wall, 3),
            "robot_pose_wgs84": last_fix,
            "trace_wgs84": trace_wgs84,
            "goals_wgs84": [[g["latitude"], g["longitude"]] for g in goals],
        }
        if map_goals is not None:
            payload["goals_map"] = map_goals
        _write_json_atomic(progress_path, payload)

    summary: dict[str, Any] = {
        "status": "FAILED",
        "reason": "uninitialized",
        "executor": "nav2_gps",
        "ground_truth_used": False,
        "raw_waypoint_count": len(raw_waypoints),
        "nav2_goal_count": len(goals),
        "completed_goals": 0,
    }
    map_goals_meta: list[dict[str, float]] = []

    try:
        _emit("connecting", 0, "Waiting for Nav2 and /fromLL service")
        wait_deadline = time.monotonic() + fromll_timeout_s
        while not fromll_client.wait_for_service(timeout_sec=0.5):
            rclpy.spin_once(helper, timeout_sec=0.05)
            if cancelled[0]:
                raise RuntimeError("cancelled_by_operator")
            if time.monotonic() > wait_deadline:
                raise TimeoutError(f"Timed out waiting for {fromll_service} service")

        navigator.waitUntilNav2Active(localizer="controller_server")
        if cancelled[0]:
            raise RuntimeError("cancelled_by_operator")

        # Convert every WGS84 goal via /fromLL exactly like Wildboar's logged_waypoint_follower.py
        pose_goals: list[PoseStamped] = []
        for g in goals:
            req = FromLL.Request()
            req.ll_point.latitude = float(g["latitude"])
            req.ll_point.longitude = float(g["longitude"])
            req.ll_point.altitude = 0.0
            future = fromll_client.call_async(req)
            req_deadline = time.monotonic() + 5.0
            while not future.done():
                rclpy.spin_once(helper, timeout_sec=0.05)
                if time.monotonic() > req_deadline:
                    raise TimeoutError(f"/fromLL timed out on goal {g['goal_index']}")
            resp = future.result()
            if resp is None or not (
                math.isfinite(resp.map_point.x) and math.isfinite(resp.map_point.y)
            ):
                raise RuntimeError(f"/fromLL returned non-finite map coordinates for goal {g['goal_index']}")
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = helper.get_clock().now().to_msg()
            pose.pose.position.x = float(resp.map_point.x)
            pose.pose.position.y = float(resp.map_point.y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = float(g["qx"])
            pose.pose.orientation.y = float(g["qy"])
            pose.pose.orientation.z = float(g["qz"])
            pose.pose.orientation.w = float(g["qw"])
            pose_goals.append(pose)
            map_goals_meta.append(
                {
                    "goal_index": g["goal_index"],
                    "latitude": g["latitude"],
                    "longitude": g["longitude"],
                    "map_x": round(float(resp.map_point.x), 4),
                    "map_y": round(float(resp.map_point.y), 4),
                    "yaw": round(float(g["yaw"]), 5),
                }
            )

        _emit("running", 0, "Following GPS waypoints via Nav2", map_goals_meta)
        navigator.followWaypoints(pose_goals)

        last_wp = 0
        last_emit = 0.0
        while not navigator.isTaskComplete():
            rclpy.spin_once(helper, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(helper, timeout_sec=0.0)
            if cancelled[0]:
                navigator.cancelTask()
                time.sleep(0.3)
                summary.update(
                    status="CANCELLED",
                    reason="cancelled_by_operator",
                    completed_goals=last_wp,
                    elapsed_wall_s=round(time.monotonic() - start_wall, 3),
                    goals_map=map_goals_meta,
                    trace_wgs84=trace_wgs84,
                )
                _emit("cancelled", last_wp, "cancelled_by_operator", map_goals_meta)
                return summary
            if time.monotonic() - start_wall > timeout_s:
                navigator.cancelTask()
                summary.update(
                    status="TIMEOUT",
                    reason=f"Nav2 mission exceeded {timeout_s:.0f} s wall timeout at goal {last_wp}/{len(goals)}",
                    completed_goals=last_wp,
                    elapsed_wall_s=round(time.monotonic() - start_wall, 3),
                    goals_map=map_goals_meta,
                    trace_wgs84=trace_wgs84,
                )
                _emit("failed", last_wp, summary["reason"], map_goals_meta)
                return summary
            fb = navigator.getFeedback()
            if fb is not None and hasattr(fb, "current_waypoint"):
                last_wp = int(fb.current_waypoint)
            now = time.monotonic()
            if now - last_emit >= 0.4:
                _emit("running", last_wp, f"Executing GPS waypoint {last_wp + 1}/{len(goals)}", map_goals_meta)
                last_emit = now

        # Drain final GNSS fix so trace reaches the terminal waypoint cleanly
        for _ in range(15):
            rclpy.spin_once(helper, timeout_sec=0.02)
        if last_fix is not None and (not trace_wgs84 or trace_wgs84[-1] != last_fix):
            trace_wgs84.append(last_fix)

        res = navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            summary.update(
                status="MISSION_COMPLETE",
                reason="All GPS waypoints completed via Nav2 followWaypoints",
                completed_goals=len(goals),
                elapsed_wall_s=round(time.monotonic() - start_wall, 3),
                goals_map=map_goals_meta,
                trace_wgs84=trace_wgs84,
            )
            _emit("completed", len(goals), summary["reason"], map_goals_meta)
        elif res == TaskResult.CANCELED:
            summary.update(
                status="CANCELLED",
                reason="Nav2 waypoint task canceled",
                completed_goals=last_wp,
                elapsed_wall_s=round(time.monotonic() - start_wall, 3),
                goals_map=map_goals_meta,
                trace_wgs84=trace_wgs84,
            )
            _emit("cancelled", last_wp, summary["reason"], map_goals_meta)
        else:
            summary.update(
                status="FAILED",
                reason=f"Nav2 waypoint follower returned {res} at goal {last_wp}/{len(goals)}",
                completed_goals=last_wp,
                elapsed_wall_s=round(time.monotonic() - start_wall, 3),
                goals_map=map_goals_meta,
                trace_wgs84=trace_wgs84,
            )
            _emit("failed", last_wp, summary["reason"], map_goals_meta)
    except Exception as exc:
        status_out = "CANCELLED" if str(exc) == "cancelled_by_operator" else "FAILED"
        summary.update(
            status=status_out,
            reason=str(exc),
            elapsed_wall_s=round(time.monotonic() - start_wall, 3),
            goals_map=map_goals_meta,
            trace_wgs84=trace_wgs84,
        )
        _emit(status_out.lower(), summary["completed_goals"], str(exc), map_goals_meta)
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        signal.signal(signal.SIGINT, prev_sigint)
        _write_json_atomic(result_path, summary)
        try:
            helper.destroy_node()
        except Exception:
            pass
        try:
            navigator.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--waypoints-yaml", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--gnss-topic", default="/wildboar_sim/gnss/fix")
    parser.add_argument("--fromll-service", default="/fromLL")
    parser.add_argument("--use-sim-time", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--min-spacing-m", type=float, default=1.8)
    parser.add_argument("--timeout-s", type=float, default=420.0)
    args = parser.parse_args(argv)
    summary = execute_nav2_gps_mission(
        args.waypoints_yaml,
        args.output_dir,
        gnss_topic=args.gnss_topic,
        fromll_service=args.fromll_service,
        use_sim_time=args.use_sim_time,
        min_spacing_m=args.min_spacing_m,
        timeout_s=args.timeout_s,
    )
    print(json.dumps({"status": summary["status"], "completed_goals": summary["completed_goals"], "nav2_goal_count": summary["nav2_goal_count"], "reason": summary["reason"]}))
    return 0 if summary["status"] == "MISSION_COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
