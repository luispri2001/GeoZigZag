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

from .motion_health import fresh, sample_time, valid_fix
from .geometry import ll_to_xy, normalize_angle, yaw_to_quaternion


def verify_map_alignment(goals):
    """Require the map axes assumed by ENU quaternion export, without world truth.

    A translation is arbitrary. Use the same 1 cm residual limit as the
    Phase 3D offline registration gate. This does not verify absolute origin.
    """
    from statistics import median

    if len(goals) < 2:
        raise ValueError("Insufficient GPS targets to verify ENU alignment")
    origin = goals[0]
    shifts = []
    baseline = 0.0
    for goal in goals:
        east, north = ll_to_xy(goal["latitude"], goal["longitude"],
                               origin["latitude"], origin["longitude"])
        dx, dy = goal["map_x"] - east, goal["map_y"] - north
        if not math.isfinite(dx) or not math.isfinite(dy):
            raise ValueError("Non-finite ENU registration")
        shifts.append((dx, dy))
        baseline = max(baseline, math.hypot(east, north))
    offset = tuple(map(median, zip(*shifts)))
    error = max(math.dist(shift, offset) for shift in shifts)
    if baseline <= 0.01 or error > 0.01:
        raise ValueError(f"/fromLL map inconsistent with ENU (residual {error:.6f} m). "
                         "Check datum and EKF orientation before dispatch.")
    return error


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
        if not (-90 <= lat <= 90 and -180 <= lon <= 180 and math.isfinite(yaw)):
            raise ValueError(f"Invalid coordinate or yaw at waypoint {idx}")
        if merged:
            prev = merged[-1]
            dx, dy = ll_to_xy(lat, lon, prev["latitude"], prev["longitude"])
            if lat == prev["latitude"] and lon == prev["longitude"]:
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
        # A turn below 15 degrees can still cut across a crop wall.
        if not is_corner and (turn > 1e-5 or curr["action"] != "drive"):
            goals.append(curr)
            last_kept = curr
            continue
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


def _dispatch(navigator, poses):
    if not navigator.followWaypoints(poses):
        raise RuntimeError("Nav2 rejected FollowWaypoints")


def _check_waypoint_result(navigator):
    missed = list(navigator.result_future.result().result.missed_waypoints)
    if missed:
        raise RuntimeError(f"Nav2 missed waypoints {missed}")


def _cancel_confirmed(navigator, canceled, timeout_s=2.0):
    navigator.cancelTask()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if navigator.isTaskComplete():
            return navigator.getResult() == canceled
    return False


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
    from lifecycle_msgs.srv import GetState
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

    if not all(math.isfinite(v) and v > 0 for v in (timeout_s, fromll_timeout_s, min_spacing_m)):
        raise ValueError("Timeouts and spacing must be positive and finite")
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

    fix_time = None

    def _on_gnss(msg: NavSatFix) -> None:
        nonlocal last_fix, fix_time
        if not valid_fix(msg):
            last_fix = fix_time = None
            return
        fix_time = sample_time(msg)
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

    def _emit(status: str, current_wp: int, reason: str = "", map_goals: list[dict[str, Any]] | None = None) -> None:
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
    map_goals_meta: list[dict[str, Any]] = []

    active = False
    last_wp = 0

    def check_stop():
        if cancelled[0]:
            raise RuntimeError("cancelled_by_operator")
        if time.monotonic() - start_wall >= timeout_s:
            raise TimeoutError("Mission wall timeout")

    def healthy():
        return fresh(fix_time, helper.get_clock().now().nanoseconds, time.monotonic())

    try:
        _emit("connecting", 0, "Waiting for Nav2 and /fromLL service")
        wait_deadline = time.monotonic() + fromll_timeout_s
        while not fromll_client.wait_for_service(timeout_sec=0.5):
            rclpy.spin_once(helper, timeout_sec=0.05)
            if cancelled[0]:
                raise RuntimeError("cancelled_by_operator")
            if time.monotonic() > wait_deadline:
                raise TimeoutError(f"Timed out waiting for {fromll_service} service")

        # Humble waitUntilNav2Active blocks indefinitely, including after SIGTERM.
        for server in ("controller_server", "bt_navigator", "waypoint_follower"):
            client = helper.create_client(GetState, f"{server}/get_state")
            while True:
                check_stop()
                if time.monotonic() > wait_deadline:
                    raise TimeoutError(f"{server} not active")
                if not client.wait_for_service(timeout_sec=0.2):
                    continue
                state = client.call_async(GetState.Request())
                while not state.done():
                    check_stop()
                    if time.monotonic() > wait_deadline:
                        raise TimeoutError(f"{server} state unavailable")
                    rclpy.spin_once(helper, timeout_sec=0.05)
                if state.result().current_state.label == "active":
                    break
                time.sleep(0.1)
            helper.destroy_client(client)
        while not navigator.follow_waypoints_client.wait_for_server(timeout_sec=0.2):
            check_stop()
            if time.monotonic() > wait_deadline:
                raise TimeoutError("FollowWaypoints server unavailable")
        if cancelled[0]:
            raise RuntimeError("cancelled_by_operator")

        # Convert every WGS84 goal via /fromLL exactly like Wildboar's logged_waypoint_follower.py
        pose_goals: list[PoseStamped] = []
        probes = []
        if len(goals) == 1:
            # A single mapped point has no direction. Probe both axes without
            # adding any waypoint to the mission or the dispatched poses.
            from .geometry import xy_to_ll
            for east, north in ((2., 0.), (0., 2.)):
                lat, lon = xy_to_ll(east, north, goals[0]["latitude"], goals[0]["longitude"])
                probes.append(dict(latitude=lat, longitude=lon, goal_index=-1))
        for g in goals + probes:
            check_stop()
            req = FromLL.Request()
            req.ll_point.latitude = float(g["latitude"])
            req.ll_point.longitude = float(g["longitude"])
            req.ll_point.altitude = 0.0
            future = fromll_client.call_async(req)
            req_deadline = time.monotonic() + 5.0
            while not future.done():
                check_stop()
                rclpy.spin_once(helper, timeout_sec=0.05)
                if time.monotonic() > req_deadline:
                    raise TimeoutError(f"/fromLL timed out on goal {g['goal_index']}")
            resp = future.result()
            if resp is None or not (
                math.isfinite(resp.map_point.x) and math.isfinite(resp.map_point.y)
            ):
                raise RuntimeError(f"/fromLL returned non-finite map coordinates for goal {g['goal_index']}")
            if g["goal_index"] == -1:
                g.update(map_x=resp.map_point.x, map_y=resp.map_point.y)
                continue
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
                    "source_indices": g["source_indices"],
                    "latitude": g["latitude"],
                    "longitude": g["longitude"],
                    "frame_id": pose.header.frame_id,
                    "pose_stamp_ns": pose.header.stamp.sec * 10**9 + pose.header.stamp.nanosec,
                    "quaternion_xyzw": [g["qx"], g["qy"], g["qz"], g["qw"]],
                    "map_x": pose.pose.position.x,
                    "map_y": pose.pose.position.y,
                    "yaw": float(g["yaw"]),
                }
            )

        summary["enu_registration_max_m"] = verify_map_alignment(map_goals_meta + probes)
        _emit("connecting", 0, "Waiting for fresh GNSS", map_goals_meta)
        deadline = time.monotonic() + fromll_timeout_s
        while not healthy():
            check_stop()
            if time.monotonic() > deadline:
                raise TimeoutError("No fresh GNSS fix before dispatch")
            rclpy.spin_once(helper, timeout_sec=0.05)
        check_stop()
        summary.update(dispatch_ns=helper.get_clock().now().nanoseconds, accepted=False,
                       goal_transitions=[], min_spacing_m=min_spacing_m)
        _dispatch(navigator, pose_goals)
        active = True
        summary["accepted"] = True
        _emit("running", 0, "Following GPS waypoints via Nav2", map_goals_meta)

        last_wp = 0
        last_emit = 0.0
        while not navigator.isTaskComplete():
            # Check every delivered fix, even when a recovery follows in the same drain.
            for tick in range(11):
                rclpy.spin_once(helper, timeout_sec=0.05 if tick == 0 else 0.0)
                check_stop()
                if not healthy():
                    raise RuntimeError("Invalid or stale GNSS during navigation")
            fb = navigator.getFeedback()
            if fb is not None and hasattr(fb, "current_waypoint"):
                last_wp = int(fb.current_waypoint)
                transitions = summary["goal_transitions"]
                if not transitions or transitions[-1]["index"] != last_wp:
                    transitions.append({"index": last_wp, "observed_ns": helper.get_clock().now().nanoseconds})
            now = time.monotonic()
            if now - last_emit >= 0.4:
                _emit("running", last_wp, f"Executing GPS waypoint {last_wp + 1}/{len(goals)}", map_goals_meta)
                last_emit = now

        summary["terminal_ns"] = helper.get_clock().now().nanoseconds
        active = False
        # Drain final GNSS fix so trace reaches the terminal waypoint cleanly
        for _ in range(15):
            rclpy.spin_once(helper, timeout_sec=0.02)
        if last_fix is not None and (not trace_wgs84 or trace_wgs84[-1] != last_fix):
            trace_wgs84.append(last_fix)

        res = navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            _check_waypoint_result(navigator)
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
        if isinstance(exc, TimeoutError):
            status_out = "TIMEOUT"
        if active:
            try:
                confirmed = _cancel_confirmed(navigator, TaskResult.CANCELED)
            except Exception:
                confirmed = False
            if not confirmed:
                status_out = "FAILED"
                exc = RuntimeError(f"{exc}. Nav2 stop unconfirmed, check emergency stop")
        summary.update(
            status=status_out,
            reason=str(exc),
            elapsed_wall_s=round(time.monotonic() - start_wall, 3),
            goals_map=map_goals_meta,
            trace_wgs84=trace_wgs84,
        )
        _emit(status_out.lower(), summary["completed_goals"], str(exc), map_goals_meta)
    finally:
        summary.setdefault("terminal_ns", helper.get_clock().now().nanoseconds)
        signal.signal(signal.SIGTERM, prev_sigterm)
        signal.signal(signal.SIGINT, prev_sigint)
        try:
            helper.destroy_node()
        except Exception:
            pass
        try:
            navigator.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()
        _write_json_atomic(result_path, summary)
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
