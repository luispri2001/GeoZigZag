"""Sensor-only, bounded adaptive headland reconnaissance. No mission authorization."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

from geozigzag.auto_recon import row_sq_to_wgs84, survey_angle_to_enu_rad


class _ReconCancelled(Exception):
    """Raised cleanly when the operator cancels active reconnaissance."""


def _write_json_atomic(path: Path, payload: dict) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(
        json.dumps(payload, indent=2, allow_nan=False, default=lambda val: val.tolist()),
        encoding="utf-8",
    )
    tmp.replace(path)


def _project_rows_wgs84(current_fit: dict, anchor: dict | None) -> list[list[list[float]]]:
    if not anchor or not anchor.get("origin_wgs84"):
        return []
    offsets = current_fit.get("offsets_m") or []
    spans = current_fit.get("spans_m") or []
    if len(offsets) != len(spans) or not offsets:
        return []
    psi = survey_angle_to_enu_rad(
        float(current_fit.get("angle_rad", 0.0)), float(anchor["origin_yaw_enu_rad"])
    )
    return [
        [row_sq_to_wgs84(float(s), float(q), anchor["origin_wgs84"], psi) for s in span]
        for q, span in zip(offsets, spans)
    ]


def limits(n, travel, elapsed, *, max_views=20, max_travel=4.0, max_elapsed=240.0):
    return n >= max_views or travel >= max_travel or elapsed >= max_elapsed


def _local_ground_offset(s_vals, z_vals):
    """Estimate local bare-soil elevation along s when soil returns exist."""
    if len(z_vals) < 25:
        return np.zeros_like(z_vals)
    q15 = float(np.percentile(z_vals, 15))
    if q15 > 0.06 or q15 < -0.20:
        return np.zeros_like(z_vals)
    out = np.zeros_like(z_vals)
    s_min = float(np.min(s_vals))
    s_max = float(np.max(s_vals))
    edges = np.arange(s_min, s_max + 0.85, 0.8)
    for lo, hi in zip(edges, edges[1:]):
        m = (s_vals >= lo) & (s_vals < hi)
        if np.count_nonzero(m) >= 15:
            base = float(np.percentile(z_vals[m], 15))
            if -0.15 <= base <= 0.12:
                out[m] = base
    return out


def coverage(views, current, previous, *, ground_z_tol_m=0.025, require_bilateral=False):
    """Check stability, support, bilateral coverage, and visible bare ground past both outer edges."""
    offsets = np.asarray(current.get("offsets_m", []), dtype=float)
    result = dict(
        ready=False,
        edge_coverage=[0.0, 0.0],
        stable=False,
        bilateral_fraction=0.0,
        bilateral_all=False,
        interior_bilateral=False,
    )
    if len(offsets) < 2:
        return result
    a = float(current["angle_rad"])
    d = np.array([math.cos(a), math.sin(a)])
    n = np.array([-d[1], d[0]])
    diffs = np.diff(offsets)
    pitch = float(np.median(diffs))
    spans = current.get("spans_m", [])
    if pitch <= 0 or len(spans) != len(offsets):
        return result
    first_edge_margin = min(1.20, float(diffs[0]))
    last_edge_margin = min(1.20, float(diffs[-1]))
    start = max(b[0] for b in spans)
    common = min(b[1] for b in spans) - start
    result.update(common_span_m=float(common), pitch_m=pitch)
    points = np.concatenate([v["points"] for v in views if len(v["points"])])
    xy = points[:, :2]
    s = xy @ d
    q = xy @ n
    z = points[:, 2].astype(float)
    if ground_z_tol_m > 0.03:
        z_rel = z - _local_ground_offset(s, z)
    else:
        z_rel = z
    occ_z = max(0.04, ground_z_tol_m + 0.015) if ground_z_tol_m > 0.03 else 0.04
    window = (s >= start) & (s < start + 0.8)
    for i, edge in enumerate([offsets[0] - first_edge_margin, offsets[-1] + last_edge_margin]):
        mask = window & (np.abs(q - edge) < 0.15)
        ground = s[mask & (np.abs(z_rel) <= ground_z_tol_m)]
        occupied = np.count_nonzero(mask & (z_rel > occ_z))
        result["edge_coverage"][i] = (
            0.0 if occupied >= 3 else len(np.unique(np.floor((ground - start) / 0.1))) / 8.0
        )
    old = np.asarray(previous.get("offsets_m", []), dtype=float)
    stable = (
        len(old) == len(offsets)
        and float(np.max(np.abs(offsets - old))) < 0.06
        and abs(math.remainder(a - float(previous.get("angle_rad", 0.0)), math.tau)) < math.radians(3)
    )
    qs_visited = [float(np.dot(v["pose"][:2], n)) for v in views]
    baseline = float(np.ptp(qs_visited)) if qs_visited else 0.0
    bilateral_flags = [bool(b) for b in current.get("bilateral", [])]
    if len(bilateral_flags) == len(offsets):
        bilateral_frac = float(np.mean(bilateral_flags))
        bilateral_all = all(bilateral_flags)
        interior = bilateral_flags[1:-1] if len(bilateral_flags) > 2 else bilateral_flags
        interior_bilateral = all(interior)
    else:
        bilateral_frac = 0.0
        bilateral_all = False
        interior_bilateral = False
    result.update(
        stable=bool(stable),
        baseline_m=baseline,
        q_min_visited=float(min(qs_visited)) if qs_visited else 0.0,
        q_max_visited=float(max(qs_visited)) if qs_visited else 0.0,
        bilateral_fraction=bilateral_frac,
        bilateral_all=bilateral_all,
        interior_bilateral=interior_bilateral,
    )
    bilateral_ok = (not require_bilateral) or (
        interior_bilateral and sum(bilateral_flags) >= max(2, len(offsets) - 1)
    )
    result["ready"] = bool(
        stable
        and current.get("reliable")
        and min(current["support"]) >= 2
        and max(current["uncertainty_m"]) <= 0.05
        and common >= 0.8
        and baseline >= 0.5
        and min(result["edge_coverage"]) >= 0.75
        and bilateral_ok
    )
    return result


def move(sensor, out, seq, delta, step, deadline, *, cancel_flag=None):
    """One relative correction using the isolated Phase 3B headland mover."""
    import rclpy
    from .terrain_drive import _validate_simulation_environment, _stop_process

    if getattr(sensor, "_use_sim_time", True):
        _validate_simulation_environment()
    cmd = getattr(sensor, "_topics", {}).get("cmd_vel", "/wildboar_sim/cmd_vel")
    # Note: Nav2 velocity_smoother/controller_server may advertise cmd_vel while idle,
    # so only reject if an active non-mover publisher appears during reconnaissance,
    # or check subscriber exists. Keep strict check when no Nav2 is running.
    if sensor.count_subscribers(cmd) < 1:
        raise RuntimeError(f"No cmd_vel subscriber available on {cmd}")
    if step and (abs(delta) > 0.015 or not 0 < step <= 0.85):
        raise ValueError("Translation requires a fresh forward check")
    log_path = out / f"move_{seq:02}.log"
    child_env = os.environ.copy()
    if getattr(sensor, "_topics", None):
        child_env["GZZ_CMD_VEL_TOPIC"] = sensor._topics["cmd_vel"]
        child_env["GZZ_ODOM_TOPIC"] = sensor._topics["odom"]
        child_env["GZZ_GNSS_TOPIC"] = sensor._topics["gnss"]
        child_env["GZZ_IMU_TOPIC"] = sensor._topics["imu"]
    child_env["GZZ_USE_SIM_TIME"] = "1" if getattr(sensor, "_use_sim_time", True) else "0"
    with log_path.open("x") as log:
        proc = subprocess.Popen(
            [
                sys.executable, "-m", "experiments.phase3b.active_move",
                "--delta-rad", f"{float(delta):.6f}",
                "--step-m", f"{float(step):.6f}",
                "--timeout-s", "25.0",
            ],
            env=child_env,
            start_new_session=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            end = min(deadline, time.monotonic() + 45.0)
            while proc.poll() is None:
                rclpy.spin_once(sensor, timeout_sec=0.05)
                if cancel_flag is not None and cancel_flag[0]:
                    raise _ReconCancelled("cancelled_by_operator")
                if time.monotonic() > end:
                    raise RuntimeError("Motion deadline exceeded")
            if proc.returncode:
                raise RuntimeError(f"Headland mover stopped at action {seq} (rc={proc.returncode})")
        finally:
            _stop_process(proc)


def _crop_facing_views(views, heading_rad):
    selected = [
        v for v in views
        if abs(math.remainder(float(v["pose"][2]) - heading_rad, math.tau)) <= 0.75
    ]
    return selected if len(selected) >= 2 else views


def _choose_initial_side(q_now, offsets, edge_cov):
    if edge_cov[0] >= 0.75 and edge_cov[1] < 0.75:
        return 1
    if edge_cov[1] >= 0.75 and edge_cov[0] < 0.75:
        return -1
    if len(offsets) >= 2:
        # Finish the nearer outer edge first to minimize headland backtracking.
        dist_neg = abs(q_now - offsets[0])
        dist_pos = abs(offsets[-1] - q_now)
        return -1 if dist_neg <= dist_pos else 1
    return 1


def run(
    out,
    *,
    max_views=44,
    max_travel=13.0,
    max_elapsed=300.0,
    ground_z_tol_m=0.075,
    min_observable_x_m=0.52,
    fov_half_tan=0.78,
    robot_ns=None,
    use_sim_time=None,
    anchor_timeout_s=30.0,
):
    import rclpy
    from .active_sensor import Sensor, _env_use_sim_time
    from .active_fit import fit
    from .active_safety import check
    from .terrain_drive import _validate_simulation_environment

    sim_time = _env_use_sim_time() if use_sim_time is None else bool(use_sim_time)
    if not math.isfinite(float(anchor_timeout_s)) or anchor_timeout_s <= 0:
        raise ValueError("anchor_timeout_s must be a positive finite duration")
    if sim_time:
        _validate_simulation_environment()
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if (out / "decision.json").exists():
        raise FileExistsError(f"Refusing to overwrite existing reconnaissance output: {out}")
    rclpy.init(args=[])
    sensor = Sensor(out, robot_ns=robot_ns, use_sim_time=sim_time)
    start = time.monotonic()
    cancel_flag = [False]
    prev_sigterm = signal.getsignal(signal.SIGTERM)
    prev_sigint = signal.getsignal(signal.SIGINT)

    def _handle_cancel(_signum, _frame):
        cancel_flag[0] = True

    signal.signal(signal.SIGTERM, _handle_cancel)
    signal.signal(signal.SIGINT, _handle_cancel)

    views = []
    report = dict(
        status="abstained",
        reason="budget",
        history=[],
        mission_approved=False,
        single_view_fit=None,
        final_fit=None,
        geographic_anchor=None,
        policy="committed_adaptive_bilateral_sweep",
        budgets=dict(max_views=max_views, max_travel=max_travel, max_elapsed=max_elapsed,
                     anchor_timeout_s=min(float(anchor_timeout_s), float(max_elapsed))),
    )
    progress_path = out / "progress.json"

    def _emit_progress(status_label: str, reason_label: str, current_fit: dict | None = None, evidence_dict: dict | None = None) -> None:
        views_ll = [v["pose_wgs84"] for v in views if v.get("pose_wgs84") is not None]
        last_view = views[-1] if views else None
        offsets = (current_fit or {}).get("offsets_m") or []
        bilateral = (current_fit or {}).get("bilateral") or []
        payload = {
            "status": status_label,
            "reason": reason_label,
            "observations": len(views),
            "max_views": max_views,
            "travel_m": round(travel, 4),
            "max_travel_m": max_travel,
            "elapsed_wall_s": round(time.monotonic() - start, 3),
            "max_elapsed_s": max_elapsed,
            "geographic_anchor": sensor.geographic_anchor,
            "anchor_timeout_remaining_s": (evidence_dict or {}).get("anchor_timeout_remaining_s"),
            "live_pose_wgs84": last_view.get("pose_wgs84") if last_view else None,
            "live_yaw_enu_rad": last_view.get("yaw_enu_rad") if last_view else None,
            "views_wgs84": views_ll,
            "detected_rows_count": len(offsets),
            "bilateral_rows_count": sum(1 for flag in bilateral if flag),
            "edge_coverage": (evidence_dict or {}).get("edge_coverage", [0.0, 0.0]),
            "longitudinal": report.get("longitudinal"),
            "ready": bool((evidence_dict or {}).get("ready", False)
                          and (report.get("longitudinal") or {}).get("status") == "confirmed_observed"),
            "current_rows_wgs84": _project_rows_wgs84(current_fit or {}, sensor.geographic_anchor),
        }
        _write_json_atomic(progress_path, payload)

    previous = {}
    travel = 0.0
    sweep_dir = None
    done_sides: set[int] = set()
    crop_view_qs: list[float] = []
    heading = 0.0
    last_step = 0.0
    confirm_turns = 0
    flank = None
    _emit_progress("waiting_for_geographic_anchor", "waiting_for_gnss_imu")
    try:
        anchor_ready = sensor.wait_for_geographic_anchor(
            timeout_s=min(float(anchor_timeout_s), float(max_elapsed)),
            is_cancelled=lambda: cancel_flag[0],
            on_wait=lambda reason, remaining: _emit_progress(
                "waiting_for_geographic_anchor", reason,
                evidence_dict={"anchor_timeout_remaining_s": round(remaining, 3)},
            ),
        )
        if cancel_flag[0] or not anchor_ready:
            if cancel_flag[0]:
                raise _ReconCancelled("cancelled_while_waiting_for_geographic_anchor")
            raise TimeoutError("GNSS/IMU geographic anchor unavailable before timeout")
        report["geographic_anchor"] = sensor.geographic_anchor
        _emit_progress("running", "geographic_anchor_ready")
        while not limits(
            len(views), travel, time.monotonic() - start,
            max_views=max_views, max_travel=max_travel, max_elapsed=max_elapsed,
        ):
            if cancel_flag[0]:
                raise _ReconCancelled("cancelled_by_operator")
            try:
                v = sensor.observe(len(views), is_cancelled=lambda: cancel_flag[0])
            except InterruptedError:
                if cancel_flag[0]:
                    raise _ReconCancelled("cancelled_while_waiting_for_sensor_bundle")
                raise
            if views:
                travel += math.dist(v["pose"][:2], views[-1]["pose"][:2])
            views.append(v)
            if sensor.geographic_anchor is not None:
                report["geographic_anchor"] = sensor.geographic_anchor

            # Capture diagnostic single-view fit on view 0 for multiperspective ablation (Objective B).
            if len(views) == 1:
                try:
                    report["single_view_fit"] = fit(
                        [dict(points=v["local"], pose=v["pose"], stamp_s=v["stamp_s"])]
                    )
                except ValueError as exc:
                    report["single_view_fit"] = dict(reliable=False, reason=str(exc), offsets_m=[])

            fit_views = _crop_facing_views(views, heading)
            try:
                current = fit(
                    [dict(points=o["local"], pose=o["pose"], stamp_s=o["stamp_s"]) for o in fit_views]
                )
            except ValueError as exc:
                current = dict(reliable=False, reason=str(exc), offsets_m=[], angle_rad=heading)

            if len(current.get("offsets_m", [])) >= 2:
                heading = float(current["angle_rad"])

            normal = np.array([-math.sin(heading), math.cos(heading)])
            q_now = float(np.dot(v["pose"][:2], normal))
            yaw = float(v["pose"][2])
            if abs(math.remainder(yaw - heading, math.tau)) <= 0.75:
                crop_view_qs.append(q_now)

            evidence = coverage(
                views, current, previous,
                ground_z_tol_m=ground_z_tol_m,
                require_bilateral=True,
            )
            item = dict(
                view=len(views),
                stamp_s=v["stamp_s"],
                pose=list(v["pose"]),
                pose_wgs84=v.get("pose_wgs84"),
                yaw_enu_rad=v.get("yaw_enu_rad"),
                pose_source=v.get("pose_source", "unknown"),
                q_m=round(q_now, 4),
                travel_m=round(travel, 4),
                crop_views=len(fit_views),
                fit=current,
                coverage=evidence,
            )
            report["history"].append(item)
            report["final_fit"] = current
            previous = current
            _emit_progress(
                "running",
                f"observation_{len(views)}",
                current_fit=current,
                evidence_dict=evidence,
            )

            offsets = current.get("offsets_m", [])
            bilateral = current.get("bilateral", [])
            edge_cov = evidence["edge_coverage"]
            if len(offsets) >= 2:
                if edge_cov[0] >= 0.75 and (
                    evidence["q_min_visited"] <= offsets[0] - 0.15
                    or (len(bilateral) >= 1 and bilateral[0])
                ):
                    done_sides.add(-1)
                if edge_cov[1] >= 0.75 and (
                    evidence["q_max_visited"] >= offsets[-1] + 0.15
                    or (len(bilateral) >= 1 and bilateral[-1])
                ):
                    done_sides.add(1)

            if sim_time and os.environ.get("GZZ_VIEW_ZERO_ONLY") == "1":
                report.update(status="diagnostic_only", reason="stationary_view_zero")
                break
            if evidence["ready"] or flank is not None:
                from geozigzag.longitudinal import assess
                from .active_sensor import DEPTH_MAX_M
                from .flank import Flank

                endpoint = assess(current, views, DEPTH_MAX_M)
                item["longitudinal"] = report["longitudinal"] = endpoint
                if (flank is None and sim_time and os.environ.get("GZZ_FLANK") == "1"
                        and endpoint["status"] != "confirmed_observed"):
                    flank = Flank.begin(current, v["pose"])
                    report["policy"] = "adaptive_exterior_survey"
                if flank is not None:
                    action = flank.action(
                        v, current, endpoint, max_travel - travel,
                        min_observable_x_m=min_observable_x_m, fov_half_tan=fov_half_tan,
                        ground_z_tol_m=ground_z_tol_m,
                    )
                    item["exterior_action"] = action
                    _emit_progress("running", action["reason"], current, evidence)
                    if action.get("complete"):
                        if evidence["ready"] and endpoint["status"] == "confirmed_observed":
                            report.update(status="provisional_geometry", reason="observed_end_and_returned")
                        else:
                            report["reason"] = "unconfirmed_after_return"
                        break
                    if "step_m" not in action or len(views) >= max_views:
                        report["reason"] = action["reason"] if "step_m" not in action else "view_budget"
                        break
                    move(sensor, out, len(views), action["turn_rad"], action["step_m"],
                         start + max_elapsed, cancel_flag=cancel_flag)
                    continue
                report.update(
                    status="provisional_geometry",
                    reason="stable bilateral observed support and confirmed outer edges",
                )
                break
            if limits(
                len(views), travel, time.monotonic() - start,
                max_views=max_views, max_travel=max_travel, max_elapsed=max_elapsed,
            ):
                break

            step = 0.0
            target = yaw
            if len(views) == 1:
                target = math.remainder(heading + math.radians(32.0), math.tau)
            elif len(views) == 2:
                target = math.remainder(heading - math.radians(32.0), math.tau)
            else:
                nearest_crop_q = min((abs(q_now - qv) for qv in crop_view_qs), default=9.9)
                facing_crop = abs(math.remainder(yaw - heading, math.tau)) <= 0.25
                if last_step > 0.0 and nearest_crop_q >= 0.45 and not facing_crop:
                    # Entered new lateral headland territory: turn to crop and observe.
                    target = heading
                else:
                    turning_to_crop = False
                    if sweep_dir is None or sweep_dir in done_sides:
                        remaining = [s for s in (-1, 1) if s not in done_sides]
                        if not remaining:
                            if not facing_crop:
                                target = heading
                                turning_to_crop = True
                            else:
                                # Both edges done and already facing crop; check if any row still needs bilateral view.
                                missing_side = None
                                if len(offsets) >= 2 and len(bilateral) == len(offsets):
                                    for idx, is_bi in enumerate(bilateral):
                                        if not is_bi:
                                            missing_side = 1 if q_now < offsets[idx] else -1
                                            break
                                if missing_side is None or travel >= max_travel - 0.4:
                                    if (
                                        current.get("reliable")
                                        and not evidence["stable"]
                                        and confirm_turns < 1
                                    ):
                                        confirm_turns += 1
                                        target = math.remainder(heading + math.radians(18.0), math.tau)
                                        turning_to_crop = True
                                    else:
                                        report["reason"] = "edges_verified_without_full_readiness"
                                        break
                                else:
                                    sweep_dir = missing_side
                        elif len(remaining) == 2:
                            sweep_dir = _choose_initial_side(q_now, offsets, edge_cov)
                        else:
                            sweep_dir = remaining[0]

                    if sweep_dir is not None and not turning_to_crop:
                        transit_yaw = math.remainder(heading + sweep_dir * (math.pi / 2.0), math.tau)
                        if abs(math.remainder(transit_yaw - yaw, math.tau)) > 0.12:
                            target = transit_yaw
                        else:
                            target = yaw
                            # Longer stride while transiting back across already-observed headland.
                            next_q_est = q_now + sweep_dir * 0.75
                            in_visited = bool(crop_view_qs) and (
                                min(crop_view_qs) + 0.15 <= next_q_est <= max(crop_view_qs) - 0.15
                            )
                            desired_steps = (0.85, 0.50) if in_visited else (0.75, 0.40)
                            chosen_step = 0.0
                            gate = None
                            for cand in desired_steps:
                                cand_clamped = min(cand, max_travel - travel)
                                if cand_clamped < 0.15:
                                    continue
                                gate = check(
                                    v["local"],
                                    cand_clamped,
                                    min_observable_x_m=min_observable_x_m,
                                    fov_half_tan=fov_half_tan,
                                    ground_z_tol_m=ground_z_tol_m,
                                )
                                if gate["safe"]:
                                    chosen_step = cand_clamped
                                    break
                            item["safety"] = gate
                            if chosen_step > 0.0:
                                step = chosen_step
                            else:
                                done_sides.add(sweep_dir)
                                remaining = [s for s in (-1, 1) if s not in done_sides]
                                if not remaining:
                                    report["reason"] = "insufficient observed free space on both headland sides"
                                    break
                                sweep_dir = remaining[0]
                                target = math.remainder(heading + sweep_dir * (math.pi / 2.0), math.tau)

            delta = math.remainder(target - yaw, math.tau)
            if abs(delta) <= 0.015 and step <= 0.0:
                report["reason"] = "no_productive_motion_available"
                break
            item.update(
                step_m=round(step, 4),
                turn_rad=round(delta, 4),
                sweep_dir=sweep_dir,
                done_sides=sorted(done_sides),
            )
            last_step = step
            move(sensor, out, len(views), delta, step, start + max_elapsed, cancel_flag=cancel_flag)
    except _ReconCancelled as exc:
        report.update(status="cancelled", reason=str(exc))
    except Exception as exc:
        report.update(status="failed_safe", reason=str(exc))
        raise
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        signal.signal(signal.SIGINT, prev_sigint)
        report.update(
            elapsed_wall_s=round(time.monotonic() - start, 3),
            travel_m=round(travel, 4),
            observations=len(views),
            done_sides=sorted(done_sides),
        )
        if sensor.geographic_anchor is not None:
            report["geographic_anchor"] = sensor.geographic_anchor
        if (report.get("final_fit") or {}).get("spans_m") and report["status"]=="provisional_geometry":
            from geozigzag.longitudinal import assess
            from .active_sensor import DEPTH_MAX_M
            report["longitudinal"]=assess(report["final_fit"],views,DEPTH_MAX_M)
        last_cov = report["history"][-1]["coverage"] if report["history"] else {}
        _emit_progress(report["status"], report["reason"], report.get("final_fit"), last_cov)
        _write_json_atomic(out / "decision.json", report)
        sensor.destroy_node()
        rclpy.try_shutdown()
    return report


def _cli(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--max-views", type=int, default=44)
    parser.add_argument("--max-travel", type=float, default=13.0)
    parser.add_argument("--max-elapsed", type=float, default=300.0)
    parser.add_argument("--anchor-timeout", type=float, default=30.0)
    parser.add_argument("--robot-ns", default=None)
    args = parser.parse_args(argv)
    run(
        args.out.resolve(),
        max_views=args.max_views,
        max_travel=args.max_travel,
        max_elapsed=args.max_elapsed,
        robot_ns=args.robot_ns,
        anchor_timeout_s=args.anchor_timeout,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
