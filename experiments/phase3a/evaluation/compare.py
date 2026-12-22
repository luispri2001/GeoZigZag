"""Private scoring for Phase 3A experiments. No route modification."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np
from pyproj import Geod
from shapely.geometry import LineString
import yaml

from .swept import validate

_DEFAULT_SCENARIO_YAML = Path(__file__).resolve().parents[1] / "nominal.yaml"


def transform(points, origin, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + origin


def lateral(a, b):
    # Interpolate lines by common longitudinal station, independent of waypoint density.
    a, b = map(np.asarray, (a, b))
    u = a[-1] - a[0]
    length = np.linalg.norm(u)
    if length <= 1e-12:
        raise ValueError("Zero-length reference line")
    u = u / length
    v = np.array([-u[1], u[0]])
    t = (b - a[0]) @ u
    if np.any(np.diff(t) <= 0):
        raise ValueError("Nonmonotone or reversed aisle")
    lo, hi = max(0, t[0]), min(length, t[-1])
    if hi <= lo:
        raise ValueError("No matching longitudinal support")
    e = np.interp(np.linspace(lo, hi, 1 + math.ceil((hi - lo) / .02)), t, (b - a[0]) @ v)
    return dict(
        overlap_m=float(hi - lo),
        rmse_m=float(np.sqrt(np.mean(e ** 2))),
        mean_abs_m=float(np.mean(abs(e))),
        max_abs_m=float(max(abs(e))),
        p95_m=float(np.percentile(abs(e), 95)),
        bias_m=float(np.mean(e)),
        entry_error_m=math.dist(a[0], b[0]),
        exit_error_m=math.dist(a[-1], b[-1]),
        angle_error_deg=math.degrees(math.atan2((b[-1] - b[0]) @ v, t[-1] - t[0])),
    )


def _true_row_segment(row: dict[str, Any]) -> np.ndarray:
    start_obj = row.get("start") or row.get("theoretical_start")
    end_obj = row.get("end") or row.get("theoretical_end")
    p0 = [float(v) for v in start_obj["field_m"][:2]]
    p1 = [float(v) for v in end_obj["field_m"][:2]]
    x0, x1 = sorted((p0[0], p1[0]))
    if x0 >= x1 and row.get("theoretical_start") and row.get("theoretical_end"):
        x0, x1 = sorted((
            float(row["theoretical_start"]["field_m"][0]),
            float(row["theoretical_end"]["field_m"][0]),
        ))
    if "field_offset_m" in row and row["field_offset_m"] is not None:
        y = float(row["field_offset_m"])
        return np.array([[x0, y], [x1, y]], dtype=float)
    return np.array([p0, p1], dtype=float)


def _safe_aligned_lateral(ref: np.ndarray, cand: np.ndarray) -> dict[str, Any] | None:
    ref = np.asarray(ref, dtype=float)
    cand = np.asarray(cand, dtype=float)
    if len(ref) < 2 or len(cand) < 2:
        return None
    aligned = cand if (cand[-1] - cand[0]) @ (ref[-1] - ref[0]) >= 0 else cand[::-1]
    try:
        return lateral(ref, aligned)
    except ValueError:
        return None


def _match_segments_by_y(refs: list[np.ndarray], cands: list[np.ndarray]) -> list[tuple[np.ndarray, np.ndarray]]:
    if not refs or not cands:
        return []
    if len(refs) == len(cands):
        return list(zip(refs, cands))
    used_refs: set[int] = set()
    used_cands: set[int] = set()
    pairs: list[tuple[float, int, int]] = []
    for i, r in enumerate(refs):
        ry = float(np.mean(r[:, 1]))
        for j, c in enumerate(cands):
            cy = float(np.mean(c[:, 1]))
            pairs.append((abs(ry - cy), i, j))
    pairs.sort(key=lambda item: item[0])
    chosen: list[tuple[int, int]] = []
    for _dist, i, j in pairs:
        if i not in used_refs and j not in used_cands:
            used_refs.add(i)
            used_cands.add(j)
            chosen.append((i, j))
    chosen.sort(key=lambda ij: float(np.mean(refs[ij[0]][:, 1])))
    return [(refs[i], cands[j]) for i, j in chosen]


def compare_scenario(
    *,
    a_path: str | Path,
    output_dir: str | Path,
    survey_dir: str | Path,
    candidate_path: str | Path | None = None,
    replay_dir: str | Path | None = None,
    fixes_path: str | Path | None = None,
    fixes_dir: str | Path | None = None,
    scenario_yaml: str | Path | None = None,
) -> dict[str, Any]:
    def read(path: Path) -> Any:
        return json.loads(path.read_text(encoding="utf-8"))

    a_file = Path(a_path)
    if candidate_path is not None:
        cand_file = Path(candidate_path)
        if cand_file.is_dir():
            cand_file = cand_file / "candidate_imu.json"
    elif replay_dir is not None:
        rp = Path(replay_dir)
        cand_file = rp if rp.is_file() else rp / "candidate_imu.json"
    else:
        raise ValueError("candidate_path or replay_dir is required")

    if fixes_path is not None:
        fix_file = Path(fixes_path)
        if fix_file.is_dir():
            fix_file = fix_file / "corner_fixes.json"
    elif fixes_dir is not None:
        fp = Path(fixes_dir)
        fix_file = fp if fp.is_file() else fp / "corner_fixes.json"
    else:
        raise ValueError("fixes_path or fixes_dir is required")

    surv_path = Path(survey_dir)
    gt_file = surv_path if surv_path.is_file() else (
        surv_path / "world/ground_truth.json"
        if (surv_path / "world/ground_truth.json").is_file()
        else surv_path / "ground_truth.json"
    )
    out_dir = Path(output_dir)

    a = read(a_file)
    cand_raw = read(cand_file)
    gt = read(gt_file)
    data = read(fix_file)

    if any(p["canopy_collision"] for p in gt["plants"]):
        raise ValueError("Physical mesh evaluation unsupported")

    angle = math.radians(gt["field"]["heading_deg"])
    origin = gt["origin"]
    az, _, d = Geod(ellps="WGS84").inv(
        origin["longitude_deg"], origin["latitude_deg"], *data["origin_lat_lon"][::-1]
    )
    enu = np.array([d * math.sin(math.radians(az)), d * math.cos(math.radians(az))]) + data["initial"]["enu_m"]
    station = transform([enu], (0, 0), -angle)[0]
    yaw = float(data["initial"]["yaw_rad"] - angle)

    def field(points):
        return transform(points, station, yaw)

    b_planner = cand_raw.get("planner") if isinstance(cand_raw, dict) and "planner" in cand_raw else cand_raw
    b_geom_sec = (cand_raw.get("geometry") or {}) if isinstance(cand_raw, dict) else {}
    gm = (
        ((b_planner or {}).get("geometry_model") if isinstance(b_planner, dict) else None)
        or b_geom_sec.get("geometry_model")
        or {}
    )
    partial = b_geom_sec.get("partial_estimates") or {}
    diag = b_geom_sec.get("diagnostics") or {}

    raw_walls = gm.get("walls") or partial.get("wall_candidates") or diag.get("walls") or []
    walls: list[np.ndarray] = []
    for w in raw_walls:
        pts = w.get("endpoints_xy_odom_m") if isinstance(w, dict) else None
        if pts is not None and len(pts) >= 2:
            walls.append(np.asarray(field(pts), dtype=float))
    walls.sort(key=lambda r: float(np.mean(r[:, 1])))

    truth = sorted([_true_row_segment(w) for w in gt["rows"]], key=lambda r: float(np.mean(r[:, 1])))
    row_errors: list[dict[str, Any]] = []
    if len(walls) == len(truth) and walls:
        for t, r in zip(truth, walls):
            err = _safe_aligned_lateral(t, r)
            if err is not None:
                row_errors.append(err)
    elif walls and truth:
        for t, r in _match_segments_by_y(truth, walls):
            err = _safe_aligned_lateral(t, r)
            if err is not None:
                row_errors.append(err)

    true_wall_count = len(truth)
    true_lane_count = int(gt.get("lane_count", max(0, len(truth) - 1)))
    b_wall_count = (
        gm.get("wall_count")
        if gm.get("wall_count") is not None
        else (partial.get("wall_count") if partial.get("wall_count") is not None else len(walls))
    )
    b_lane_count = (
        gm.get("lane_count")
        if gm.get("lane_count") is not None
        else (partial.get("lane_count_from_walls") if partial.get("lane_count_from_walls") is not None else max(0, len(walls) - 1))
    )
    wall_count_error = int(b_wall_count) - true_wall_count
    lane_count_error = int(b_lane_count) - true_lane_count

    true_gaps = [
        float(lane["row_spacing_m"])
        for lane in gt.get("lanes", [])
        if isinstance(lane, dict) and lane.get("row_spacing_m") is not None
    ]
    if not true_gaps and len(truth) >= 2:
        true_gaps = [float(np.mean(b_r[:, 1]) - np.mean(a_r[:, 1])) for a_r, b_r in zip(truth, truth[1:])]
    true_spacing_m = float(np.median(true_gaps)) if true_gaps else None

    b_spacing_m = gm.get("row_spacing_m")
    if b_spacing_m is None:
        b_spacing_m = partial.get("spacing_median_m")
    if b_spacing_m is None:
        b_spacing_m = partial.get("spacing_mean_m")
    if b_spacing_m is None and len(walls) >= 2:
        wall_ys = sorted(float(np.mean(w[:, 1])) for w in walls)
        b_spacing_m = float(np.median(np.diff(wall_ys)))
    spacing_error_m = (
        float(float(b_spacing_m) - true_spacing_m)
        if (b_spacing_m is not None and true_spacing_m is not None)
        else None
    )

    b_dir_deg = gm.get("row_direction_deg")
    if b_dir_deg is None:
        b_dir_deg = (partial.get("row_direction") or {}).get("value_deg")
    if b_dir_deg is not None:
        direction_error_deg: float | None = float((90.0 - float(b_dir_deg) + math.degrees(yaw) + 90.0) % 180.0 - 90.0)
    elif row_errors:
        direction_error_deg = float(np.mean([e["angle_error_deg"] for e in row_errors]))
    elif walls:
        angs = [
            ((math.degrees(math.atan2(w[-1, 1] - w[0, 1], w[-1, 0] - w[0, 0])) + 90.0) % 180.0 - 90.0)
            for w in walls
            if float(np.linalg.norm(w[-1] - w[0])) > 1e-6
        ]
        direction_error_deg = float(np.mean(angs)) if angs else None
    else:
        direction_error_deg = None

    if "endpoints_all_observed" in gm:
        endpoints_all_observed: bool | None = bool(gm["endpoints_all_observed"])
    elif walls:
        endpoints_all_observed = False
    else:
        endpoints_all_observed = None

    a_status = a.get("status") if isinstance(a, dict) else None
    a_planned = bool(isinstance(a, dict) and a_status == "PLANNED" and a.get("mission_candidate"))
    b_geom_status = b_geom_sec.get("status")
    b_status = b_planner.get("status") if isinstance(b_planner, dict) else None
    b_planned = bool(isinstance(b_planner, dict) and b_status == "PLANNED" and b_planner.get("mission_candidate"))

    reasons: list[str] = []
    poses: list[list[float]] = []
    errors: list[dict[str, Any]] = []
    sweep: dict[str, Any] | None = None
    coverage = False
    kinematic = False
    headland_hausdorff_m: float | None = None
    length_delta_m: float | None = None
    scenario_only_pass = False

    if not b_planned:
        if b_geom_status and b_geom_status != "GEOMETRY_READY":
            reasons.append(f"B geometry status={b_geom_status}: {b_geom_sec.get('reason', 'abstained')}")
        if b_planner is None:
            reasons.append("B planner output is None")
        elif b_status != "PLANNED":
            reasons.append(f"B planner status={b_status}: {b_planner.get('reason', 'not planned')}")
    else:
        assert isinstance(b_planner, dict)
        if (
            a_planned
            and isinstance(a.get("planner_request"), dict)
            and isinstance(b_planner.get("planner_request"), dict)
            and "robot" in a["planner_request"]
            and "robot" in b_planner["planner_request"]
            and a["planner_request"]["robot"] != b_planner["planner_request"]["robot"]
        ):
            raise ValueError("Different robot profiles")

        mb = b_planner["mission_candidate"]
        rows = [np.asarray(field(r), dtype=float) for r in mb["row_paths_odom_m"]]
        path = mb["waypoints"]
        xy = field([[w["x_m"], w["y_m"]] for w in path])
        poses = [[float(x), float(y), float(w["yaw_rad"] + yaw)] for (x, y), w in zip(xy, path)]

        bounds = (
            (a.get("planner_request") or {}).get("vertices_xy")
            if isinstance(a, dict)
            else None
        ) or [[float(c["field_m"][0]), float(c["field_m"][1])] for c in gt["field"]["corners"]]
        plants = [(p["plant_id"], *p["field_xy_m"], p["stem_collision"]["radius_m"]) for p in gt["plants"]]
        # Retain the planner radius, add tracking, staging and geodesy reserves.
        hull = [
            (.30 * math.cos(t) / math.cos(math.pi / 32), .30 * math.sin(t) / math.cos(math.pi / 32))
            for t in np.arange(32) * math.tau / 32
        ]
        sweep = validate(poses, hull, bounds, plants, .03 + .03 + .003)

        lane_count_matched = True
        if a_planned:
            ma = a["mission_candidate"]
            ma_rows = [np.asarray(r, dtype=float) for r in ma["row_paths_odom_m"]]
            if len(rows) != len(ma_rows):
                lane_count_matched = False
                reasons.append(f"Unmatched lanes: B planned {len(rows)} vs A {len(ma_rows)}")
                for r_ref, s_cand in _match_segments_by_y(
                    sorted(ma_rows, key=lambda r: float(np.mean(r[:, 1]))),
                    sorted(rows, key=lambda r: float(np.mean(r[:, 1]))),
                ):
                    err = _safe_aligned_lateral(r_ref, s_cand)
                    if err is not None:
                        errors.append(err)
            else:
                tol_y = 0.45 * (true_spacing_m or 1.0)
                direct_ok = all(
                    abs(float(np.mean(r[:, 1])) - float(np.mean(s[:, 1]))) < tol_y
                    and float((r[-1] - r[0]) @ (s[-1] - s[0])) > 0
                    for r, s in zip(ma_rows, rows)
                )
                if direct_ok:
                    errors = [lateral(r, s) for r, s in zip(ma_rows, rows)]
                else:
                    for r_ref, s_cand in zip(
                        sorted(ma_rows, key=lambda r: float(np.mean(r[:, 1]))),
                        sorted(rows, key=lambda r: float(np.mean(r[:, 1]))),
                    ):
                        err = _safe_aligned_lateral(r_ref, s_cand)
                        if err is not None:
                            errors.append(err)
                        else:
                            lane_count_matched = False
                            reasons.append("No longitudinal overlap on matched aisle")

            left = [[w["x_m"], w["y_m"]] for w in ma["waypoints"] if w["phase"] == "headland"]
            right = [p[:2] for p, w in zip(poses, path) if w["phase"] == "headland"]
            if len(left) >= 2 and len(right) >= 2:
                headland_hausdorff_m = float(LineString(left).hausdorff_distance(LineString(right)))
            elif len(left) == 0 and len(right) == 0:
                headland_hausdorff_m = 0.0
            length_delta_m = float(mb["route_length_m"] - ma["route_length_m"])
        else:
            # Reference A abstained (e.g. irregular spacing or single row); evaluate B lanes against true aisle centers.
            true_aisles = [
                np.array([
                    [max(float(t0[0, 0]), float(t1[0, 0])), 0.5 * (float(np.mean(t0[:, 1])) + float(np.mean(t1[:, 1])))],
                    [min(float(t0[-1, 0]), float(t1[-1, 0])), 0.5 * (float(np.mean(t0[:, 1])) + float(np.mean(t1[:, 1])))],
                ], dtype=float)
                for t0, t1 in zip(truth, truth[1:])
                if min(float(t0[-1, 0]), float(t1[-1, 0])) > max(float(t0[0, 0]), float(t1[0, 0]))
            ]
            if len(rows) != len(true_aisles):
                lane_count_matched = False
                reasons.append(f"Unmatched lanes against truth: B planned {len(rows)} vs {len(true_aisles)} true aisles")
            for r_ref, s_cand in _match_segments_by_y(true_aisles, sorted(rows, key=lambda r: float(np.mean(r[:, 1])))):
                err = _safe_aligned_lateral(r_ref, s_cand)
                if err is not None:
                    errors.append(err)

        rows_by_y = sorted(rows, key=lambda r: float(np.mean(r[:, 1])))
        expected_lanes = max(0, len(truth) - 1) if len(truth) >= 2 else len(rows)
        span_checks_ok = (
            len(walls) == len(truth)
            and lane_count_matched
            and len(rows_by_y) == expected_lanes
            and len(errors) == len(rows_by_y)
            and all(err["max_abs_m"] < .20 for err in errors)
        )
        if span_checks_ok and len(truth) >= 2:
            span_checks_ok = all(
                float(np.min(row[:, 0])) <= max(float(np.min(truth[k][:, 0])), float(np.min(truth[k + 1][:, 0])))
                and float(np.max(row[:, 0])) >= min(float(np.max(truth[k][:, 0])), float(np.max(truth[k + 1][:, 0])))
                for k, row in enumerate(rows_by_y)
            )
        elif span_checks_ok and len(truth) == 1 and rows_by_y:
            span_checks_ok = (
                float(np.min(rows_by_y[0][:, 0])) <= float(np.min(truth[0][:, 0]))
                and float(np.max(rows_by_y[0][:, 0])) >= float(np.max(truth[0][:, 0]))
            )
        coverage = bool(span_checks_ok)
        if not coverage:
            reasons.append("full_crop_span check failed")

        kinematic = bool(
            len(poses) >= 2
            and all(
                (
                    math.dist(p[:2], q[:2]) < 1e-7
                    if w["action"] == "rotate"
                    else abs(math.remainder(math.atan2(q[1] - p[1], q[0] - p[0]) - q[2], math.tau)) < 1e-5
                    and abs(math.remainder(q[2] - p[2], math.tau)) < 1e-5
                )
                for p, q, w in zip(poses, poses[1:], path[1:])
            )
        )
        if not kinematic:
            reasons.append("kinematic segment consistency check failed")
        if not sweep["accepted"]:
            reasons.append(f"B swept clearance rejected (min={sweep['minimum_clearance_m']:.4f} m)")

        if a_planned:
            a_sweep_ok = bool((a.get("sweep") or {}).get("accepted"))
            if not a_sweep_ok:
                reasons.append("A reference sweep was not accepted")
        else:
            a_sweep_ok = a_status == "IRREGULAR_UNIFORM_PLANNER_ABSTAINED"
            if not a_sweep_ok:
                reasons.append(f"A reference unavailable (status={a_status})")

        scenario_only_pass = bool(coverage and kinematic and sweep["accepted"] and a_sweep_ok)

    result = dict(
        frame="field_local",
        station=station.tolist(),
        yaw=yaw,
        a_status=a_status,
        b_geometry_status=b_geom_status,
        b_status=b_status,
        poses=poses,
        lanes=errors,
        sweep=sweep,
        full_crop_span=coverage,
        kinematic=kinematic,
        headland_hausdorff_m=headland_hausdorff_m,
        length_delta_m=length_delta_m,
        walls=[r.tolist() for r in walls],
        row_errors=row_errors,
        wall_count_error=wall_count_error,
        lane_count_error=lane_count_error,
        spacing_error_m=spacing_error_m,
        direction_error_deg=direction_error_deg,
        endpoints_all_observed=endpoints_all_observed,
        reasons=reasons,
        scenario_only_pass=scenario_only_pass,
        physical_approval=False,
        entry="separately staged at first B pose, no approach scored",
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print({k: v for k, v in result.items() if k not in ("poses", "walls", "row_errors")})
    if result["scenario_only_pass"]:
        # Staging is part of scenario construction. No world coordinates in controller inputs.
        yaml_path = Path(scenario_yaml) if scenario_yaml is not None else (
            Path("experiments/phase3a/nominal.yaml")
            if Path("experiments/phase3a/nominal.yaml").is_file()
            else _DEFAULT_SCENARIO_YAML
        )
        cfg = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        x, y, h = poses[0]
        cfg["robot_pose"] = dict(x_m=x, y_m=y, yaw_deg=math.degrees(math.remainder(h, math.tau)))
        (out_dir / "stage.yaml").write_text(yaml.safe_dump(cfg), encoding="utf-8")
    return result


def compare(
    root: str | Path | None = None,
    replay: str | Path | None = None,
    fixes: str | Path | None = None,
    survey: str | Path | None = None,
    output: str | Path | None = None,
    *,
    a_path: str | Path | None = None,
    candidate_path: str | Path | None = None,
    replay_dir: str | Path | None = None,
    fixes_path: str | Path | None = None,
    fixes_dir: str | Path | None = None,
    survey_dir: str | Path | None = None,
    scenario_yaml: str | Path | None = None,
    output_dir: str | Path | None = None,
) -> dict[str, Any]:
    resolved_a = Path(a_path) if a_path is not None else (Path(root) / "A01.json" if root is not None else None)
    if resolved_a is None:
        raise ValueError("a_path or root is required")
    resolved_survey = survey_dir if survey_dir is not None else survey
    if resolved_survey is None:
        raise ValueError("survey_dir or survey is required")
    resolved_out = output_dir if output_dir is not None else output
    if resolved_out is None:
        raise ValueError("output_dir or output is required")
    return compare_scenario(
        a_path=resolved_a,
        candidate_path=candidate_path,
        replay_dir=replay_dir if replay_dir is not None else replay,
        fixes_path=fixes_path,
        fixes_dir=fixes_dir if fixes_dir is not None else fixes,
        survey_dir=resolved_survey,
        output_dir=resolved_out,
        scenario_yaml=scenario_yaml,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("positional", nargs="*", help="Legacy positional args: root replay fixes survey output")
    parser.add_argument("--a-path", type=Path)
    parser.add_argument("--candidate-path", type=Path)
    parser.add_argument("--replay-dir", type=Path)
    parser.add_argument("--fixes-path", type=Path)
    parser.add_argument("--fixes-dir", type=Path)
    parser.add_argument("--survey-dir", type=Path)
    parser.add_argument("--scenario-yaml", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args(argv)
    pos = [Path(p) for p in args.positional]
    if pos and len(pos) != 5:
        parser.error("Expected either 5 positional arguments (root replay fixes survey output) or named flags")
    root, replay, fixes, survey, output = pos if len(pos) == 5 else (None, None, None, None, None)
    compare(
        root,
        replay,
        fixes,
        survey,
        output,
        a_path=args.a_path,
        candidate_path=args.candidate_path,
        replay_dir=args.replay_dir,
        fixes_path=args.fixes_path,
        fixes_dir=args.fixes_dir,
        survey_dir=args.survey_dir,
        scenario_yaml=args.scenario_yaml,
        output_dir=args.output_dir,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
