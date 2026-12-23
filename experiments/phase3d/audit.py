"""Read-only replay of archived Studio missions. Write JSON exclusively to stdout."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
from xml.etree import ElementTree as ET

import numpy as np
from pyproj import Geod
import yaml

from geozigzag.auto_recon import (
    build_geographic_reconstruction,
    plan_gps_mission_from_recon,
)
from geozigzag.nav2_gps_executor import prepare_nav2_gps_goals

GEOD = Geod(ellps="WGS84")


def read(path):
    return json.loads(path.read_text())


def project(origin, latlon):
    lat, lon = origin
    ll = np.asarray(latlon)
    az, _, r = GEOD.inv(
        np.full(len(ll), lon), np.full(len(ll), lat), ll[:, 1], ll[:, 0]
    )
    return np.column_stack((r * np.sin(np.radians(az)), r * np.cos(np.radians(az))))


def xy(rows):
    return [[float(p["latitude"]), float(p["longitude"])] for p in rows]


def distances(points, path):
    a = path[:-1]
    d = np.diff(path, axis=0)
    v = points[:, None, :] - a
    t = np.clip((v * d).sum(axis=2) / np.maximum((d * d).sum(axis=1), 1e-20), 0, 1)
    return np.linalg.norm(v - t[:, :, None] * d, axis=2)


def clearance(path, stems, radii):
    # Segment distances include endpoints and the intervening swept disk.
    best = (math.inf, None, None)
    for i in range(0, len(path) - 1, 1500):
        mat = distances(stems, path[i : i + 1501]) - 0.30 - radii[:, None]
        j, k = np.unravel_index(mat.argmin(), mat.shape)
        best = min(best, (float(mat[j, k]), int(j), int(i + k)))
    return best


def audit(run):
    meta = read(run / "result.json")
    session = run / "studio_sessions" / meta["session_id"]
    mission = session / "mission"
    scene = run.parents[1] / "scenes" / ("base_" + run.name)
    sdf = ET.parse(run / "world/track.world")
    ref = tuple(
        float(sdf.findtext(".//spherical_coordinates/" + k))
        for k in ("latitude_deg", "longitude_deg")
    )
    models = [
        m for m in sdf.findall("world/model") if m.get("name").startswith("plant_")
    ]
    stems = np.array([list(map(float, m.findtext("pose").split()[:2])) for m in models])
    radii = np.array(
        [float(m.findtext(".//collision/geometry/cylinder/radius")) for m in models]
    )
    assert len(stems) > 0
    plants = {p["id"]: p for p in read(scene / "ground_truth.json")["plants"]}
    assert len(plants) == len(stems)
    for m, p, r in zip(models, stems, radii):
        gt = plants[m.get("name")]
        assert (
            math.dist(p, [gt["east_m"], gt["north_m"]]) < 1e-5
            and abs(gt["radius_m"] - r) < 1e-6
        )
    config = read(scene / "scene.json")
    theta = math.radians(config["heading_deg"])
    basis = np.array(
        [[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]]
    )
    decision = read(session / "recon/decision.json")
    plan = read(mission / "mission.json")
    recon = build_geographic_reconstruction(decision)
    replay = plan_gps_mission_from_recon(recon, **plan["planning_options"])
    raw = yaml.safe_load((mission / "waypoints.yaml").read_text())["waypoints"]
    with (mission / "waypoints.csv").open() as fp:
        table = list(csv.DictReader(fp))
    geo = read(mission / "route.geojson")["features"][0]["geometry"]["coordinates"]
    wpl = [
        list(map(float, line.split()[8:10]))
        for line in (mission / "mission.waypoints").read_text().splitlines()[2:]
    ]
    route = project(ref, xy(raw))
    diffs = {}
    for name, ll in [
        ("csv", xy(table)),
        ("geojson", [p[::-1] for p in geo]),
        ("wpl", wpl),
        ("studio", xy(plan["coverage"]["waypoints"])),
        ("replay", xy(replay["coverage"]["waypoints"])),
    ]:
        expected = (
            route if name != "wpl" else route[[w["action"] != "rotate" for w in raw]]
        )
        assert len(ll) == len(expected), (name, len(ll), len(expected))
        diffs[name] = float(np.linalg.norm(project(ref, ll) - expected, axis=1).max())
    for w, c in zip(raw, table):
        assert abs(float(c["yaw"]) - w["yaw"]) < 1e-9
        assert np.allclose(
            [w["orientation"][q] for q in ["qx", "qy", "qz", "qw"]],
            [0, 0, math.sin(w["yaw"] / 2), math.cos(w["yaw"] / 2)],
            atol=1e-9,
            rtol=0,
        )
    exec_result = read(session / "execution/execution_result.json")
    saved = exec_result["goals_map"]
    goals = prepare_nav2_gps_goals(raw, min_spacing_m=3.5)
    assert len(goals) == len(saved)
    reduced = project(ref, xy(saved))
    assert np.max(np.abs(reduced - project(ref, xy(goals)))) < 1e-6
    assert all(
        abs(math.remainder(g["yaw"] - s["yaw"], math.tau)) < 6e-6
        for g, s in zip(goals, saved)
    )
    yaw_error_deg = max(
        abs(
            math.degrees(
                math.remainder(g["yaw"] - raw[g["source_indices"][-1]]["yaw"], math.tau)
            )
        )
        for g in goals
    )
    idx = [g["source_indices"][0] for g in goals]
    assert idx[0] == 0 and goals[-1]["source_indices"][-1] == len(raw) - 1
    assert {i for i, w in enumerate(raw) if w["action"] == "rotate"} == {
        i for g in goals for i in g["source_indices"][1:]
    }
    errors = []
    for i, j in zip(idx, idx[1:]):
        p = route[i : j + 1]
        errors.extend(distances(p, route[[i, j]])[:, 0])
        assert np.all(np.diff(p @ (p[-1] - p[0])) >= -1e-6)
    mp = np.array([[g["map_x"], g["map_y"]] for g in saved])
    log = (run / "nav2.log").read_text()
    targets = np.array(
        re.findall(r"Begin navigating .*? to \(([-.\d]+), ([-.\d]+)\)", log), float
    )
    success = list(
        map(int, re.findall(r"Task execution at waypoint (\d+) succeeded", log))
    )
    assert success == list(range(len(goals))) and len(targets) == len(goals)
    assert len(re.findall(r"\[bt_navigator\]: Goal succeeded", log)) == len(saved)
    # Compare relative vectors. Map origin depends on navsat initialization.
    delta = (mp - mp[0]) - (reduced - reduced[0])
    with (run / "world/poses.csv").open() as fp:
        lines = fp.readlines()[1:]
    complete = [line for line in lines if line.endswith("\n") and line.count(",") == 14]
    pose = np.loadtxt(complete, delimiter=",", usecols=(0, 1, 2, 4, 5, 6, 7))
    t = pose[:, 0] / 1e9
    start = decision["history"][-1]["stamp_s"] + 1
    mask = t >= start
    path = pose[mask, 1:3]
    x, y, z, w = pose[mask, 3:].T
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    rect = math.inf
    for i in range(0, len(path), 1000):
        sl = slice(i, i + 1000)
        dx, dy = (stems[:, None, :] - path[sl]).transpose(2, 0, 1)
        c, s = np.cos(yaw[sl]), np.sin(yaw[sl])
        u = np.abs(dx * c + dy * s) - 0.30
        v = np.abs(-dx * s + dy * c) - 0.28
        rect = min(
            rect,
            float(
                (
                    np.hypot(u.clip(0), v.clip(0))
                    + np.minimum(np.maximum(u, v), 0)
                    - radii[:, None]
                ).min()
            ),
        )
    tr = t[mask]
    closest, plant, k = clearance(path, stems, radii)
    planned, pj, pk = clearance(route, stems, radii)
    compressed, _, _ = clearance(reduced, stems, radii)
    point = path[k]
    nearest = int(distances(point[None, :], route).argmin())
    lateral = float(distances(point[None, :], route).min())
    local = path @ basis
    rows = np.array(sorted(config["offsets_m"]))
    aisles = (rows[:-1] + rows[1:]) / 2
    coverage = []
    for lo, hi in zip(rows, rows[1:]):
        m = (
            (local[:, 1] > lo)
            & (local[:, 1] < hi)
            & (abs(local[:, 0]) <= config["length_m"] / 2)
        )
        segments = np.split(
            local[m, 0], np.where(np.diff(np.flatnonzero(m)) > 1)[0] + 1
        )
        coverage.append(
            max(
                (float(np.ptp(v) / config["length_m"]) for v in segments if len(v) > 1),
                default=0,
            )
        )
    r = route @ basis
    row_wp = [
        abs(y - aisles).min()
        for w, (x, y) in zip(raw, r)
        if w["phase"] == "row" and abs(x) <= config["length_m"] / 2
    ]
    reconstructed = np.array(
        [project(ref, w["endpoints_wgs84"]) @ basis for w in plan["geometry"]["rows"]]
    )
    mean_row = np.mean(abs(np.sort(reconstructed[:, :, 1].mean(axis=1)) - rows))
    bearing = abs(
        math.degrees(
            math.remainder(plan["geometry"]["row_psi_enu_rad"] - theta, math.pi)
        )
    )
    anchor = decision["geographic_anchor"]
    a = anchor["origin_yaw_enu_rad"]
    rotation = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    history = decision["history"]
    flu = np.array([o["pose"][:2] for o in history])
    georef = project(anchor["origin_wgs84"], [o["pose_wgs84"] for o in history])
    flu_err = np.linalg.norm(georef - flu @ rotation, axis=1)
    # Compare each blind observation against the nearest recorded base pose.
    obs_t = np.array([o["stamp_s"] for o in history])
    obs_idx = np.array([np.argmin(abs(t - stamp)) for stamp in obs_t])
    base = pose[obs_idx]
    obs_xy = project(ref, [o["pose_wgs84"] for o in history])
    obs_error = np.linalg.norm(obs_xy - base[:, 1:3], axis=1)
    bx, by, bz, bw = base[:, 3:].T
    truth_yaw = np.arctan2(2 * (bw * bz + bx * by), 1 - 2 * (by**2 + bz**2))
    yaw_delta = np.array([o["yaw_enu_rad"] for o in history]) - truth_yaw
    obs_yaw_error = np.degrees(np.abs(np.arctan2(np.sin(yaw_delta), np.cos(yaw_delta))))
    contact_count = hits = incomplete = 0
    with (run / "world/contacts.csv").open() as fp:
        for record in csv.DictReader(fp):
            contact_count += 1
            if None in record.values() or not record["points"]:
                incomplete += 1
                continue
            hits += any(
                record[c].split("::")[0] in plants for c in ("collision1", "collision2")
            )
    return dict(
        case=run.name,
        yaml_sha256=hashlib.sha256(
            (mission / "waypoints.yaml").read_bytes()
        ).hexdigest(),
        exports_max_m=diffs,
        raw=len(raw),
        goals_at_1_8_m=len(prepare_nav2_gps_goals(raw, min_spacing_m=1.8)),
        yaw_change_deg=yaw_error_deg,
        merged=sum(len(g["source_indices"]) - 1 for g in goals),
        goals=len(goals),
        skipped=len(raw) - sum(len(g["source_indices"]) for g in goals),
        source_indices=[g["source_indices"] for g in goals],
        max_chord_error_m=float(max(errors)),
        nav_log_max_m=float(np.max(np.linalg.norm(targets - mp, axis=1))),
        map_relative_max_m=float(np.linalg.norm(delta, axis=1).max()),
        flu_max_m=float(flu_err.max()),
        observations=len(obs_t),
        observation_time_max_ms=float(np.max(abs(t[obs_idx] - obs_t)) * 1000),
        observation_position_max_m=float(obs_error.max()),
        observation_yaw_max_deg=float(obs_yaw_error.max()),
        rows=len(rows),
        row_mean_m=float(mean_row),
        bearing_deg=bearing,
        wp_rmse_m=float(np.sqrt(np.mean(np.square(row_wp)))),
        continuous_fraction=coverage,
        contact_samples=contact_count,
        incomplete=incomplete,
        stem_contacts=hits,
        plan_clearance_m=planned,
        goal_clearance_m=compressed,
        actual_clearance_m=closest,
        rectangle_m=rect,
        excluded_poses=len(lines) - len(complete),
        max_gap_s=float(np.diff(tr).max()),
        closest_stem=models[plant].get("name"),
        closest_radius_m=float(radii[plant]),
        closest_at_s=float(tr[k]),
        field_xy_m=list(local[k]),
        planned_segment=nearest,
        phase=raw[nearest]["phase"],
        distance_to_plan_m=lateral,
        same_stem_plan_m=float(
            distances(stems[[plant]], route).min() - radii[plant] - 0.30
        ),
        original_report_m=read(run / "eval/evaluation.json")["execution_nav2"][
            "min_overall_stem_clearance_m"
        ],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    root = parser.parse_args().archive
    if not __debug__:
        parser.error("Replay requires enabled assertions")
    cases = [
        "E01_reg3_v6_t0",
        "E03_irreg3_v6_t0",
        "E04_real_rep_t0",
        "E05_juvenile_v3_t0",
        "E06_flowering_vt_t0",
        "E10_unseen_5row_irreg",
    ]
    for case in cases:
        result = audit(root / "e2e" / case)
        assert (
            result["nav_log_max_m"] < 0.0072
        )  # two coordinates rounded to centimetres
        assert result["max_chord_error_m"] < 1e-5
        assert max(result["exports_max_m"].values()) < 1e-5
        print(json.dumps(result, allow_nan=False), flush=True)
