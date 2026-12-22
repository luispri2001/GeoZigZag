"""Score recorded Phase 3B terrain-drive evidence offline."""

from __future__ import annotations
import argparse, csv, json, math
from pathlib import Path
from statistics import mean
from experiments.phase3a.execution.contacts import analyze_contacts


def _rows(path, required):
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not set(required).issubset(reader.fieldnames):
            raise ValueError(f"{path} requires {required}")
        rows = list(reader)
    if len(rows) < 2:
        raise ValueError(f"{path} needs at least two records")
    return rows


def _attitude(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError("invalid quaternion")
    x, y, z, w = (v / n for v in (x, y, z, w))
    return math.degrees(
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    ), math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))


def _pose_score(path, start_ns=None, end_ns=None):
    rows = _rows(path, ("stamp_ns", "bx", "by", "bz", "bqx", "bqy", "bqz", "bqw"))
    stamps = [int(r["stamp_ns"]) for r in rows]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("non-increasing pose stamps")
    if start_ns is not None:
        rows = [r for r in rows if int(r["stamp_ns"]) >= start_ns]
    if end_ns is not None:
        rows = [r for r in rows if int(r["stamp_ns"]) <= end_ns]
    if len(rows) < 2:
        raise ValueError("fewer than two Gazebo poses after drive start")
    stamps = [int(r["stamp_ns"]) for r in rows]
    ps = [tuple(float(r[k]) for k in ("bx", "by", "bz")) for r in rows]
    if not all(math.isfinite(v) for p in ps for v in p):
        raise ValueError("non-finite pose")
    aa = [_attitude(*(float(r[k]) for k in ("bqx", "bqy", "bqz", "bqw"))) for r in rows]
    return {
        "samples": len(rows),
        "duration_s": (stamps[-1] - stamps[0]) / 1e9,
        "horizontal_displacement_m": math.dist(ps[0][:2], ps[-1][:2]),
        "path_length_m": sum(math.dist(a[:2], b[:2]) for a, b in zip(ps, ps[1:])),
        "vertical_displacement_m": ps[-1][2] - ps[0][2],
        "z_min_m": min(p[2] for p in ps),
        "z_max_m": max(p[2] for p in ps),
        "z_range_m": max(p[2] for p in ps) - min(p[2] for p in ps),
        "roll_abs_max_deg": max(abs(a[0]) for a in aa),
        "roll_rms_deg": math.sqrt(mean(a[0] ** 2 for a in aa)),
        "pitch_abs_max_deg": max(abs(a[1]) for a in aa),
        "pitch_rms_deg": math.sqrt(mean(a[1] ** 2 for a in aa)),
        "source": str(path.resolve()),
        "sliced_start_stamp_ns": start_ns,
        "note": "Base-link Gazebo pose. z range combines elevation and suspension/body motion.",
    }


def _json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        raise ValueError(f"invalid JSON {path}: {e}") from e


def _contact_score(path):
    r = analyze_contacts(path)
    ground = {"field", "ground_plane", "ground", "soil", "terrain", "furrows"}
    nonwheel_ground = [
        x
        for x in r["other_collision_episodes"]
        if x.get("other_model", "").casefold() in ground
    ]
    return {
        "source": str(path.resolve()),
        "wheel_ground_contact_rows": r["ground_wheel_rows_filtered"],
        "wheel_ground_contact_points": r["ground_wheel_points_filtered"],
        "nonwheel_ground_contact_episodes": nonwheel_ground,
        "all_nonwheel_other_contact_episodes": r["other_collision_episodes"],
        "crop_contact_rows": r["crop_contact_rows"],
        "crop_contact_points": r["crop_contact_points"],
        "distinct_plants_affected": r["distinct_plants_affected"],
        "other_models_affected": r["other_models_affected"],
        "unclassified_rows": r["unclassified_rows"],
        "warning": r["interpretation"],
    }


def _telemetry(path, drive_dir, start_ns, end_ns, base_path_m):
    records = []
    with path.open(encoding="utf-8") as f:
        for i, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError as e:
                raise ValueError(f"bad telemetry JSON line {i}: {e}") from e
            if (
                not isinstance(row, dict)
                or not isinstance(row.get("sim_time_s"), (int, float))
                or not math.isfinite(row["sim_time_s"])
            ):
                continue
            records.append(row)
    odom = [
        r
        for r in records
        if r.get("kind") == "odom"
        and start_ns <= round(r["sim_time_s"] * 1e9) <= end_ns
    ]
    imu = [
        r
        for r in records
        if r.get("kind") == "imu" and start_ns <= round(r["sim_time_s"] * 1e9) <= end_ns
    ]
    if len(odom) < 2:
        raise ValueError("drive telemetry needs two odometry records")
    t0 = odom[0]["sim_time_s"]
    odom = [r for r in odom if r["sim_time_s"] >= t0]
    imu = [r for r in imu if r["sim_time_s"] >= t0]
    xy = [(float(r["x_m"]), float(r["y_m"])) for r in odom]
    ds = [math.dist(a, b) for a, b in zip(xy, xy[1:])]
    odom_dist = sum(ds)
    net = math.dist(xy[0], xy[-1])
    v = [float(r["linear_x_mps"]) for r in odom]
    if not all(math.isfinite(x) for x in [*v, *[z for p in xy for z in p]]):
        raise ValueError("non-finite drive odometry")
    roll = [math.degrees(float(r["roll_rad"])) for r in imu if "roll_rad" in r]
    pitch = [math.degrees(float(r["pitch_rad"])) for r in imu if "pitch_rad" in r]
    by_wheel = {}
    for r in records:
        if r.get("kind") != "joint_states":
            continue
        for name, value in zip(r.get("names", []), r.get("velocity_radps", [])):
            if "wheel" in name.casefold():
                by_wheel.setdefault(str(name), []).append(
                    (float(r["sim_time_s"]), float(value))
                )
    start, end = start_ns / 1e9, end_ns / 1e9
    wheel_slip = {
        "status": "unavailable",
        "reason": "wheel joint telemetry must span both ends of scored interval",
    }
    radius = 0.08255

    def clipped_integral(samples):
        samples = sorted(samples)
        if len(samples) < 2 or samples[0][0] > start or samples[-1][0] < end:
            return None

        def interp(t):
            for (ta, va), (tb, vb) in zip(samples, samples[1:]):
                if ta <= t <= tb:
                    if tb == ta:
                        return vb
                    return va + (vb - va) * (t - ta) / (tb - ta)
            return samples[-1][1]

        points = [
            (start, interp(start)),
            *((t, v) for t, v in samples if start < t < end),
            (end, interp(end)),
        ]
        return sum(
            (tb - ta) * (abs(va) + abs(vb)) * 0.5 * radius
            for (ta, va), (tb, vb) in zip(points, points[1:])
        )

    if len(by_wheel) >= 4:
        wheel_travel = {
            name: clipped_integral(samples) for name, samples in by_wheel.items()
        }
        if len(wheel_travel) == 4 and all(v is not None for v in wheel_travel.values()):
            mean_travel = mean(wheel_travel.values())
            wheel_slip = {
                "status": "computed",
                "definition": "1 - GT base horizontal path / mean integrated wheel travel",
                "signed_apparent_slip": 1 - base_path_m / mean_travel
                if mean_travel > 1e-9
                else None,
                "base_horizontal_path_m": base_path_m,
                "mean_wheel_travel_m": mean_travel,
                "wheel_travel_m": wheel_travel,
                "wheel_radius_m": radius,
                "wheel_radius_source": "URDF gazebo.xacro wheel diameter 0.1651 m",
                "joint_samples_per_wheel": {k: len(v) for k, v in by_wheel.items()},
                "interval_sim_s": [start, end],
                "caveat": "Apparent proxy. Grade, yaw changes, tire scrub, suspension and finite contact can bias path-to-wheel distance; this is not a calibrated soil slip ratio.",
            }
    sensors = {}
    for kind in ("rgb", "depth"):
        meta_path = drive_dir / f"{kind}.json"
        raw_path = drive_dir / f"{kind}.raw"
        if meta_path.is_file() and raw_path.is_file():
            meta = _json(meta_path)
            actual = raw_path.stat().st_size
            sensors[kind] = {
                "topic": meta.get("topic"),
                "stamp_sim_s": meta.get("sim_time_s"),
                "encoding": meta.get("encoding"),
                "width_px": meta.get("width_px"),
                "height_px": meta.get("height_px"),
                "bytes": actual,
                "declared_bytes": meta.get("bytes"),
                "size_matches": actual == meta.get("bytes"),
                "frame_present": actual > 0,
            }
    return {
        "source": str(path.resolve()),
        "first_odom_sim_time_s": t0,
        "odom_samples_after_start": len(odom),
        "imu_samples_after_start": len(imu),
        "odom_duration_s": odom[-1]["sim_time_s"] - t0,
        "odom_path_length_m": odom_dist,
        "odom_net_displacement_m": net,
        "odom_linear_x_mean_mps": mean(v),
        "odom_forward_speed_abs_max_mps": max(map(abs, v)),
        "imu_roll_abs_max_deg": max(map(abs, roll)) if roll else None,
        "imu_pitch_abs_max_deg": max(map(abs, pitch)) if pitch else None,
        "rgb_depth": sensors,
        "wheel_slip": wheel_slip,
    }


def score(run_dir):
    d = Path(run_dir).resolve()
    capture = _json(d / "capture.json")
    drive = _json(d / "drive/terrain_drive.json")
    level = capture.get("terrain", {}).get("level")
    if level not in ("T0", "T1", "T2", "T3", "T4"):
        raise ValueError("capture.json terrain.level must be T0..T4")
    if drive.get("simulation_only") is not True or drive.get("status") != "completed":
        raise ValueError(
            "terrain_drive.json must be completed simulation_only evidence"
        )
    telem = d / "drive/telemetry.jsonl"
    if not telem.is_file():
        raise FileNotFoundError(telem)
    # Only compare intervals actually covered by both encoders and odometry.
    stamps = {"odom": [], "joint_states": []}
    with telem.open() as stream:
        for line in stream:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("kind") in stamps:
                stamps[row["kind"]].append(round(row["sim_time_s"] * 1e9))
    times = stamps["odom"]
    joints = stamps["joint_states"]
    if len(joints) > 1:
        times = [t for t in times if joints[0] <= t <= joints[-1]]
    if len(times) < 2:
        raise ValueError("No common observation interval")
    start_ns, end_ns = times[0], times[-1]
    pose = _pose_score(d / "world/poses.csv", start_ns, end_ns)
    odom = _telemetry(telem, d / "drive", start_ns, end_ns, pose["path_length_m"])
    gt = pose["horizontal_displacement_m"]
    od = odom["odom_net_displacement_m"]
    odom["displacement_difference_from_gazebo_m"] = abs(gt - od)
    return {
        "schema": "geozigzag.phase3b.terrain_score.v1",
        "run_dir": str(d),
        "terrain_level": level,
        "capture": str((d / "capture.json").resolve()),
        "pose": pose,
        "contacts": _contact_score(d / "world/contacts.csv"),
        "drive": odom,
        "baseline_comparison": None,
        "interpretation": "Offline simulator diagnostics. Ground-truth pose is read only after the first odometry sample; no score is fed to control.",
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run_dir", type=Path)
    a = p.parse_args(argv)
    out = a.run_dir / "score.json"
    if out.exists():
        p.error(f"refusing to overwrite existing result: {out}")
    result = score(a.run_dir)
    with out.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    print(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
