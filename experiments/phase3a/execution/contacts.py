"""Aggregate Gazebo physics contact rows into auditable collision episodes.

This module reads the private ``contact_recorder.cc`` CSV sidecar. A row is one
contact-manager observation, and ``points`` is the number of contact points in
that observation. Episode counts are based on pairs or plant IDs, never row
counts. Contact with a plant is a simulated harmful-contact proxy, not a claim
of measured crop damage.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
from typing import Iterable, Mapping

_ROBOT_MODEL = "wildboar_sim"
_WHEEL = re.compile(r"(?:wheel|tire)", re.IGNORECASE)
_PLANT_MODEL = re.compile(r"^(?:plant|maize|corn)(?:[_-].+)$", re.IGNORECASE)
_GROUND_MODELS = {"field", "ground_plane", "ground", "soil", "terrain", "furrows"}
_REQUIRED = {"stamp_ns", "collision1", "collision2", "x", "y", "z", "points"}


def _model(scoped: str) -> str:
    value = scoped.strip()
    if not value:
        raise ValueError("empty scoped collision name")
    return value.split("::", 1)[0]


def _part(scoped: str) -> str:
    lowered = scoped.casefold()
    if "stem" in lowered:
        return "stem"
    if "foliage" in lowered or "canopy" in lowered or "leaf" in lowered:
        return "foliage"
    return "unspecified"


def _plant_id(model: str, plant_ids: Mapping[str, str] | Iterable[str] | None) -> str | None:
    if plant_ids is not None:
        if isinstance(plant_ids, Mapping):
            mapped = plant_ids.get(model)
            if mapped is not None:
                return str(mapped)
        else:
            allowed = plant_ids if isinstance(plant_ids, (set, frozenset)) else set(plant_ids)
            if model in allowed:
                return model
        return None
    if _PLANT_MODEL.fullmatch(model):
        return model
    return None


def _read_rows(path: Path, *, allow_truncated_tail: bool = False) -> tuple[list[dict], int, int, int]:
    if not isinstance(allow_truncated_tail, bool):
        raise ValueError("allow_truncated_tail must be a boolean")
    rows = []
    source_order = []
    truncated_tail_rows = 0
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not _REQUIRED.issubset(reader.fieldnames):
            raise ValueError(f"contact CSV must include {_REQUIRED}")
        it = iter(reader)
        line = 1
        while True:
            line += 1
            try:
                raw = next(it)
            except StopIteration:
                break
            except csv.Error as error:
                if allow_truncated_tail:
                    try:
                        nxt = next(it, None)
                    except csv.Error:
                        nxt = "MORE"
                    if nxt is None:
                        truncated_tail_rows = 1
                        break
                raise ValueError(f"invalid contact row {line}: {error}") from error
            try:
                if raw.get(None):
                    raise ValueError("unexpected extra columns")
                stamp_raw = raw.get("stamp_ns")
                points_raw = raw.get("points")
                if stamp_raw is None or points_raw is None:
                    raise ValueError("missing stamp_ns or points")
                stamp = int(stamp_raw)
                count = int(points_raw)
                coords = [raw.get(k) for k in ("x", "y", "z")]
                if any(v is None for v in coords):
                    raise ValueError("missing contact position")
                position = tuple(float(v) for v in coords)
                c1_raw, c2_raw = raw.get("collision1"), raw.get("collision2")
                if c1_raw is None or c2_raw is None:
                    raise ValueError("missing collision name")
                first, second = c1_raw.strip(), c2_raw.strip()
                if stamp < 0 or count <= 0 or not first or not second:
                    raise ValueError("stamp, point count or collision name is invalid")
                if not all(math.isfinite(v) for v in position):
                    raise ValueError("contact position is not finite")
            except (TypeError, ValueError, KeyError, AttributeError) as error:
                if allow_truncated_tail:
                    try:
                        nxt = next(it, None)
                    except csv.Error:
                        nxt = "MORE"
                    if nxt is None:
                        truncated_tail_rows = 1
                        break
                raise ValueError(f"invalid contact row {line}: {error}") from error
            row = {"stamp_ns": stamp, "collision1": first, "collision2": second,
                   "position_m": position, "points": count, "source_line": line}
            source_order.append(stamp)
            rows.append(row)
    reordered = sum(b < a for a, b in zip(source_order, source_order[1:]))
    rows.sort(key=lambda item: (item["stamp_ns"], item["source_line"]))
    return rows, reordered, sum(row["points"] for row in rows), truncated_tail_rows


def _episodes(records: list[dict], gap_ns: int, end_stamp_ns: int | None) -> list[dict]:
    episodes = []
    for row in records:
        if not episodes or row["stamp_ns"] - episodes[-1]["last_stamp_ns"] > gap_ns:
            episodes.append({"first_stamp_ns": row["stamp_ns"], "last_stamp_ns": row["stamp_ns"],
                             "contact_rows": 0, "contact_points": 0, "position_sum_m": [0.0, 0.0, 0.0],
                             "position_min_m": list(row["position_m"]),
                             "position_max_m": list(row["position_m"]),
                             "first_position_m": list(row["position_m"]),
                             "last_position_m": list(row["position_m"]),
                             "robot_collisions": set(), "other_collisions": set(), "parts": set()})
        item = episodes[-1]
        item["last_stamp_ns"] = row["stamp_ns"]
        item["contact_rows"] += 1
        item["contact_points"] += row["points"]
        item["position_sum_m"] = [a + b for a, b in zip(item["position_sum_m"], row["position_m"])]
        item["position_min_m"] = [min(a, b) for a, b in zip(item["position_min_m"], row["position_m"])]
        item["position_max_m"] = [max(a, b) for a, b in zip(item["position_max_m"], row["position_m"])]
        item["last_position_m"] = list(row["position_m"])
        item["robot_collisions"].add(row["robot_collision"])
        item["other_collisions"].add(row["other_collision"])
        item["parts"].add(row["part"])
    for index, item in enumerate(episodes):
        closed_by_gap = index < len(episodes) - 1
        closed_by_tail = end_stamp_ns is not None and end_stamp_ns - item["last_stamp_ns"] > gap_ns
        item["duration_s"] = (item["last_stamp_ns"] - item["first_stamp_ns"]) / 1e9
        item["right_censored"] = not (closed_by_gap or closed_by_tail)
        item["sample_mean_position_m"] = [v / item["contact_rows"] for v in item.pop("position_sum_m")]
        for key in ("robot_collisions", "other_collisions", "parts"):
            item[key] = sorted(item[key])
    return episodes


def analyze_contacts(
    path: str | Path,
    *,
    plant_ids: Mapping[str, str] | Iterable[str] | None = None,
    gap_ns: int = 50_000_000,
    end_stamp_ns: int | None = None,
    allow_truncated_tail: bool = False,
) -> dict:
    """Return row, pair-episode, plant-episode and non-plant collision counts.

    ``gap_ns`` is the permitted silence between observed contact rows for one
    episode. The final episode is marked right-censored unless ``end_stamp_ns``
    demonstrates a full quiet gap after its last contact.
    """
    source = Path(path)
    if not source.is_file():
        raise ValueError(f"contact CSV does not exist: {source}")
    if type(gap_ns) is not int or gap_ns < 0:
        raise ValueError("gap_ns must be a nonnegative integer")
    if end_stamp_ns is not None and (type(end_stamp_ns) is not int or end_stamp_ns < 0):
        raise ValueError("end_stamp_ns must be a nonnegative integer")
    rows, reordered, points, truncated_tail_rows = _read_rows(
        source, allow_truncated_tail=allow_truncated_tail
    )
    if end_stamp_ns is not None and rows and end_stamp_ns < rows[-1]["stamp_ns"]:
        raise ValueError("end_stamp_ns cannot precede the last recorded contact")
    plant_rows: dict[str, list[dict]] = {}
    pair_rows: dict[tuple[str, str], list[dict]] = {}
    other_rows: dict[str, list[dict]] = {}
    filtered_wheel_rows = 0
    filtered_wheel_points = 0
    unclassified_rows = 0
    for row in rows:
        first_model, second_model = _model(row["collision1"]), _model(row["collision2"])
        if first_model == _ROBOT_MODEL and second_model != _ROBOT_MODEL:
            robot_collision, other_collision, other_model = row["collision1"], row["collision2"], second_model
        elif second_model == _ROBOT_MODEL and first_model != _ROBOT_MODEL:
            robot_collision, other_collision, other_model = row["collision2"], row["collision1"], first_model
        else:
            unclassified_rows += 1
            continue
        row["robot_collision"] = robot_collision
        row["other_collision"] = other_collision
        row["part"] = _part(other_collision)
        plant = _plant_id(other_model, plant_ids)
        if plant is not None:
            plant_rows.setdefault(plant, []).append(row)
            pair_rows.setdefault((robot_collision, other_collision), []).append(row)
        elif other_model.casefold() in _GROUND_MODELS and _WHEEL.search(robot_collision):
            filtered_wheel_rows += 1
            filtered_wheel_points += row["points"]
        elif other_model.casefold() in _GROUND_MODELS:
            other_rows.setdefault(other_model, []).append(row)
        else:
            other_rows.setdefault(other_model, []).append(row)

    pair_episodes = []
    for pair, pair_records in sorted(pair_rows.items()):
        for episode in _episodes(pair_records, gap_ns, end_stamp_ns):
            pair_episodes.append({"robot_collision": pair[0], "other_collision": pair[1], **episode})
    plant_episodes = []
    for plant, plant_records in sorted(plant_rows.items()):
        for episode in _episodes(plant_records, gap_ns, end_stamp_ns):
            plant_episodes.append({"plant_id": plant, **episode})
    other_episodes = []
    for model, model_records in sorted(other_rows.items()):
        for episode in _episodes(model_records, gap_ns, end_stamp_ns):
            other_episodes.append({"other_model": model, **episode})
    return {
        "schema_version": "1.0",
        "source": "simulated_contact_sidecar",
        "source_path": str(source.resolve()),
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "gap_ns": gap_ns,
        "end_stamp_ns": end_stamp_ns,
        "raw_contact_rows": len(rows),
        "raw_contact_points": points,
        "truncated_tail_rows": truncated_tail_rows,
        "rows_reordered_for_analysis": reordered,
        "unclassified_rows": unclassified_rows,
        "ground_wheel_rows_filtered": filtered_wheel_rows,
        "ground_wheel_points_filtered": filtered_wheel_points,
        "crop_contact_rows": sum(len(v) for v in plant_rows.values()),
        "crop_contact_points": sum(r["points"] for v in plant_rows.values() for r in v),
        "distinct_plants_affected": len(plant_rows),
        "crop_pair_episode_count": len(pair_episodes),
        "plant_episode_count": len(plant_episodes),
        "other_collision_episode_count": len(other_episodes),
        "crop_pair_episodes": pair_episodes,
        "plant_episodes": plant_episodes,
        "other_collision_episodes": other_episodes,
        "other_models_affected": sorted(other_rows),
        "interpretation": "Plant contacts are a simulated damage proxy; rows are observations, not independent collisions.",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("contact_csv", type=Path)
    parser.add_argument("output_json", type=Path)
    parser.add_argument("--gap-s", type=float, default=0.05)
    parser.add_argument("--end-stamp-ns", type=int)
    parser.add_argument("--allow-truncated-tail", action="store_true")
    args = parser.parse_args(argv)
    if not math.isfinite(args.gap_s) or args.gap_s < 0:
        parser.error("--gap-s must be nonnegative and finite")
    report = analyze_contacts(args.contact_csv, gap_ns=round(args.gap_s * 1e9),
                              end_stamp_ns=args.end_stamp_ns,
                              allow_truncated_tail=args.allow_truncated_tail)
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    with args.output_json.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({key: report[key] for key in (
        "raw_contact_rows", "truncated_tail_rows", "ground_wheel_rows_filtered",
        "crop_contact_rows", "distinct_plants_affected", "other_models_affected")}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
