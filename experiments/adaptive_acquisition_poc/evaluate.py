#!/usr/bin/env python3
"""Apply an experimental acquisition-status rule to archived Phase 2.3 windows.

This adapter consumes previously computed, causally bounded Phase 2.3 window
results. It does not open bags, recompute perception, or plan routes. A complete
window is used only as the terminal current state when no earlier stop occurs.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np


EXPERIMENT_ID = "GZP2-ADAPTIVE-ACQUISITION-POC-20261214"
BASE_DEVELOP = "b9d882d1b7a5995d70b49d8358b4db2e91768c29"
P23_COMMIT = "8c5c7393ad87f154fb9862a8a4b38b8c7110bda6"
P23_RUN_SHA256 = "8ec37579bb90a580578e32611b7cbb80b66e0778456c96ed318e70fa8b20fae2"
P24_COMMIT = "e7324cb8daad2c042571699e88109332450cb180"
P24_EVALUATE_SHA256 = "12986425933bd9ba73e26e34a77906f48b84cf77a78544f5225ec18c94daf832"
EXPECTED = {
    "geozigzag_straight_20261210_125000": {
        "label": "Straight",
        "pairs": 564,
        "db3_sha256": "bc98e5a13fc0dba33c1ae13b4da4918b2c5711125ef709ea085439e1bb708af6",
        "metadata_sha256": "26039458dde4e462658f7720ab96a9e5fcee64d88beadbc7efca3bbcfd1ae4db",
    },
    "geozigzag_roundtrip_20261210_125159": {
        "label": "Roundtrip 1",
        "pairs": 583,
        "db3_sha256": "42ccd4749099fb12c079f74aee9aacc4258c58fa39d08cdb167e4d60c9065b74",
        "metadata_sha256": "57294ed450a29cdc88c547da4e36924659c99ca38d54309381733d4d6a047401",
    },
    "geozigzag_roundtrip_20261210_125243": {
        "label": "Roundtrip 2",
        "pairs": 632,
        "db3_sha256": "a0bea9cb3ee8ba36dc23b346c356db6962ea763ef8cf3e6ed30e63dd428fc207",
        "metadata_sha256": "9d943416309345d1659f2ec85d9ee7cced869b8d541863437fc6f2ab6b349f70",
    },
}
DISTANCE_STAGES = (0.25, 0.5, 1.0, 2.0, 3.0, 5.0)
FIELD_SIZES = tuple((w, h) for w in (8, 20, 40) for h in (12, 30, 60))
AXIS_LIMIT_DEG = 3.0
SPACING_LIMIT_M = 0.10
ANCHOR_PHASE_LIMIT_M = 0.25
PROJECTED_CHANGE_LIMIT_M = 0.20
REQUIRED_CONSECUTIVE = 3
HEADLAND_M = 2.0
CLEARANCE_M = 0.30
CROP_END_M = 2.8


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify_algorithm_sources(repo_root: Path) -> None:
    sources = (
        (P23_COMMIT, "experiments/phase23_minimum_acquisition/run.py", P23_RUN_SHA256),
        (P24_COMMIT, "experiments/phase24_sufficiency_frontier/evaluate.py", P24_EVALUATE_SHA256),
    )
    for commit, relative_path, expected_sha in sources:
        content = subprocess.check_output(
            ["git", "show", f"{commit}:{relative_path}"], cwd=repo_root
        )
        actual_sha = hashlib.sha256(content).hexdigest()
        if actual_sha != expected_sha:
            raise ValueError(f"Pinned source hash mismatch for {commit}:{relative_path}: {actual_sha}")


def axial_delta_deg(candidate_deg: float, reference_deg: float) -> float:
    return math.remainder(candidate_deg - reference_deg, 180.0)


def geometry(window: dict[str, Any]) -> dict[str, Any] | None:
    return (window.get("geometry") or {}).get("geometry_model")


def eligible(window: dict[str, Any]) -> tuple[bool, list[str]]:
    reasons: list[str] = []
    if (window.get("geometry") or {}).get("status") != "GEOMETRY_READY":
        status = (window.get("geometry") or {}).get("status", "missing status")
        detail = (window.get("geometry") or {}).get("reason")
        reasons.append(f"Robust estimator did not return GEOMETRY_READY ({status}).")
        if detail:
            reasons.append(str(detail))
        return False, reasons

    model = geometry(window) or {}
    walls = model.get("walls") or []
    gap_count = len(model.get("spacings_m") or [])
    if int(model.get("wall_count") or 0) < 3:
        reasons.append("Fewer than three distinct walls are supported.")
    if gap_count < 2 or not model.get("spacing_corroborated_multi_gap", False):
        reasons.append("Spacing lacks two corroborated gaps.")
    if not walls or any(int(wall.get("unique_frame_count") or 0) < 2 for wall in walls):
        reasons.append("At least one accepted wall has fewer than two distinct supporting frames.")
    if model.get("row_direction_deg") is None or model.get("row_spacing_m") is None:
        reasons.append("Orientation or spacing estimate is missing.")
    return not reasons, reasons


def parameter_delta(candidate: dict[str, Any], reference: dict[str, Any]) -> dict[str, float]:
    """Use Phase 2.4's no-lane-relabeling anchor residual at a fixed station."""
    angle = axial_delta_deg(float(candidate["row_direction_deg"]), float(reference["row_direction_deg"]))
    ref_angle = math.radians(float(reference["row_direction_deg"]))
    along = np.array([math.sin(ref_angle), math.cos(ref_angle)])
    normal = np.array([math.cos(ref_angle), -math.sin(ref_angle)])
    delta_anchor = np.asarray(candidate["row_anchor_xy_odom_m"], dtype=float) - np.asarray(
        reference["row_anchor_xy_odom_m"], dtype=float
    )
    anchor_phase = float(delta_anchor @ normal - (delta_anchor @ along) * math.tan(math.radians(angle)))
    return {
        "orientation_delta_deg": angle,
        "spacing_delta_m": float(candidate["row_spacing_m"]) - float(reference["row_spacing_m"]),
        "anchor_phase_delta_m": anchor_phase,
    }


def projected_lattice_change(width_m: float, length_m: float, delta: dict[str, float]) -> float:
    """Match Phase 2.4's corresponding-lane displacement equation.

    The synthetic fixtures assume 1 m nominal row spacing, 2 m headland,
    0.30 m clearance, and crop termination 2.8 m from the longitudinal edge.
    This is a geometric sensitivity calculation, not calibrated uncertainty.
    """
    max_row_id = math.floor(width_m / 2.0 - HEADLAND_M - CLEARANCE_M)
    row_ids = range(-max_row_id, max_row_id + 1)
    angle = math.radians(delta["orientation_delta_deg"])
    across_error = [
        row_id * ((1.0 + delta["spacing_delta_m"]) / math.cos(angle) - 1.0)
        + delta["anchor_phase_delta_m"]
        for row_id in row_ids
    ]
    along_offset = (length_m / 2.0 - CROP_END_M) * math.tan(angle)
    return max(abs(across + along) for across in across_error for along in (-along_offset, along_offset))


def transition(candidate: dict[str, Any], reference: dict[str, Any]) -> dict[str, Any]:
    delta = parameter_delta(candidate, reference)
    parameter_ok = (
        abs(delta["orientation_delta_deg"]) <= AXIS_LIMIT_DEG
        and abs(delta["spacing_delta_m"]) <= SPACING_LIMIT_M
        and abs(delta["anchor_phase_delta_m"]) <= ANCHOR_PHASE_LIMIT_M
    )
    projected = {
        f"{width:g}x{length:g}m": projected_lattice_change(width, length, delta)
        for width, length in FIELD_SIZES
    }
    return {
        **delta,
        "parameter_limits_pass": parameter_ok,
        "projected_change_by_field_m": projected,
        "projected_limit_pass_by_field": {
            key: value <= PROJECTED_CHANGE_LIMIT_M for key, value in projected.items()
        },
    }


def stage_evidence(window: dict[str, Any]) -> dict[str, Any]:
    model = geometry(window) or {}
    walls = model.get("walls") or []
    passed, reasons = eligible(window)
    diagnostic = window.get("diagnostic") or {}
    return {
        "kind": window.get("kind"),
        "requested_budget": window.get("budget"),
        "rgbd_pairs": window.get("n_images"),
        "actual_distance_m": window.get("distance_m"),
        "valid_causal_pairs": window.get("valid_pairs"),
        "observation_count": window.get("observation_count"),
        "geometry_status": (window.get("geometry") or {}).get("status"),
        "diagnostic_status": diagnostic.get("status"),
        "planner_status_context_only": (window.get("planner") or {}).get("status"),
        "eligible_pattern_evidence": passed,
        "eligibility_reasons": reasons,
        "row_direction_deg": model.get("row_direction_deg"),
        "row_spacing_m": model.get("row_spacing_m"),
        "row_anchor_xy_odom_m": model.get("row_anchor_xy_odom_m"),
        "wall_count": model.get("wall_count"),
        "supported_gap_count": len(model.get("spacings_m") or []),
        "multi_gap_corroborated": model.get("spacing_corroborated_multi_gap"),
        "unique_frames_per_wall": [wall.get("unique_frame_count") for wall in walls],
        "direction_uncertainty_deg_descriptive": model.get("row_direction_uncertainty_deg"),
        "spacing_mad_m_descriptive": model.get("spacing_mad_m"),
        "longest_contiguous_observed_span_m": model.get("longest_contiguous_observed_span_m"),
        "common_longitudinal_extent_m": model.get("common_longitudinal_extent_m"),
        "endpoints_all_observed": model.get("endpoints_all_observed"),
    }


def model_from_stage_evidence(evidence: dict[str, Any]) -> dict[str, Any]:
    return {
        "row_direction_deg": evidence["row_direction_deg"],
        "row_spacing_m": evidence["row_spacing_m"],
        "row_anchor_xy_odom_m": evidence["row_anchor_xy_odom_m"],
    }


def ordered_windows(folder: Path) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    index = json.loads((folder / "input.json").read_text())
    if index.get("db3_sha256") != EXPECTED[folder.name]["db3_sha256"]:
        raise ValueError(f"DB3 hash mismatch for {folder.name}")
    if index.get("metadata_sha256") != EXPECTED[folder.name]["metadata_sha256"]:
        raise ValueError(f"metadata hash mismatch for {folder.name}")
    if index.get("indexed_pairs") != EXPECTED[folder.name]["pairs"]:
        raise ValueError(f"paired-frame count mismatch for {folder.name}")

    windows_path = folder / "windows.json"
    all_windows = json.loads(windows_path.read_text())
    initial = [window for window in all_windows if window.get("start_percent") == 0]
    selected = []
    for budget in DISTANCE_STAGES:
        matches = [window for window in initial if window.get("kind") == "distance" and window.get("budget") == budget]
        if len(matches) != 1:
            raise ValueError(f"Expected exactly one {budget:g} m prefix in {folder.name}; found {len(matches)}")
        selected.append(matches[0])
    complete = [window for window in initial if window.get("kind") == "complete"]
    if len(complete) != 1:
        raise ValueError(f"Expected exactly one complete window in {folder.name}")
    return selected + complete, {
        **EXPECTED[folder.name],
        "bag_id": folder.name,
        "db3_sha256": index["db3_sha256"],
        "metadata_sha256": index["metadata_sha256"],
        "indexed_pairs": index["indexed_pairs"],
        "phase23_windows_sha256": sha256(windows_path),
        "phase23_prefix_equivalence_ns": index.get("prefix_equivalence_ns"),
    }


def run_size_case(
    bag_id: str,
    label: str,
    field_size: tuple[int, int],
    windows: list[dict[str, Any]],
) -> dict[str, Any]:
    width_m, length_m = field_size
    streak: list[tuple[dict[str, Any], dict[str, Any]]] = []
    trace = []
    stop_window = None
    stop_reason = None

    for window in windows:
        evidence = stage_evidence(window)
        item: dict[str, Any] = {
            **evidence,
            "field_fixture_m": {"width": width_m, "length": length_m},
            "status": "CONTINUE",
            "reasons": [],
        }
        model = geometry(window)
        if not evidence["eligible_pattern_evidence"]:
            streak = []
            item["reasons"] = list(evidence["eligibility_reasons"])
        else:
            streak.append((window, model))
            if len(streak) > REQUIRED_CONSECUTIVE:
                streak = streak[-REQUIRED_CONSECUTIVE:]
            if len(streak) < REQUIRED_CONSECUTIVE:
                needed = REQUIRED_CONSECUTIVE - len(streak)
                item["reasons"] = [
                    f"Pattern evidence is eligible, but {needed} more consecutive eligible prefix(es) are required to test stability."
                ]
            else:
                checks = [transition(streak[i][1], streak[i - 1][1]) for i in (1, 2)]
                item["two_transition_stability"] = checks
                failed = []
                for transition_index, check in enumerate(checks, start=1):
                    if not check["parameter_limits_pass"]:
                        failed.append(f"transition {transition_index} exceeds an inherited parameter-change limit")
                    projected = check["projected_change_by_field_m"][f"{width_m:g}x{length_m:g}m"]
                    if projected > PROJECTED_CHANGE_LIMIT_M:
                        failed.append(
                            f"transition {transition_index} projects {projected:.3f} m change for this field fixture "
                            f"(limit {PROJECTED_CHANGE_LIMIT_M:.2f} m)"
                        )
                if failed:
                    item["reasons"] = failed
                else:
                    item["status"] = "STOP_EXPERIMENTAL"
                    item["reasons"] = [
                        f"Three consecutive prefixes have corroborated multi-gap geometry and both changes remain "
                        f"within the experimental limits for {width_m:g}x{length_m:g} m."
                    ]
                    stop_window = window
                    stop_reason = item["reasons"][0]
        trace.append(item)
        if item["status"] == "STOP_EXPERIMENTAL":
            break

    exhausted = stop_window is None and bool(trace) and trace[-1]["kind"] == "complete"
    return {
        "bag_id": bag_id,
        "recording": label,
        "field_fixture_m": {"width": width_m, "length": length_m},
        "status": "STOP_EXPERIMENTAL" if stop_window is not None else "CONTINUE",
        "stop_prefix": stage_evidence(stop_window) if stop_window is not None else None,
        "recording_exhausted": exhausted,
        "reasons": [stop_reason] if stop_reason else (trace[-1]["reasons"] if trace else ["No prefix was evaluated."]),
        "decision_trace": trace,
        "posthoc_complete_reference_comparison": None,
    }


def compare_stops_to_complete_reference(
    field_status: list[dict[str, Any]], complete_model: dict[str, Any] | None
) -> None:
    """Add offline comparisons only after the prefix decisions are frozen."""
    if complete_model is None:
        return
    for item in field_status:
        stop = item.get("stop_prefix")
        if stop is None:
            continue
        delta = parameter_delta(model_from_stage_evidence(stop), complete_model)
        item["posthoc_complete_reference_comparison"] = {
            **delta,
            "projected_deviation_from_complete_reference_m": {
                f"{w:g}x{h:g}m": projected_lattice_change(w, h, delta)
                for w, h in FIELD_SIZES
            },
            "interpretation": "Post-hoc agreement with the complete causal development result; not ground truth and not used by the status rule.",
        }


def all_prefix_reference_comparisons(
    windows: list[dict[str, Any]], complete_model: dict[str, Any] | None
) -> list[dict[str, Any]]:
    if complete_model is None:
        return []
    output = []
    for window in windows:
        model = geometry(window)
        if not model or (window.get("geometry") or {}).get("status") != "GEOMETRY_READY":
            continue
        delta = parameter_delta(model, complete_model)
        output.append({
            **stage_evidence(window),
            "posthoc_delta_from_complete": delta,
            "posthoc_projected_deviation_by_field_m": {
                f"{w:g}x{h:g}m": projected_lattice_change(w, h, delta)
                for w, h in FIELD_SIZES
            },
            "interpretation": "Post-hoc agreement with complete causal development result only; never used by the prefix status decision.",
        })
    return output


def make_report(output_dir: Path, payload: dict[str, Any]) -> None:
    lines = [
        "# Adaptive acquisition proof of concept: initial results",
        "",
        f"Experiment: `{EXPERIMENT_ID}`  ",
        f"Evaluation source commit: `{payload['source_commit']}`  ",
        f"Base develop: `{payload['base_develop']}`  ",
        "Evidence: archived Phase 2.3 causal prefix outputs; no raw bag was reopened.",
        "",
        "The status is an exploratory row-pattern acquisition signal only. It is not mission approval, a field-safety decision, a calibrated uncertainty estimate, or evidence of physical accuracy.",
        "",
        "## Conservative status across the Phase 2.4 size envelope",
        "",
        "The overall result is `STOP_EXPERIMENTAL` only if all nine synthetic field fixtures have a size-specific stop; otherwise it is `CONTINUE`.",
        "",
        "| Recording | Overall status | Size fixtures with stop | Earliest to latest size-specific stop | Exhausted without a stop |",
        "|---|---|---:|---|---|",
    ]
    for case in payload["recordings"]:
        stops = [item for item in case["field_size_status"] if item["status"] == "STOP_EXPERIMENTAL"]
        distances = [float(item["stop_prefix"]["actual_distance_m"]) for item in stops]
        status = "STOP_EXPERIMENTAL" if len(stops) == len(FIELD_SIZES) else "CONTINUE"
        span = f"{min(distances):.2f}–{max(distances):.2f} m" if distances else "none"
        continuing = [item for item in case["field_size_status"] if item["status"] == "CONTINUE"]
        exhausted = "yes" if continuing and all(item["recording_exhausted"] for item in continuing) else "no"
        lines.append(f"| {case['recording']} | `{status}` | {len(stops)}/9 | {span} | {exhausted} |")

    lines.extend(["", "## Size-specific stop candidates", "", "| Recording | Fixture (m) | Status | Prefix (pairs / travel) | Post-hoc angle / spacing / anchor-phase difference from complete | Projected difference at this size / worst of 9 fixtures |", "|---|---:|---|---:|---:|---:|"])
    for case in payload["recordings"]:
        for item in case["field_size_status"]:
            stop = item["stop_prefix"]
            if not stop:
                continue
            reference = item.get("posthoc_complete_reference_comparison") or {}
            projected = reference.get("projected_deviation_from_complete_reference_m") or {}
            max_projected = max(projected.values()) if projected else None
            width = item["field_fixture_m"]["width"]
            length = item["field_fixture_m"]["length"]
            same_size_projected = projected.get(f"{width:g}x{length:g}m")
            angle = reference.get("orientation_delta_deg")
            spacing = reference.get("spacing_delta_m")
            anchor_phase = reference.get("anchor_phase_delta_m")
            lines.append(
                f"| {case['recording']} | {item['field_fixture_m']['width']} × {item['field_fixture_m']['length']} | "
                f"`STOP_EXPERIMENTAL` | {stop.get('rgbd_pairs')} / {stop.get('actual_distance_m'):.2f} m | "
                f"{angle:+.2f}° / {spacing:+.3f} m / {anchor_phase:+.3f} m | "
                f"{same_size_projected:.3f} / {max_projected:.3f} m |"
            )

    lines.extend([
        "",
        "## Prefix progression for the 8 × 12 m fixture",
        "",
        "This small-fixture trace shows the estimates available when each status was emitted. Rows after an experimental stop are not evaluated for that fixture.",
        "",
        "| Recording | Prefix (requested / actual) | RGB-D pairs | Geometry | Walls / gaps | Direction | Direction uncertainty | Spacing | Spacing MAD | Anchor in local odom | Supported span | Status |",
        "|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ])
    for case in payload["recordings"]:
        item = next(
            value for value in case["field_size_status"]
            if value["field_fixture_m"] == {"width": 8, "length": 12}
        )
        for stage in item["decision_trace"]:
            requested = "complete" if stage["kind"] == "complete" else f"{stage['requested_budget']:g} / {stage['actual_distance_m']:.2f} m"
            direction = "—" if stage["row_direction_deg"] is None else f"{stage['row_direction_deg']:.1f}°"
            direction_uncertainty = stage["direction_uncertainty_deg_descriptive"]
            direction_uncertainty_text = "—" if direction_uncertainty is None else f"{direction_uncertainty:.2f}°"
            spacing = "—" if stage["row_spacing_m"] is None else f"{stage['row_spacing_m']:.3f} m"
            spacing_mad = stage["spacing_mad_m_descriptive"]
            spacing_mad_text = "—" if spacing_mad is None else f"{spacing_mad:.4f} m"
            anchor = stage["row_anchor_xy_odom_m"]
            anchor_text = "—" if anchor is None else f"({anchor[0]:.2f}, {anchor[1]:.2f}) m"
            span = stage["longest_contiguous_observed_span_m"]
            span_text = "—" if span is None else f"{span:.2f} m"
            lines.append(
                f"| {case['recording']} | {requested} | {stage['rgbd_pairs']} | {stage['geometry_status']} | "
                f"{stage['wall_count'] if stage['wall_count'] is not None else '—'} / {stage['supported_gap_count']} | "
                f"{direction} | {direction_uncertainty_text} | {spacing} | {spacing_mad_text} | "
                f"{anchor_text} | {span_text} | {stage['status']} |"
            )

    continuing = [case for case in payload["recordings"] if case["status"] == "CONTINUE"]
    lines.extend([
        "",
        "The reported direction uncertainty and spacing MAD are descriptive estimator outputs. The stop heuristic logs them but does not apply additional uncertainty gates; low change between windows is not evidence that the estimate itself has low uncertainty.",
        "",
        "### Why the conservative case status remains CONTINUE",
        "",
        "| Recording | Fixture (m) | Continue reason |",
        "|---|---:|---|",
    ])
    for case in continuing:
        ongoing = [item for item in case["field_size_status"] if item["status"] == "CONTINUE"]
        for item in ongoing:
            width = item["field_fixture_m"]["width"]
            length = item["field_fixture_m"]["length"]
            reasons = "; ".join(item["reasons"])
            lines.append(f"| {case['recording']} | {width} × {length} | {reasons} |")
        if case["recording"] == "Roundtrip 2":
            representative = next(
                item for item in case["field_size_status"]
                if item["field_fixture_m"] == {"width": 8, "length": 12}
            )
            distance_windows = [stage for stage in representative["decision_trace"] if stage["kind"] == "distance"]
            qualified_distance_windows = [stage for stage in distance_windows if stage["eligible_pattern_evidence"]]
            if not qualified_distance_windows:
                lines.extend([
                    "",
                    "Roundtrip 2 note: none of its distance prefixes had three-wall, two-gap eligible evidence; the 5 m estimator abstained on inconsistent spacing. The terminal complete recording supplies one eligible result, which is not enough to compare two successive changes.",
                ])

    lines.extend([
        "",
        "## Reading the result",
        "",
        "- A size-specific stop is based only on that prefix and its earlier prefixes. For a case with no earlier stop, the complete recording is just the final current window; it is not future information. Earlier stops are compared with the complete result only after their status traces are frozen.",
        "- The `0.20 m` propagation limit is borrowed from Phase 2.4's synthetic lane-sample comparison. It is a stability heuristic, not a safety margin or a bound on real field error.",
        "- Phase 2.3 planner outcomes are retained as context. `PLANNED` does not validate field boundaries, row endpoints, clearance, or mission safety; planner abstention is not by itself a reason to reject a local row-pattern estimate.",
        "- If a recording ends with `CONTINUE`, the archived data did not demonstrate the experimental stop condition. This does not establish a universal minimum acquisition.",
        "",
        "## Proposed next iteration",
        "",
        "Keep the same simple status interface, but evaluate multiple starting positions and short, medium, and long partial surveys with independent surveyed row geometry and known boundaries. Track whether each new prefix adds distinct wall, gap, or longitudinal support, and score premature stops and missed stops on held-out fields and negative cases. Only after those offline checks should the rule run in a non-actuating shadow mode; do not connect its status to mission generation or robot motion.",
        "",
        "## Reproduction and artifacts",
        "",
        "Run `evaluate.py` with the archived Phase 2.3 results as described in the experiment README. `results.json` contains every size-specific decision trace, `status.csv` is the flattened status table, `reference_comparisons.json` contains offline-only full-data comparisons, and `dimension_status.png` visualizes size-specific stop budgets.",
    ])
    (output_dir / "REPORT.md").write_text("\n".join(lines) + "\n")


def write_status_csv(path: Path, recordings: list[dict[str, Any]]) -> None:
    rows = []
    for case in recordings:
        for item in case["field_size_status"]:
            prefix = item.get("stop_prefix") or {}
            rows.append({
                "recording": case["recording"],
                "bag_id": case["bag_id"],
                "width_m": item["field_fixture_m"]["width"],
                "length_m": item["field_fixture_m"]["length"],
                "status": item["status"],
                "recording_exhausted": item["recording_exhausted"],
                "stop_requested_distance_m": prefix.get("requested_budget"),
                "stop_actual_distance_m": prefix.get("actual_distance_m"),
                "stop_rgbd_pairs": prefix.get("rgbd_pairs"),
                "stop_wall_count": prefix.get("wall_count"),
                "stop_gap_count": prefix.get("supported_gap_count"),
                "reason": " ".join(item["reasons"]),
            })
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def plot_status(path: Path, recordings: list[dict[str, Any]]) -> None:
    fig, axes = plt.subplots(1, len(recordings), figsize=(12, 4), layout="constrained")
    max_distance = max(DISTANCE_STAGES)
    palette = plt.get_cmap("viridis").copy()
    palette.set_bad("#d9d9d9")
    for ax, case in zip(axes, recordings):
        matrix = np.zeros((3, 3), dtype=float)
        labels = [["CONTINUE"] * 3 for _ in range(3)]
        for item in case["field_size_status"]:
            w = item["field_fixture_m"]["width"]
            h = item["field_fixture_m"]["length"]
            row = (8, 20, 40).index(w)
            col = (12, 30, 60).index(h)
            if item["status"] == "STOP_EXPERIMENTAL":
                distance = min(float(item["stop_prefix"]["actual_distance_m"]), max_distance)
                matrix[row, col] = distance / max_distance
                labels[row][col] = f"STOP {distance:.1f} m"
            else:
                matrix[row, col] = float("nan")
        ax.imshow(np.ma.masked_invalid(matrix), cmap=palette, vmin=0.0, vmax=1.0, aspect="auto")
        for i in range(3):
            for j in range(3):
                ax.text(j, i, labels[i][j], ha="center", va="center", fontsize=8,
                        color="white" if matrix[i, j] > .43 else "black")
        ax.set_xticks(range(3), ("12 m", "30 m", "60 m"))
        ax.set_yticks(range(3), ("8 m", "20 m", "40 m"))
        ax.set_xlabel("Synthetic field length")
        ax.set_ylabel("Synthetic field width")
        ax.set_title(case["recording"])
    fig.suptitle("Experimental stop candidate by synthetic field size\nGray: continue; color: first stop distance")
    fig.savefig(path, dpi=160)
    plt.close(fig)


def evaluate(p23_root: Path, output_dir: Path) -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    repo_root = Path(__file__).resolve().parents[2]
    verify_algorithm_sources(repo_root)
    current_commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=repo_root, text=True
    ).strip()
    provenance = []
    recordings = []
    references = []
    for bag_id, expected in EXPECTED.items():
        folder = p23_root / bag_id
        windows, source = ordered_windows(folder)
        provenance.append(source)
        size_status = [
            run_size_case(bag_id, expected["label"], size, windows)
            for size in FIELD_SIZES
        ]
        # Open the complete result only after every prefix decision is frozen.
        full = next(window for window in windows if window.get("kind") == "complete")
        complete_model = geometry(full)
        compare_stops_to_complete_reference(size_status, complete_model)
        stop_count = sum(item["status"] == "STOP_EXPERIMENTAL" for item in size_status)
        candidate_windows = [window for window in windows if window.get("kind") != "complete"]
        references.append({
            "bag_id": bag_id,
            "recording": expected["label"],
            "prefixes_vs_complete_reference": all_prefix_reference_comparisons(candidate_windows, complete_model),
            "interpretation": "Offline-only comparison against the same-bag causal complete estimate, not physical ground truth.",
        })
        recordings.append({
            "bag_id": bag_id,
            "recording": expected["label"],
            "status": "STOP_EXPERIMENTAL" if stop_count == len(FIELD_SIZES) else "CONTINUE",
            "stop_fixture_count": stop_count,
            "status_reasons": [
                "Every Phase 2.4 synthetic field size reached the experimental stop rule."
                if stop_count == len(FIELD_SIZES)
                else f"Only {stop_count}/{len(FIELD_SIZES)} synthetic sizes reached a stop; continue for the conservative size envelope."
            ],
            "field_size_status": size_status,
        })

    payload = {
        "experiment": EXPERIMENT_ID,
        "source_commit": current_commit,
        "base_develop": BASE_DEVELOP,
        "algorithm_sources": {
            "phase23_commit": P23_COMMIT,
            "phase23_run_sha256": P23_RUN_SHA256,
            "phase24_commit": P24_COMMIT,
            "phase24_evaluate_sha256": P24_EVALUATE_SHA256,
        },
        "status_scope": "experimental row-pattern acquisition signal; not mission authorization",
        "inputs": provenance,
        "rule": {
            "eligible": "GEOMETRY_READY, at least 3 walls, at least 2 corroborated gaps, and at least 2 unique contributing frames per accepted wall",
            "consecutive_eligible_prefixes": REQUIRED_CONSECUTIVE,
            "orientation_delta_limit_deg": AXIS_LIMIT_DEG,
            "spacing_delta_limit_m": SPACING_LIMIT_M,
            "anchor_phase_delta_limit_m": ANCHOR_PHASE_LIMIT_M,
            "projected_change_limit_m": PROJECTED_CHANGE_LIMIT_M,
            "projected_change_comparator": "Phase 2.4 synthetic lane-sample tolerance; not a clearance threshold or error confidence bound",
            "field_sizes_m": [{"width": w, "length": h} for w, h in FIELD_SIZES],
            "planner_status_is_gate": False,
            "complete_reference_used_in_earlier_prefix_decision": False,
            "complete_terminal_window_allowed": True,
        },
        "recordings": recordings,
    }
    (output_dir / "results.json").write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
    (output_dir / "reference_comparisons.json").write_text(json.dumps(references, indent=2, allow_nan=False) + "\n")
    write_status_csv(output_dir / "status.csv", recordings)
    plot_status(output_dir / "dimension_status.png", recordings)
    make_report(output_dir, payload)
    manifest = {
        "experiment": EXPERIMENT_ID,
        "source_commit": current_commit,
        "base_develop": BASE_DEVELOP,
        "algorithm_sources": {
            "phase23_commit": P23_COMMIT,
            "phase23_run_sha256": P23_RUN_SHA256,
            "phase24_commit": P24_COMMIT,
            "phase24_evaluate_sha256": P24_EVALUATE_SHA256,
        },
        "p23_archive_root": str(p23_root.resolve()),
        "outputs": {path.name: sha256(path) for path in sorted(output_dir.iterdir()) if path.is_file() and path.name != "archive_manifest.json"},
        "method": "read archived Phase 2.3 causal window result JSON; no raw bag read or modified",
        "measurements_kind": "recorded-derived and synthetic geometric projections",
        "robot_access": False,
    }
    (output_dir / "archive_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--p23-root", required=True, type=Path, help="Root of archived Phase 2.3 outputs")
    parser.add_argument("--output", required=True, type=Path, help="Derived-output directory outside the source tree")
    args = parser.parse_args()
    payload = evaluate(args.p23_root.resolve(), args.output.resolve())
    print(f"wrote {args.output.resolve()}; source commit {payload['source_commit']}")


if __name__ == "__main__":
    main()
