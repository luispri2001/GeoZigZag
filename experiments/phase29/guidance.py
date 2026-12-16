"""Neon adapter for GeoZigZag's offline survey status."""

import argparse
import json
import math
from pathlib import Path

SUPPORTED = "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT"


def finite(value):
    return (
        float(value) if type(value) in (float, int) and math.isfinite(value) else None
    )


def guidance(fit, config):
    if not isinstance(fit, dict) or not isinstance(config, dict):
        raise ValueError("Fit and configuration must be JSON objects")
    geometry = fit.get("geometry")
    if geometry is None:
        geometry = fit
    if not isinstance(geometry, dict) or not isinstance(geometry.get("status"), str):
        raise ValueError("Expected a GeoZigZag geometry status or survey-window fit")
    status = geometry["status"]
    diagnostics = geometry.get("diagnostics") or {}
    model = geometry.get("geometry_model") or {}
    result = dict(
        schema_version="1.0",
        kind="geozigzag.survey_guidance",
        shadow=True,
        mission_approved=False,
        geometry_status=status,
        reason=geometry.get("reason"),
        evidence=dict(
            valid_pairs=fit.get("valid_pairs"),
            pairs=fit.get("n_images"),
            last_exposure_ns=fit.get("frames_last_ns"),
        ),
    )
    evidence = result["evidence"]
    if status == SUPPORTED:
        common = finite(diagnostics.get("common_span_m"))
        contiguous = finite(diagnostics.get("longest_contiguous_observed_span_m"))
        threshold = finite(
            config.get("reconstruction", {}).get("minimum_common_span_m", 0.8)
        )
        contiguous_min = finite(diagnostics.get("min_contiguous_common_span_m"))
        evidence.update(
            common_span_m=common,
            contiguous_span_m=contiguous,
            minimum_common_span_m=threshold,
            minimum_contiguous_span_m=contiguous_min,
            common_intervals_m=diagnostics.get(
                "common_observed_coverage_intervals_m", []
            ),
        )
        walls = diagnostics.get("walls") or []
        evidence["wall_support"] = [
            dict(
                index=w.get("wall_index"),
                paired_frames=w.get("unique_frame_count"),
                observed_intervals_m=w.get("observed_coverage_intervals_m", []),
                supported_interval_m=w.get("s_interval_m"),
            )
            for w in walls
        ]
        intervals = [
            (w["index"], [finite(x) for x in w["supported_interval_m"]])
            for w in evidence["wall_support"]
            if isinstance(w["supported_interval_m"], list)
            and len(w["supported_interval_m"]) == 2
        ]
        intervals = [
            (index, bounds)
            for index, bounds in intervals
            if all(x is not None for x in bounds)
        ]
        if intervals:
            latest = max(bounds[0] for _, bounds in intervals)
            earliest = min(bounds[1] for _, bounds in intervals)
            evidence["limiting_walls"] = {
                "latest_start": [
                    index for index, bounds in intervals if bounds[0] == latest
                ],
                "earliest_end": [
                    index for index, bounds in intervals if bounds[1] == earliest
                ],
            }
        evidence["common_span_deficit_m"] = (
            None
            if threshold is None or common is None
            else max(0.0, threshold - common)
        )
        evidence["contiguous_span_deficit_m"] = (
            None
            if contiguous_min is None or contiguous is None
            else max(0.0, contiguous_min - contiguous)
        )
        result.update(
            status="MORE_LONGITUDINAL_EVIDENCE",
            observation=dict(
                view="along_row",
                objective="Extend shared observed support across the same row family.",
                operator_hint="Use a clear viewpoint facing along the rows and keep the limiting rows in view. Recheck support after each new observation.",
            ),
        )
    elif status == "GEOMETRY_READY":
        evidence.update(
            common_span_m=finite(model.get("common_observed_coverage_span_m")),
            contiguous_span_m=finite(model.get("longest_contiguous_observed_span_m")),
            rows=model.get("wall_count"),
        )
        result.update(
            status="REVIEW_MISSION_CONSTRAINTS",
            observation=dict(
                view=None,
                objective="Review boundaries, crop ends and headlands independently.",
            ),
        )
    elif fit.get("valid_pairs") == 0 or status == "NO_MATCHED_FRAMES":
        result.update(
            status="CHECK_SENSOR_INPUTS",
            observation=dict(
                view=None,
                objective="Verify RGB-D calibration, timing and pose availability.",
            ),
        )
    else:
        result.update(
            status="REVIEW_GEOMETRIC_EVIDENCE",
            observation=dict(
                view=None,
                objective="Inspect the reported geometry gate before selecting a viewpoint.",
            ),
        )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fit", type=Path)
    parser.add_argument(
        "--config",
        type=Path,
        default=Path(__file__).resolve().parents[2]
        / "configs/phase2_wildboar2_survey.json",
    )
    args = parser.parse_args()
    try:
        result = guidance(
            json.loads(args.fit.read_text()), json.loads(args.config.read_text())
        )
        print(json.dumps(result, indent=2, allow_nan=False))
    except (ValueError, OSError, TypeError, AttributeError) as exc:
        parser.exit(2, f"Cannot produce survey guidance: {exc}\n")


if __name__ == "__main__":
    main()
