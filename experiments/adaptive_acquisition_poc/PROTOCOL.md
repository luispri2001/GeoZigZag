# Adaptive field acquisition proof of concept

Experiment ID: `GZP2-ADAPTIVE-ACQUISITION-POC-20261214`

## Question and hypothesis

Can a small, dimension-aware rule report when a causal sequence of local row-pattern estimates has become stable enough to stop collecting observations for further offline analysis?

**H1:** A rule that requires repeated robust geometry, multiple independently corroborated row gaps, and small propagated changes will produce different experimental stop budgets for different field dimensions, while continuing on prefixes with weak or inconsistent evidence.

**H0:** The rule either cannot identify stable prefixes in these recordings or identifies stop candidates that disagree materially with each recording's causal full-data reference.

## Scope and inputs

- Use only the archived Straight, Roundtrip 1, and Roundtrip 2 recordings.
- Evaluate the initial, causally ordered acquisition from start position `0%` at increasing traveled-distance prefixes: requested `0.25, 0.5, 1, 2, 3, 5 m`, then the complete recording where no earlier stop is reached.
- Reuse the Phase 2.3 per-prefix results and the Phase 2.4 synthetic error-propagation model. Do not rerun RGB-D extraction or alter either estimator.
- The Phase 2.3 window results were derived with causal RGB-D pairing, calibration, TF and IMU cutoffs. The complete recording may be the terminal current window only if no earlier stop candidate occurred; it is not a future observation relative to itself. For any earlier-prefix stop, the complete result is reserved for a separate post-hoc agreement comparison and cannot affect that decision.
- Coordinates and error comparisons are local recorded `odom`. The prior experiments describe these as warm-localization recordings.

Frozen provenance:

| Recording | Phase 2.3 paired frames | DB3 SHA-256 | Metadata SHA-256 |
|---|---:|---|---|
| Straight (`geozigzag_straight_20261210_125000`) | 564 | `bc98e5a13fc0dba33c1ae13b4da4918b2c5711125ef709ea085439e1bb708af6` | `26039458dde4e462658f7720ab96a9e5fcee64d88beadbc7efca3bbcfd1ae4db` |
| Roundtrip 1 (`geozigzag_roundtrip_20261210_125159`) | 583 | `42ccd4749099fb12c079f74aee9aacc4258c58fa39d08cdb167e4d60c9065b74` | `57294ed450a29cdc88c547da4e36924659c99ca38d54309381733d4d6a047401` |
| Roundtrip 2 (`geozigzag_roundtrip_20261210_125243`) | 632 | `a0bea9cb3ee8ba36dc23b346c356db6962ea763ef8cf3e6ed30e63dd428fc207` | `9d943416309345d1659f2ec85d9ee7cced869b8d541863437fc6f2ab6b349f70` |

The recorded Phase 2.3 source blob is from commit `8c5c7393ad87f154fb9862a8a4b38b8c7110bda6` with SHA-256 `8ec37579bb90a580578e32611b7cbb80b66e0778456c96ed318e70fa8b20fae2`. Phase 2.4's evaluation source is from commit `e7324cb8daad2c042571699e88109332450cb180` with SHA-256 `12986425933bd9ba73e26e34a77906f48b84cf77a78544f5225ec18c94daf832`. The runner checks both source blobs before scoring. The lane-error projection inherits Phase 2.4's synthetic model: 1 m nominal rows, 2 m headlands, 0.30 m clearance, crop termination 2.8 m from the longitudinal edge, and widths `8, 20, 40 m` by lengths `12, 30, 60 m`.

## Frozen experimental stop heuristic

The status is specific to a hypothetical rectangular field size. It is not a production decision, confidence estimate, mission approval, or clearance check.

1. A prefix is eligible only when the unchanged robust estimator reports `GEOMETRY_READY`, at least three walls, at least two supported gaps with `spacing_corroborated_multi_gap=true`, and at least two distinct frames contributing to every accepted wall.
2. Require three consecutive eligible distance prefixes. This yields two successive changes in estimated geometry.
3. For each adjacent pair, calculate axial orientation change, spacing change, and cross-track anchor-phase change at the earlier estimate's anchor station. Keep the Phase 2.3 comparison limits: `3 deg`, `0.10 m`, and `0.25 m`, respectively.
4. Transfer those same parameter changes through the Phase 2.4 row-lattice projection for the selected synthetic field. Require the largest corresponding lane-position change to be no more than `0.20 m` for each of the two transitions. This borrows Phase 2.4's lane-sample comparison tolerance only as an experimental stability envelope; it is not a physical uncertainty bound or safety margin.
5. Emit `STOP_EXPERIMENTAL` at the earliest prefix meeting all checks for that field size. Otherwise emit `CONTINUE` with explicit unmet reasons. The planner's status is reported as context and does not authorize or deny the acquisition stop.

If the recording ends without a stop candidate, report `CONTINUE` and `recording_exhausted=true`; this means the available bag cannot demonstrate the stop condition. Do not search future prefixes after a stop when computing the status for that field size. After all status traces are frozen, the complete causal result may be used as the development reference to score earlier stops.

## Measures

- Acquired RGB-D pair count, actual traveled distance, valid causal pairs, and observation count.
- Estimator readiness, supported wall count, corroborated gap count, distinct frame support per wall, observed longitudinal span, direction, spacing, anchor, direction uncertainty, spacing MAD, and planner status.
- Adjacent-prefix parameter changes and projected cross-track row-lattice change for each synthetic size.
- Earliest size-specific status and reasons for continuing or stopping.
- Post-hoc angle, spacing, anchor-phase, and projected lattice differences from the complete causal result. These are agreement with a development reference, not ground-truth accuracy.

## Stopping rule for the experiment

Stop after one deterministic evaluation of the existing archived windows for the three recordings. Do not rerun image decoding, RGB-D extraction, sensor-ablation variants, or robot-side work. Preserve all statuses, including no-stop and disagreement cases.

## Protocol note

The Phase 2.3/2.4 reports and schemas were inspected before defining this proof of concept. Its parameter limits are inherited from Phase 2.3, and its `0.20 m` propagation comparator is inherited from the Phase 2.4 synthetic lane scorer. The three-prefix stability rule and size-specific status are new exploratory heuristics, not preregistered or calibrated thresholds. Results must therefore be reported as a retrospective prototype evaluation, not a prospective test of a frozen production rule.

## Confounders and limitations

- One initial start per recording is used for this proof of concept; windows overlap and are not independent replicates.
- These are development recordings, not an independent field holdout. The complete result is not ground truth.
- The selected sizes are synthetic sensitivity fixtures. No actual field boundary or crop termination is supplied here.
- Stability between adjacent estimates does not bound unobserved structures, systematic calibration or localization errors, full-field row changes, or physical clearance.
- Phase 2.3's full-data planner candidate can abstain even when row parameters are available; no planner result in this study is a mission-safety validation.
- The stop thresholds are inherited comparators from earlier experiments, not calibrated for stopping live acquisition.

## Reproduction

From the repository root, with the archived Phase 2.3 result directory available:

```bash
python3 experiments/adaptive_acquisition_poc/evaluate.py \
  --p23-root /absolute/path/to/GZP2-P23-MINIMUM-ACQUISITION-20261212 \
  --output /absolute/path/to/GZP2-ADAPTIVE-ACQUISITION-POC-20261214
```

The command reads the three archived `windows.json` and `input.json` files and writes only derived JSON, CSV, PNG, and a report to the requested output directory. It does not open or modify raw recordings.
