# Adaptive acquisition proof of concept

This experiment adds a small decision adapter over the archived Phase 2.3 causal prefix results. It does not change or rerun the RGB-D reconstruction, the robust geometry gates, the planner, or the Phase 2.4 sensitivity model.

The adapter reports `CONTINUE` or `STOP_EXPERIMENTAL` for each of the nine synthetic field-size fixtures used by Phase 2.4. A stop requires three successive prefixes with robust geometry, at least three supported walls, two corroborated gaps, and repeat support on every wall. Both adjacent parameter changes must remain within the Phase 2.3 comparison limits. Their predicted lane-pattern displacement must also remain within 0.20 m for the selected synthetic size. The stop is only a research signal for when to stop gathering observations to refine a representative row pattern; it is not permission to plan or execute a mission.

The overall case status is conservative: it is `STOP_EXPERIMENTAL` only if all nine fixture sizes meet the rule. Otherwise it is `CONTINUE`, with size-specific reasons in the output.

## Reproduce from archived Phase 2.3 results

This command uses only the archived `input.json` and `windows.json` files. It verifies the recording hashes recorded by Phase 2.3 and writes derived files outside the repository. It does not read or modify the original bags.

```bash
MPLCONFIGDIR=/tmp MPLBACKEND=Agg python3 experiments/adaptive_acquisition_poc/evaluate.py \
  --p23-root /absolute/path/to/GZP2-P23-MINIMUM-ACQUISITION-20261212 \
  --output /absolute/path/to/GZP2-ADAPTIVE-ACQUISITION-POC-20261214
```

Expected input folders:

```text
GZP2-P23-MINIMUM-ACQUISITION-20261212/
├── geozigzag_straight_20261210_125000/{input.json,windows.json}
├── geozigzag_roundtrip_20261210_125159/{input.json,windows.json}
└── geozigzag_roundtrip_20261210_125243/{input.json,windows.json}
```

Output files:

- `results.json`: size-specific decision traces, evidence and reasons.
- `status.csv`: flattened status by recording and synthetic field size.
- `reference_comparisons.json`: post-hoc prefix comparison with the complete causal result. These values never feed the stop status.
- `dimension_status.png`: first experimental stop distance by synthetic size; continuation cases are grey.
- `REPORT.md`: concise results and scope limits.
- `archive_manifest.json`: output checksums and source provenance.

The 0.20 m transfer limit comes from Phase 2.4's synthetic path-following comparison. It is an exploratory stability screen, not an uncertainty interval or collision-clearance constraint. The recordings were acquired with localization already available and offer only one selected start in this POC. Read [PROTOCOL.md](PROTOCOL.md) before interpreting any result.
