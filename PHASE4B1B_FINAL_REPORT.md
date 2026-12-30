# Phase 4B.1b · Longitudinal observability recovery

**OB-R1 decision. Retain L0 as the reference and L1 for offline diagnostics.
Hold new simulation and Phase 4B.2.** No new field data, robot connection,
mission dispatch, merge or advanced control policy occurred.

## Executive findings

1. **Cause.** The original per-view percentile compressed distant crop support.
   A separate model required continuous row-specific soil where the deterministic
   method pooled a few headland points across the field. The initial prior
   dominated the unobserved continuation.
2. **Loss.** Of 343 broad far-soil returns in retrospective evaluation windows,
   159 reached the angular filter and three survived it. Zero continuous bands
   survived. Even raw returns span at most 0.284 m continuously in one view.
3. **Audit.** Frozen 0f67410 already resolves B2, rank/floor B3 and B6.
   B4 persists in the legacy model. B5 describes a real fixed-sample limitation
   but ignores optional checks. B7's sign-only reproduction misdiagnoses a drop.
4. **Alternatives.** On 87 far ends, median absolute visible-support error
   decreases from 2.438 m to 0.178 m (L0 point error 0.189 m). The start proxy
   worsens from 0.104 m to 0.214 m (L0 0.224 m). Neither L1 nor L2 identifies
   any of the 174 individual limits. No scientific superiority is established.
5. **Abstention.** All 24 histories lack adequate independent terminal-ground
   evidence. Five recovered dry runs still intersect stems. A veto is justified
   even when the last visible crop happens to be close to the true endpoint.
6. **Acquisition need.** Observe behind each row at shorter range, with
   independent angles and continuous, verified ground. Preserve negative
   controls for staggered rows and gaps.
7. **Model selection.** L2 produces no additional identified endpoint or
   diagnostic path over L1. Preserve it for sensitivity analysis only.
8. **Gate.** Inadequate observability and poor interval inclusion are P0
   blockers for this design. No diagnostic Gazebo session or calibration was run.

## Evidence package

- [Independent audit](AUDIT_RECONCILIATION.md)
- [Evidence funnel](LONGITUDINAL_EVIDENCE_FORENSICS.md)
- [Baseline reconstruction](DETERMINISTIC_VS_PROBABILISTIC_EVIDENCE.md)
- [Paired comparison](LONGITUDINAL_MODEL_COMPARISON.md)
- [481 prefix records](PHASE4B1B_OFFLINE_RESULTS.csv)
- [Statistical decision](PHASE4B2_GO_NO_GO.md)
- [Protocol and reproduction](experiments/phase4b1b/PROTOCOL.md)

The complete branch retains the original implementation unchanged. The new
sensor-only alternative is geozigzag/recon_prob/observability.py at c15b796.
All numbers are retrospective simulated observations or explicitly labeled
synthetic tests. There are 24 sessions with repeated worlds, not 24 independent
prospective experiments.
