# Phase 4B.2 design only · no runs authorized here

The configuration in [calibration.json](experiments/phase4b1/calibration.json)
reserves disjoint seed ranges. A seed alone is insufficient isolation. Hash
layouts, crop placement, gap masks, sensor streams and parent generation seeds
to exclude duplicates and related variants across splits. Lock image, software,
robot geometry, budgets, interventions, scoring, timing, stopping rules and
failure handling before opening each split. No world was generated.

| Purpose | Proposed seeds | Use |
|---|---|---|
| Development | 40001–40012 | Six condition cells twice. Debug geometry, fit nuisance scales and iterate only here. Expand with fresh development IDs if needed. |
| Frozen calibration | 41001–41030 | Eight regular/irregular, eight staggered over range, eight canopy/gap/dropout, six persistent yaw. One world score per frozen policy. |
| Alarm stress | 41031–41036 | Two over-budget 30 m, two sloped, two jump/blocked-flank trials. Audit abstention separately. |
| Pilot | 42001–42024 | Four length/range ratios (0.47, 0.90, 1.20, 1.87) × three structures × two seeds. Paired, locked screening. |
| Confirmation | 43001–43060 | Future paired confirmation after separate review, one locked analysis. |

Stratify 4–7 rows, 0.82–1.45 m irregular spacing, alternating side, randomized bearing,
±25° spawn yaw, ±1.5 m stagger, 0.8–2 m gaps, missing pixels, 12–20 mm correlated
position errors, persistent 0.25–0.50° yaw and 3–5° terrain stress. These are
design inputs, not measured sensor specifications. Randomization must preserve
the intended deployment mixture. Fixed strata are not automatically exchangeable.

## Precision and leakage

Twelve worlds can screen gross failures. For simultaneous 95% split conformal
coverage the rank is ceil(0.95(n+1)). At 12 there is no finite rank, at 20 it
is 20, at 24 it is 24. A 98% target needs at least 49 worlds. Zero events in
24 independent trials still gives a one-sided 95% upper binomial limit of
1−0.05^(1/24) ≈ 11.7%. Reserve 36 as proposed in the later review, separating
30 prespecified ordinary worlds (90% rank 28) from six stress cases. Never
remove an ordinary world because it abstained. The 5% and 2% design gates
have no frequentist safety interpretation.

Fit foliage, range noise, persistent pose floors, gap lengths, hazard scales,
decorrelation, false ground/weed rates, dependence and alarm cutoffs on development.
Freeze a stopping policy before collecting scores. For each stopped record, form
vectors of signed wall distances on both sides at both ends of all aisles,
with standard deviations from the full heading/intercept Jacobian. Use the
maximum absolute standardized error within a world, including repeated runs.
Missing required geometry gets an infinite score. The helper in
[calibration.py](experiments/phase4b1/calibration.py) checks identities,
completeness and rank. To map an absolute z-score quantile to covariance
inflation for a nominal central 90% Gaussian band, use max(1, quantile/1.644854).
Freeze the scale before pilot. A change to stopping caused by applying the scale
requires fresh independent validation of the resulting policy. Do not iterate
on calibration worlds or claim optional-stopping coverage. Check tail calibration,
joint mission errors and conditional coverage separately from transverse scores.

## Proposed review gates

Require passing invariants, adequate continuous soil in known resolvable
development cases, no unsafe false confirmations on constructed conflicts,
verified boundary evidence, stable numerical decisions near both cutoffs and
review of all false refusals before opening calibration. Presently blocked by
the historical absence of far strips and missing verified boundaries.
Freeze per-world false certification (both all-world and conditional on commit),
correct abstention, safe completion, interval coverage and width, row counts,
end errors, open tails, minimum clearance, crop intersections, coverage,
distance including return, time, resource use and failed trials. Compare identical
motion shields, starts and budgets. Stop for review at >10% false certifications,
<85% simultaneous coverage or >25% false abstentions on solvable short fields.
Use paired world-level intervals and report denominators. A hypothetical 15%
travel improvement is a pilot screen only, conditional on no safety degradation.
Power any eventual binary confirmatory comparison from discordant pairs before
unlocking confirmation. No advanced policy is implemented or selected here.
