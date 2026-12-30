# Historical simulation replay · eeaa3d2

## Population and estimands

All 24 anchored Phase 3D histories located by the Phase 4A iterator were
replayed, including stopped and edited scenarios. They represent 11 distinct
seed values, 481 chronological prefixes, 3–8 estimated rows and 3,582 directed
row-end records. Counts agree at 437 prefixes and all 24 final observations.
Indices are matched in sorted lateral order only when counts agree. This
conditional scoring can miss swaps. Runs, prefixes and rows are dependent.
Ground truth is read only after inference and omission replay. The scorer
uses the archived orientation and spherical world origin to map the true row
midpoint and first/last stems into the fixed survey basis.

Historical readiness and longitudinal confirmation are different events.
For a matched planning comparison, both sides use the same GPS coverage
generator, all candidate lanes, southwest start, 0.50 m samples, 0.30 m clearance,
1.15 m headland and 0.85 m exit margin. These offline probes bypass dispatch
entirely. They are not historical exports or executed trajectories. The
deterministic probe uses the envelope of the archived prefix spans. The B+
probe uses corrected intercepts and heading, with the signed 90th percentile
for confirmed ends and observed crop support otherwise. A support proxy is
the furthest per-view 95th crop percentile in that direction. Never interpret
this fallback as a posterior endpoint. WGS84 waypoints are projected back into
the fixed basis for risk. The independent scorer compares them with stems
and nominal aisle segments under the original 4A geometry metric.

## Final results

| Measure | Deterministic | B+ |
|---|---:|---:|
| Median absolute transverse error at row midpoint | 10.25 mm | 10.95 mm |
| Mean absolute transverse error | 13.42 mm | 12.57 mm |
| Median absolute start error | 0.224 m | 32.520 m |
| Median absolute far error | 0.189 m | No finite posterior medians |
| Diagnostic plans intersecting one or more stems | 5/24 | 17/24 |
| Stem intersections summed over dry runs | 11 | 41 |
| Median nominal aisle coverage | 100% | 89.89% |
| Headland boundary violations under 4A scoring | 0 | 0 |

All 87 final row midpoints fall in the uncalibrated Gaussian 95% bands.
Median transverse SD is 58.58 mm. This over-wide result gives little evidence
for nominal coverage. Far intervals contain 70/87 labels, all 87 intervals
are open and median open mass is 0.583. Start intervals contain only 25/87
labels, five are bounded and median open mass is 0.457. The very large start
error is real in this replay. A prior extending toward −35 m and beyond
dominates weak evidence, placing finite medians far outside the observed
field. They are excluded from planning by the observability gate. Signed
median far support error was −2.438 m. No interpolation or finite tail
substitution was used to compute errors.

Of 191 near-end soil strips only 14 met the confirmation geometry before
weighting and association. There were **zero qualifying far strips even at
the likelihood stage**. High aggregate counts of row-corridor soil mostly
describe foreground observations. They cannot establish continuous ground
behind a row. The range-dependent yaw filter further restricts distant soil.
The posterior is unsuitable for estimating field length in this population.
A field calibrated to this failure distribution would not repair missing
observability. No conflicts crossed the alarm threshold in these histories.

All 481 prefixes abstained for insufficient evidence. No historical knowledge of
verified return actions, independent boundary clearance, exterior omission risk
or prospective calibration was supplied. Unknown and boundary indicators thus
force joint failure to one. Even excluding those external inputs the median
conditional modeled failure is 0.99875 (range 0.99625–1), dominated by early
turn and open tails. This is a conservative model output, not measured crash
frequency. The deterministic evaluator confirms longitudinally in 17/24
final histories. None of those 17 deterministic probes intersects a stem.
Ten of their B+ probes do. These are vetoed counterfactual plans. There are
zero B+ commitments, so conditional false certification is undefined.

## Cases and fragility

* D04 both runs and D09 have complete diagnostic coverage and no intersections.
  Narrow/wide irregular D05 has one B+ intersection against zero deterministic.
  D12's three B+ probes cover 52.6–58.0% and intersect 2–3 stems each.
  Manual edits were not supplied to blind inference.
* D06 reproduces deterministic errors −4.895 and −3.114 m on the first two
  rows despite field-level confirmation. Their B+ support errors are −0.666
  and −3.611 m. All four far medians remain open. No individual row is certified.
* D11 auto11 becomes transversely ready at view 14 and deterministically
  confirmed at 28 after exterior reconnaissance. B+ diagnostic coverage
  rises from approximately 54% at 14 to 100% at 28, with final far tail masses
  0.681, 0.702 and 0.727. Removing view 28 (zero-based 27) revokes deterministic
  confirmation in the 4A refit. Under fixed B+ association it changes one
  endpoint state and shifts the largest tail by 0.049. B+ never certifies it.
* The 750 deletions include 481 singles, 167 disjoint three-view blocks and
  102 five-view blocks with trailing partial blocks. They change at least one
  state in 29, 29 and 32 trials respectively. Maximum absolute tail changes
  are 0.303, 0.371 and 0.371. No positive B+ decision existed to revoke.
  Deletions recompute the evidence weights and joint fit but condition on the
  full session's association basis. They cannot estimate the impact of a
  changed closed-loop policy or full resegmentation.

![D06, D11 and synthetic convergence](experiments/phase4b1/diagnostics.png)

![D11 conditional geometry](experiments/phase4b1/field.png)
