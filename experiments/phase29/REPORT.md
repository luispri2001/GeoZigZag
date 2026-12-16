# Phase 2.9 | Complementary longitudinal support

Base 4fb9824. PR #10 passed 190 regressions and its independent review before
consolidation into develop. The Phase 2.8 archive is retained and linked
from the new study. Reuse its wide seed-42 world, its original transverse-only
capture and the frozen wheel/IMU reconstruction. The original common observed
support was 0.512 m against the 0.80 m gate.

## Results

| Approach to the observation station | Prefix common span | First scheduled ready common span | Total estimated travel | Added travel | Added time / pairs |
|---|---:|---:|---:|---:|---:|
| Exterior after full transverse | 0.514 m | 2.760 m | 3.065 m | 0.008 m | 8.565 s / 106 |
| Central after shortened transverse | 0.505 m | 3.102 m | 1.579 m | 0.007 m | 8.283 s / 104 |

Both first scheduled passes occurred during the turn-and-observe phase,
before the commanded along-row drive. Both matched all four independent
crop rows. The central turn-and-observe option used roughly half the travel
of the original full 3.05 m transverse run. It took more time and processed
more frames than that historical recording. In the archived transverse
control at matched central travel (1.571 m), support remained 0.512 m and
the estimator abstained. The exact exterior travel control and both
elapsed-time controls could not be matched within the original capture.

The on-axis translation checkpoints stayed geometry-ready and did not add
a fifth wall. Central support rose to 3.561 m at the +0.25 m checkpoint and
0.003 m further by the end. Exterior support stayed near 2.758 m. The
2 m checkpoints were unavailable in both runs. Physical simulated motion
was commanded to 2 m and final practical integrated travel in this segment
was 1.893/1.895 m. The earliest passing scheduled checkpoint is a retrospective
comparison, not validated live action. An exploratory half-second scan of the
turn found the first ready result after 3.5 s exterior and 3.0 s central
relative to the prefix cutoff, with readiness maintained thereafter. It
suggests that useful views arose during the turn. The experiment lacks a
stationary dwell-only control at identical times and cannot separate dwell,
frame count and angular change causally.

The independent boundary-conditioned route at the first scheduled checkpoint
placed all sampled lane axes within 0.20 m and had minimum centreline
clearance of 0.484 m exterior and 0.472 m central. It had no estimated turn
length outside the measured longitudinal headland polygons. Row direction
errors were −0.1° and −0.2°, and anchor phase errors at the field centre
were −0.057 m and −0.059 m. Clearance is a line-to-wall proxy, not a
swept-body guarantee. With inferred extents alone, the exterior route
contacted crop geometry, and the central candidate abstained on a turn
before row 3. The supporting views do not establish crop ends. Further
movement lowered some boundary-conditioned clearance values. At completion
they were 0.403 m exterior and 0.427 m central.

## Neon

Given an insufficient-common-support fit, version 1.0 of the adapter reports
common and contiguous support, both thresholds and deficits, contributing
wall intervals and limiting wall indexes. It suggests observing the same
family facing along rows. For ready geometry it emits
`REVIEW_MISSION_CONSTRAINTS`, irrespective of the presence of a candidate
route. All outputs have `shadow=true` and `mission_approved=false`.
The original wide fit produced `MORE_LONGITUDINAL_EVIDENCE` and a 0.288 m
common-span deficit. That value is not a recommended displacement.

## Method and limitations

Use simulation ROS-time markers plus the prescribed 1.0 s prefix dwell and
1.5 s facing dwell. Cutoffs select only already-admitted paired frames up
to the given header timestamp. The Phase 2.8 causal pose path and existing
geometry and planner gates were reused. Stage distances use the practical
pose stream and never the physics oracle. Truth is loaded only for scoring
and plotting after fitting. Peak and wall time are in the archived replay
logs. Clock ages, pair counts and every candidate/abstention remain available.
One initial exterior run failed ROS discovery before bag recording. The same
profile was retried and completed. Central and exterior both ended cleanly.

This is one development scene with two approaches. It supports requesting
a different viewpoint before requesting along-row travel for this diagnosis.
The comparison neither establishes a fixed minimum budget nor validates
autonomous stopping or physical navigation. Independent review checked
causality, truth isolation, unchanged gates, missing controls and advisory
semantics. No robot connection or application UI change was made.
