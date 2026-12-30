# Paired offline comparison

All methods see the same acquired histories. L0 reuses the actual prefix fit
and reruns the original assessment. L1 and L2 retain the same first reliable
reference basis as 4B.1, rebuilding cached evidence on a change of count or
first reliable association. They retain sparse extrema in the 0.05–0.36 m
crop band separately from the adapter's unchanged plane, yaw and visibility
checks. Signed coordinates reverse the near direction. Ground must be seen
with crop on the same row and acquisition. This conservative matching loses
potentially useful floor-only views and requires further study.

**L1** represents terminal support, a conditional one-sided interval, and
the reason a gap is unresolved. A finite endpoint requires independent
terminal and ground support, a sufficiently continuous strip, bounded width
and no unresolved contradiction. The 0.15 m allowance is a model assumption
about visible crop surface vs stem. A clipped 1.6 m gap does not close an
interval. The range and width gates were not reduced.

**L2** uses L1's evidence gates plus the original signed survival prior and
open tail. It truncates the grid once below the candidate minus the crop
allowance. Each qualified soil witness contributes one novelty-weighted decay
factor. It does not multiply another crop likelihood or assimilate L0. It
vetoes wide intervals and open tails. This diagnostic model is conditional
on the extremal crop being genuine. Unobserved continuation is not evidence
of free space. A disputed isolated return invalidates the interval. One early
conflicting strip may be superseded only by later diverse crop and continuous
soil support. Multiple independent conflicts retain a veto. The original
historical implementation and its latched behavior remain available.

## Outcome denominators

The 24 histories contain 481 chronological prefixes, 3,582 directed endpoint
records and 3,046 matched labels. For 536 records the row count does not match.
No ground truth position was assigned by guessing a correspondence. All final
counts match, giving 87 starts and 87 far ends. No prefix yields an identifiable
L1 or L2 endpoint. All 24 sessions therefore abstain at the longitudinal stage.
There is no rate conditional on positive decisions, no finite-width L1/L2
interval and no conditional endpoint MAE to report. L0 exposes point spans,
not per-row identification probabilities or intervals.

| Final metric | Start, N=87 | Far, N=87 |
|---|---:|---:|
| L0 median absolute point error | 0.224 m | 0.189 m |
| Original B+ support proxy median absolute error | 0.104 m | 2.438 m |
| L1/L2 support proxy median absolute error | 0.214 m | 0.178 m |
| Recovered proxy within 0.25 m | 44/87 | 55/87 |
| L1/L2 finite identified estimates | 0/87 | 0/87 |
| L1 exploratory interval inclusion | 30/87 | 75/87 |
| L2 central 95% model interval inclusion | 9/87 | 18/87 |
| L2 median open mass | 0.480 | 0.603 |

L1 and L2 intervals concern a hypothesized stem limit inferred from crop
surface. Their poor inclusion, including with infinite widths, exposes
misspecification of the finite bound. A surface can extend past a stem.
This is a blocking result. L1 is preferred only for evidence representation
and readable vetoes. Neither interval is ready as a stem confidence bound.
The unchanged L0 point estimator remains the operational reference. The
original near proxy was more accurate than the recovered one. No post-hoc
switch between estimators was made.

At the final step 77 starts lack matched strips and 10 lack diversity.
All 87 far ends lack matched strips. All 24 abstentions are justified under
the declared per-row criterion. No session would clear that criterion through
restoring the discarded far returns alone. The 17 disagreements with L0 are
not 17 proven false refusals. No independent counterfactual safe-action
labels establish how many would be solvable by a different acquisition.
The old 32.52 m start error is removed from decision outputs by explicit
censoring, not converted into a successful point estimate.

## Paired diagnostic planning, no dispatch

The existing GPS generator receives all candidate lanes, southwest start,
0.50 m sampling, 0.30 m clearance, 1.15 m headland and 0.85 m exit margin.
The Phase 4A evaluator scores centerlines against simulated stems using a
0.30 m disk and nominal aisle coverage. L1/L2 export no mission. Their offline
probes use support proxies whenever estimates are absent, transformed back to
the same prefix axes as L0. The earlier 4B.1 probe also changed transverse
geometry, so its difference cannot be attributed exclusively to endpoints.

| Dry run | Plans intersecting stems | Stem intersections | Mean coverage |
|---|---:|---:|---:|
| L0 | 5/24 | 11 | 98.01% |
| Original B+ | 17/24 | 41 | 84.56% |
| L1 and L2, identical paths | 5/24 each | 10 each | 95.37% each |

The five intersecting cases are two D11 and three D12 unconfirmed histories.
All 17 L0-confirmed sessions had complete recovered-probe coverage and no
intersections. Under the retrospective exit-margin diagnostic, zero of 17
shared L0 confirmations turned more than 0.85 m early on any row. This is
not a measured operational false-certification rate. L1/L2 made zero positive
claims. Their conditional false-confirmation rates are undefined.

## Fragility and CPU

The 750 paired omissions comprise 481 singles, 167 disjoint three-view and
102 five-view blocks including partial tails. Each family changed a reason
in 10 trials. The worst support shift was 2.902 m. No positive L1/L2 outcome
existed to lose. Conditioning on the full association basis understates
potential refit instability. The paired 4A L0 refits lose shared confirmation
in 16/388, 22/134 and 23/82 omissions from initially positive sessions.
The frozen-fit losses are 15, 21 and 23 respectively.

Intel i7-13700KF, four processes, one OpenBLAS/OMP thread per process.
Over 481 prefixes, median/P95 wall milliseconds were 2.31/9.51 for L0
assessment, 3.39/10.62 for extraction, 2.11/6.33 for L1 and 2.32/6.95 for
L2 including the interval logic. These separate timing passes exclude NPZ
decode, the shared original feature fit and diagnostic planning. No embedded
performance extrapolation is made.
