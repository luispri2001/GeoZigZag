# Longitudinal endpoint model

The isolated NumPy model estimates one endpoint per row and direction. It does
not infer a common end, use truth, or dispatch a mission. `direction=+1` models
the increasing-u end and `direction=-1` the decreasing-u end. All supplied u
values and visibility bounds are physical projected survey coordinates. The
internal signed coordinate s = direction * u increases toward the endpoint.
The finite grid and one open tail are in s. For the near end, the open tail
therefore represents unbounded negative physical u. `quantile(q)` returns
physical u; `signed_quantile(q)` returns s. The grid must be expressed in the
same signed reference and translated with it when the survey origin changes.
The default [-35, 35] m grid is a computational workspace, not a sensor range.
Its tail cannot localize endpoints beyond its boundary. Configure a larger
workspace when appropriate. An endpoint outside the grid must remain unresolved.

## Evidence contract

`RowEvidence` supplies row and view IDs, survey pose, physical crop and ground
coordinates, physical visibility interval, direction, incidence and an
explicit ground-plane residual. Input ground must already be positively
plane-verified and associated with this row. Missing residual, excessive
residual or oblique incidence prevents ground evidence. Missing depth and
out-of-window points carry no likelihood. A continuous ground band is formed
only from sorted points separated by at most the configured gap. It must
exceed the configured span, lie past observed crop, and be within the finite
grid to penalize the open tail. A band entirely beyond the grid cannot locate
an endpoint inside the open tail. Sparse crop points are summarized by a 95th
percentile; capped penalties prevent pixels from being counted independently.

Each update tempers likelihood by one minus the largest spatial/yaw similarity
to a prior informative view. Duplicate IDs have no effect. This is a heuristic
dependence correction, not an estimated joint observation model. Support counts
are limited to crop and ground evidence close to the current endpoint. An
observed continuation past previously verified ground triggers a contradiction
score and posterior mixture with the prior to reduce lock-in. Contradictions
remain latched until the belief is rebuilt from corrected evidence. The decision
layer must also check mission risk, calibration, boundaries and other safety
conditions. Endpoint state alone never authorizes operation.

## Validation and limitations

Run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q
experiments/phase4b1/test_longitudinal.py` from the repository root.
Tests use synthetic evidence, including mirrored ends, separate rows, repeated
views, missing depth, disconnected ground, continuation, translated grids,
rotated poses and advancing views. They do not measure sensor detection rates.
A continuous ground strip can still be an internal planting gap. Ground
association, crop classification and visibility quality depend on the adapter.
Default gap, noise, likelihood and support parameters are provisional and
require independent world-level calibration and prospective assessment.
The likelihood is a capped heuristic approximation, and the shared pose and
cross-row dependence are not modeled jointly here. No posterior value is a
physical safety guarantee or an anytime-valid frequentist bound.

## Audit amendments

The initial distribution integrates exponential survival from a signed physical
origin with 0.25 mass remaining after 70 m. Increasing only the upper grid
limit preserves the law on shared interior cells. Translating the coordinate
requires translating both bounds. Missing depth has a neutral likelihood.
The support gate accepts a 2 m continuous strip up to the clip or a 1.40 m soil strip plus 0.85 m of remaining range.
The latter is range capacity only. It cannot certify unobserved ground.
Incidence is axial, so a reverse-facing measurement can support a near end.
Poses within 0.10 m and 0.04 rad of an informative observation add no weight.
The local crop quantile replaces a running maximum as the soil filter.
A single weed can still disturb a proposed envelope. No automatic deletion
of contradictory observations is permitted.
