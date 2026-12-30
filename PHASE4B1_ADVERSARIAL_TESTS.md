# Adversarial verification and independent review

81 offline tests under experiments/phase4b1 passed. The five original
synthetic examples also matched archived JSON exactly, excluding host timings.
The isolated runner redirects only the output directory in a temporary copy.
Replaying the external selector demonstrator does not add a selector to B+.

| Case | Reproduced prototype observation |
|---|---|
| CE1 | Wide versus tight aisle choices give 3.1 versus 10.1 percentage points of modeled reduction. This constructed example cannot establish superiority. |
| CE2 | Early-turn risk 0.9317 at 1.6 m, 0.8362 at 3.2 m, 0.1039 and partial at 4.8 m, 0.017 and confirmed at 5.6 m. |
| CE3 | Across 200 unilateral synthetic worlds naive coverage is 25%, hierarchical 99.5%. Bilateral hierarchical coverage is 95%. |
| CE4 | Twenty correlated frames yield naive risk near zero versus damped 0.1251 with 1.38 effective views. |
| CE5 | Continuation yields score 4.5. The separate censored case retains 0.3835 open mass and infinite upper quantile. |

## Coverage of the request and the external ADV bank

| User cases | Related independent cases | Checks |
|---|---|---|
| 1–6, 17 | ADV05–08, 11, 12, 16 | Beyond grid, censored and empty observations, clipped and discontinuous soil, uneven rows, late continuation, misleading weeds, reverse direction, origin and rotation in test_longitudinal and test_audit_long |
| 7–11 | ADV01–03, 09, 10, 14 | Duplicate and micro-jitter saturation, unilateral and bilateral bias, heading and shared error propagation, irregular spacing, confounding, weighted residuals, covariance inflation and fallback in test_transverse and test_audit_transverse |
| 12–14 | ADV04, 05, 09, 10, 12–14 | Geographic corruption, four golden GPS export hashes, actual path, boundary, coverage, correlated and open tails, narrow 0.68 m planner success with unit failure under the larger margin in test_parity, test_integration, test_risk and test_audit_risk |
| 15–17 | ADV15, 01, 13 | Time/distance reserve, failed shield, verified return, missing calibration, geometric veto despite convergence, frozen group integrity, reproducible seeds and threshold precision in test_integration and test_calibration |

## Independent audit disposition

The second external review targeted a changing precommit snapshot. Reruns on
the integrated code used a temporary copy of its repro script with output
redirected. The repository tests independently exercise the mechanisms.

* A1, A2, A4 and B3 led to scaled covariance reaching risk, zero stationary
  weight, no positive novelty floor, weighted degrees of freedom, a gross
  residual check and the identifiable-subspace rank test. Twenty 11 cm steps
  count as about 1.27 views. Spatial tempering is still approximate.
* A3, B1 and B2 reproduced a grid-origin drift and two competing gap failures.
  Holding the physical prior fixed gives early-turn risk 0.2659 at both ±35
  and ±100 m. Four views of a clear 7 m field with 7.6 m soil up to the clip
  now confirm at effective support 3.40. A 1.6 m clipped gap remains unresolved,
  with risk rising from 0.00355 to 0.9778 after suppressing misleading negative
  likelihood. A maximum tolerable planting gap still needs independent study.
* A5–A7 led to axial incidence, separate sensor bounds and per-view crop
  filtering. A8/B6 now distinguishes a prospectively calibrated exterior
  with independently closed edges, adequate bilateral support, low confounding
  and low aisle risk. The synthetic 1.60 m case clears the research gate.
  This cannot be applied to uncalibrated historical observations.
* B4 remains a deliberate conservative limitation. A false early strip can
  latch a contradiction even after three later views. Retain the veto until
  externally verified evidence is replayed. A synthetic rebuild recovers the
  correct endpoint. Support at a finite mode is descriptive when open mass
  exceeds half. Width and tail still veto commitment.
* B5 still flags unspecified bounds and computes the fixed-800 false-refusal
  rate (40.75% at 1% true risk). An absent boundary is unknown unless the
  caller explicitly verifies open headland. Added a separate adaptive screen,
  without weakening the veto or claiming that iid Wilson bounds apply to
  dependent quasi-random draws.
* B7's script infers a drop from the raw side sign alone. The new head-on
  test actually runs Belief.refresh, verifies reduced posterior variance and
  confirms zero lateral side counts. The continuous weight is separate from
  the raw side. Ground filtering includes a range-dependent angular allowance.

These are qualitative invariants and falsification exercises. No empirical
acceptance fraction for an independent prospective campaign is implied.
