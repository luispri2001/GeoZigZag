# Level-1 mission geometry

The evaluator consumes a supplied piecewise-linear mission, in the same fixed
field (u, q) basis as the row belief. It does not generate or change a mission.
Each segment has a kind (aisle, headland_start, headland_end) and an adjacent
row-pair index for aisle segments. The caller must classify every segment and
supply independently assessed unknown exposure and a permitted centerline
rectangle already inset for the effective footprint. Missing evidence fails
closed. No ground truth is consumed.

The row intercepts are at u_ref_m. The joint covariance order is heading in
radians followed by row intercepts in metres. Signed perpendicular wall
distances and narrow-aisle widths use a first-order expansion around the mean
heading and intercepts, including heading–position cross covariance. The
analytical calculation sums marginal Gaussian probabilities at the relevant
convex-hull vertices of each actual aisle polyline. It adds narrow-aisle,
headland, coverage, boundary, unknown and omission bounds and clips at one.
This is a union bound under the stated linearized model and endpoint coupling,
not an empirically calibrated bound on physical failures.

Headland segments are tested conservatively against every row's start or end
using their extreme longitudinal coordinate and the effective radius. The
test can reject a safe maneuver whose lateral location is far from the row.
Coverage is the fraction of each bounding row's longitudinal interval covered
by the corresponding aisle segments. Its analytical marginal is integrated
over endpoint ranks. Missing or open endpoints fail the coverage test.
Open far and near tails represent unbounded uncertainty, not a fabricated
finite extension.

The Monte Carlo calculation draws shared heading and correlated row offsets
jointly. Endpoints use a Gaussian copula with configurable, provisional
between-row correlation (default 0.70). Near and far endpoints on one row use
opposite ranks so long rows extend in both directions. Endpoint ranks are
assumed independent of transverse errors. Unknown and outer omission events
are sampled independently; the analytical union bound does not require
between-hazard independence. These are modeling assumptions requiring
prospective validation. The defaults for margins and thresholds are
experimental proxies, not certified Jabalí dimensions or safety limits.

The reported Wilson interval measures binomial Monte Carlo sampling error
conditional on this model, not model uncertainty or real-world calibration.
The standard error can be zero at 0 or 1 hits, so use the Wilson interval near
the extremes. CVaR is the mean of the largest 5% of sampled maximum clearance
or end shortfalls in metres; it excludes categorical hazards and becomes
infinite when a sampled endpoint tail is unbounded. It is not a safety score.
The projected disk proxy and fixed tracking/georeferencing margins do not
model localization, slip, dynamic obstacles, steering, foliage deformation or
physical contact. A rectangle cannot represent an irregular parcel boundary.
The caller must validate footprint, evidence and calibration before interpreting
any probability. No hardware authorization follows from this report.

## Reproduction

From the repository root

```bash
PYTHONPATH=. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 \
  python3 -m pytest -q experiments/phase4b1/test_risk.py
PYTHONPATH=. OPENBLAS_NUM_THREADS=1 \
  python3 experiments/phase4b1/test_risk.py --convergence
```

The convergence study isolates a known Bernoulli omission probability in an
otherwise valid synthetic mission. It uses 24 fixed seeds per setting and is
illustrative, not a calibration experiment. At true p=0.02 and 800 draws the
RMSE was 0.00454 and mean Wilson interval width 0.01994. At p=0.05 the
corresponding values were 0.00711 and 0.03073. At 12,800 draws these became
0.00107/0.00488 and 0.00216/0.00750 respectively. Near a decision threshold,
sampling alone can change the decision. Use an upper uncertainty bound or
abstain when it straddles the threshold, and retain separate calibration gates.
