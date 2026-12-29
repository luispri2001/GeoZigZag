# Phase 4A uncertainty characterization

## Scope and method

This is offline analysis of simulated Phase 3D records. We used original runs in
`/media/robotica/2TB/geozigzag_phase3d_runs/e2e` and independently acquired
surveys in `/media/robotica/2TB/geozigzag_phase3d_consolidation/survey/e2e`.
Frozen navigation replays are excluded. There are 24 compatible runs, 12
scene groups and 11 seed groups. D12 shares the D11 scene. D10 and D10b share
seed 2110. Multiple attempts and rows within a scene are correlated. None of
these records constitutes a pristine independent validation set.

For each run, the final deterministic fit defines row association and heading.
Near-stem points at 0.05–0.36 m height are assigned within 0.18 m of the fitted
row. Each view contributes one median normal coordinate per supported row,
regardless of point count. Selected crop-facing views follow the reconstructed
Phase 3D selection rule. These are conditional diagnostics. Associations and
heading were estimated using the full sequence, including for prefix analyses.
The true normal coordinate is evaluated at field-axis x = 0, transformed into
the fitted survey frame. Runs with mismatched row counts are excluded from this
coordinate comparison. Selection and fitting errors are therefore underrepresented.

The operational heuristic is the saved row uncertainty multiplied by 1.96.
The view MAD interval uses 1.96 × 1.4826 × median absolute deviation of the
view medians. The bootstrap resamples whole views 400 times and uses 1.96 times
the standard deviation of the side-balanced median. The block variant resamples
nonoverlapping groups of three chronological view indices. Each interval is
centered on the saved fit. The regression proxy uses the HC1 sandwich intercept
standard error in a view-level linear model of normal coordinate on viewing side.
It is undefined for rank-deficient or insufficient data. These are heuristic
symmetric intervals with nominal multiplier 1.96 and no coverage guarantee.
The angular diagnostic bootstraps per-view within-row slope angles and centers
the interval at the fitted angle. Its row = −1 entries use radians throughout
the numeric columns despite the shared CSV column names ending in `_m`. Check
`unit` before using any metric.

The empirical intervals use the maximum absolute row error per training group,
excluding the test group. The 90% finite-sample quantile rank is
ceil((n+1) × 0.9), with unavailable ranks omitted. Both scene and seed splits are
shown. The training groups and test records share prior development history.
These intervals are retrospective descriptive checks. Exchangeability and
prospective coverage have not been established.

## Results

| Method | Covered / scored | Median full width | Median runtime |
|---|---:|---:|---:|
| Operational heuristic | 67/87 | 39.2 mm | shared feature extraction |
| View MAD | 70/87 | 46.9 mm | shared feature extraction |
| View bootstrap | 55/87 | 26.9 mm | 7.0 ms per row |
| Three-view block bootstrap | 55/87 | 26.3 mm | 8.4 ms per row |
| Regression covariance proxy | 21/73 | 12.5 mm | shared feature extraction |
| Held-out scene maximum q90 | 83/87 | 111.2 mm | shared feature extraction |
| Held-out seed maximum q90 | 82/87 | 111.2 mm | shared feature extraction |
| Angle view bootstrap | 14/24 | 0.00619 rad | shared feature extraction |

The regression proxy has 14 unavailable rows. The 87 row observations are
correlated and cannot be treated as 87 independent trials. Row-weighted mean
absolute error is 13.4 mm and signed bias is −5.05 mm for the common 87 rows.
Scene-weighted coverage for the heuristic, bootstrap and held-out scene
intervals is approximately 81%, 67% and 94%. No interval demonstrates reliable
prospective calibration. Held-out maxima are much wider and their estimates
remain unstable with 10 or 11 training groups. The held-out seed comparison
also reduces shared-seed leakage without making the worlds independent.

The prefix analysis uses the same final fit for association and selection.
Mean absolute coordinate error across the 87 supported rows decreases from
18.9 mm at 25% of selected views to 13.5 mm at 100%. This is a conditional
retrospective curve and cannot establish online convergence. Per-view crop
extent is recorded as censored evidence. The endpoints of observed returns
cannot establish a physical endpoint in the presence of occlusions or missing
returns. No probabilistic endpoint interval is calibrated here.

## Limitations and use

Shared feature extraction timings include row and angle extraction after loading
the views. They exclude disk I/O. Bootstrap timings cover each row's resampling.
Times are host-dependent, and repeated shared times in the CSV must not be summed.
All estimators condition on fixed final geometry. They omit heading and row-count
selection error, common GNSS and IMU biases, correlated depth errors and physical
sensor calibration. A small covariance can coexist with substantial error.
The view bootstrap and short blocks cannot represent independent field variation
or long-range correlation. The observed interval coverage is descriptive.

The minimal next step is a conditional lateral model with explicit side effects
and a separately represented censored endpoint state. Calibrate on independently
generated fields and test on previously unused fields and sensor perturbations
with predeclared coverage targets. Acquire pose covariance and independent
reference measurements before assessing physical uncertainty.

## Reproduction

From the Phase 4A checkout with NumPy and SciPy installed, use a fresh output
directory. The script refuses to overwrite output files. The seed is 41029 and
BLAS threads should be limited. Timing columns vary by host.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
out=$(mktemp -d)
python3 -m experiments.phase4a.uncertainty \
  --root /media/robotica/2TB/geozigzag_phase3d_runs \
  --root /media/robotica/2TB/geozigzag_phase3d_consolidation/survey \
  --output "$out"
python3 -m pytest -q experiments/phase4a/test_uncertainty.py
```

The three tables are
`experiments/phase4a/data/uncertainty_intervals.csv`,
`experiments/phase4a/data/uncertainty_view_counts.csv` and
`experiments/phase4a/data/uncertainty_bounds.csv`. The latter records observed
crop extents, which are approximate one-sided evidence subject to outliers.
The source decision checksum is carried in every record. Historical fit code
identifiers are retained exactly as stored in result.json. The script never
starts ROS or modifies the operational estimator.

## Recorded localization and imposed sensitivity

For 584 timestamped observations in 31 georeferenced simulation sessions the nearest recorded world pose was within 2.01 ms. The WGS84 base estimate differed from simulated base truth by median 0.986 mm and maximum 34.35 mm in horizontal distance. Median absolute yaw error was 0.000477°, maximum 0.0326°. Median within-session lag-one correlations of signed east and north error were −0.025 and −0.039. East correlations ranged from −0.408 to +0.550. Short, unevenly spaced surveys give weak evidence about independence. These are base-pose discrepancies including timing and frame conversion, without separation of the GNSS receiver and fusion errors.

The stationary-labelled Wildboar 2 bag in [the physical summary](experiments/phase4a/data/stationary.csv) was read locally, without a ROS graph. There were 122 finite valid fixes over 17.18 s. Radial p95 around the sample median was 11.84 mm. Median reported maximum horizontal-axis sigma was 14 mm. East sample SD was 4.12 mm with lag-one correlation 0.240. The IMU orientation yaw SD was 0.402° across 2,614 messages with lag-one correlation 0.999996. The separate navheading quaternion yaw SD was 0.000022° over 122 messages. Filtering, drift, quantization and frame semantics may differ. There is no independent physical heading or position reference. Dispersion about a sample center cannot measure absolute accuracy, estimate RTK failure rates or validate calibration.

[Propagation table](experiments/phase4a/data/propagation.csv) applies synthetic drift and optical scale changes before refitting. Each entry below gives the median of session row MAE at field x = 0 and the unweighted mean of 31 session fractions covered by the original heuristic half-width recentered at the changed fit. All retained the correct row count in this anchored subset. Widths are deliberately frozen to test omitted uncertainty.

| Intervention | Median MAE mm | Mean conditional coverage |
|---|---:|---:|
| Unchanged |14.5|78.0%|
| Final y drift −50 / +50 mm |27.7 / 21.7|31.7 / 40.1%|
| Final yaw drift −1 / +1° |60.9 / 43.5|7.3 / 6.9%|
| Optical scale −2 / +2% |20.7 / 18.4|56.3 / 61.8%|

These are imposed scenarios. A gate retaining endpoint confirmation under yaw drift cannot validate aisle centering. Compare the [error scatter](experiments/phase4a/figures/05_error.png) with [empirical coverage](experiments/phase4a/figures/06_coverage.png). The grouped q90 procedure targets all rows in a group. Ten of eleven excluded seeds covered every measured row. The rank is the maximum of ten calibration scores. One change to the most extreme field can set the width for the other folds.
