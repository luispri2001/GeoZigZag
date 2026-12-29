# Reproduction manifest · P4A-29

Branch `phase4a/uncertainty-characterization` starts at 52847511cb311b92ea07828287787e3f21084e45. Computational snapshot b4efad41262faa00715e8d99e49febb6210e2cc1. No operational files changed. Use a disposable export so generated tables never overwrite research records. This host used Ubuntu 22.04, Python 3.10.12, NumPy 1.24.2, SciPy 1.10.1, pandas 2.0.0, Matplotlib 3.7.1, Shapely 2.0.6, PyYAML 6.0.2 and ROS 2 Humble for offline CDR decoding and regression imports. No node, Gazebo process, networked robot or physical acquisition is required. The source branch and archives must be available locally for complete replay. No new dependencies were installed.

## Data and identity

* [Inventory](PHASE4A_DATASET_INVENTORY.csv) enumerates retained historical runs, auxiliary sources and study directories. [Definitions](experiments/phase4a/INVENTORY.md) distinguish missing provenance and shared data. Keep the mounted roots and absolute scene references under `/media/robotica/2TB/geozigzag_phase3{a,b,c,d}_runs` and `/media/robotica/2TB/geozigzag_phase3d_consolidation`. Phase 2 metadata and the static bag are under `/home/robotica/.local/share/geozigzag/phase2`. No raw images, location traces or bags are bundled.
* [Results](PHASE4A_EXPERIMENTAL_RESULTS.csv) gives one row per compatible survey and a SHA-256 of concatenated binary SHA-256 digests of decision.json then lexically sorted view NPZ files. Nominal row and seed labels come from scene metadata for evaluation. Mission table hashes identify mission, scene and truth. Sources and exact commits are retained where recorded. Do not equate a frozen configuration label with the version of every acquisition script.
* The 59 surveys comprise 25 in 3B including survey02, seven in 3C, 15 in historical 3D and 12 consolidation surveys. Runs without a fitted view history, ten one-view anchor checks and 17 frozen navigation replays are outside this cohort. Historical attempts without geographic anchors remain available for local evidence ablation. The absolute subset has 31 sessions. Phase 2 and 3A lack this paired history contract. Physical dispersion uses only the recorded static-labelled bag, not synthetic truth.
* All derived tables are under `experiments/phase4a/data`. prefixes uses one-based original history, recorded fits and recomputed gate. rows uses zero-based ascending lateral row order. bands stores counts and signed median displacement by view, row and 5 m bin. stem_errors compares nominal estimates with generated first and last stems. ablations uses zero-based removed indices, retained view count and original versus refit states. propagation reprojects refits at x = 0. pilot uses one-based selected indices and k additions. uncertainty tables carry source hashes, support, intervals, unit and observed bounds. mission_sensitivity contains 150 plans and imposed factor units. stationary contains only summary statistics.
* Timing values are measurements of host work under concurrency. No independent simulator repeat, camera calibration or physical accuracy test is implied. Bootstrap seed 41029, 400 draws. Other selections are deterministic, with recorded scene seeds. Eight malformed records were reported while reading pose CSVs. The reader drops malformed or nonfinite rows. All 584 scored view timestamps matched within 2.01 ms. See [protocol and deviations](experiments/phase4a/PROTOCOL.md).

## Commands

From the repository root, render all 24 figure files from committed derived data with the first block alone. The following blocks reproduce the archive-based experiment in the same disposable directory. Environment-specific timestamps and timings are excluded from numerical comparisons.

```bash
set -e
work=$(mktemp -d)
git archive b4efad41262faa00715e8d99e49febb6210e2cc1 | tar -x -C "$work"
cd "$work"
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2/geozigzag_gazebo:$PYTHONPATH"
export MPLCONFIGDIR="$work/mpl" SOURCE_DATE_EPOCH=1798502400
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218
python3 -m experiments.phase4a.figures
```

```bash
N=/media/robotica/2TB/geozigzag_phase3d_runs
R=/media/robotica/2TB/geozigzag_phase3d_consolidation
fresh=$(mktemp -d)
python3 -m experiments.phase4a.inventory --output "$fresh/inventory.csv"
cmp PHASE4A_DATASET_INVENTORY.csv "$fresh/inventory.csv"
python3 -m experiments.phase4a.replay --jobs 9
python3 -m experiments.phase4a.observations
python3 -m experiments.phase4a.pilot
python3 -m experiments.phase4a.static_bag
python3 -m experiments.phase4a.summary
python3 -m experiments.phase4a.uncertainty --root "$N" --root "$R/survey" --output "$fresh"
python3 -m experiments.phase4a.mission_sensitivity --root "$R" --output "$fresh/mission_sensitivity.csv"
cp "$fresh"/uncertainty_*.csv "$fresh/mission_sensitivity.csv" experiments/phase4a/data/
python3 -m experiments.phase4a.figures
python3 -m pytest -q experiments/phase4a experiments/phase3d tests/test_longitudinal_gate.py tests/test_phase3d_flank.py
```

The archive is external and may grow. A changed inventory should trigger a provenance review before comparison. Exclude only elapsed_s, runtime_ms, fit_ms and fit_median_ms for numeric replay checks. The figures use the derived values and ignore wall timings. The checksum list in `experiments/phase4a/SHA256SUMS` covers the released data and figures, including recorded times. Verify it from the report checkout with `sha256sum -c experiments/phase4a/SHA256SUMS` before regeneration.
