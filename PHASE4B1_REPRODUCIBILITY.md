# Reproduction guide

Inference and replay revision eeaa3d2, unchanged original fit profiled at
eabc64a. Base 9e40f57 descends from 5284751. The accompanying evidence commit
adds visualization, calibration design, tests and tables. Run from the
published branch root. Original archive access is required for regeneration.
The tables and synthetic tests can be inspected without the archive.

Python 3.10.12, NumPy 1.24.2, Shapely 2.0.6, pandas 2.0.0, Matplotlib 3.7.1,
the existing Phase 4A environment and ROS Humble Python dependencies for the
legacy test suite. No simulator, ROS launch, hardware connection or mission
dispatch is involved. No package installation is performed by these commands.

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=.:ros2/geozigzag_gazebo:$PYTHONPATH
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218
export MPLCONFIGDIR="$(mktemp -d)" ROS_LOG_DIR="$(mktemp -d)"
python3 -m pytest -q tests ros2/geozigzag_gazebo/test experiments/phase3d experiments/phase4a
python3 -m pytest -q experiments/phase4b1
python3 experiments/phase4b1/reproduce_neon.py
python3 -m experiments.phase4b1.index
python3 -m experiments.phase4b1.profile_fit
python3 -m experiments.phase4b1.replay
python3 experiments/phase4b1/test_risk.py --convergence > experiments/phase4b1/convergence.csv
python3 -m experiments.phase4b1.figures
```

The original 681-test suite had 670 passes and 11 localhost failures in a
socket-restricted environment. The four HTTP files were repeated with loopback
permitted, all 39 passed including every affected node. Overlapping tests
count once. No simulator launches are present in the four legacy Gazebo-package
test modules. The description wrapper subprocess only prints environment values.

```bash
python3 -m pytest -q tests/test_phase2_local_planner_web.py tests/test_phase3c_api.py tests/integration/test_coverage_api.py tests/test_web_server.py
sha256sum -c experiments/phase4b1/SHA256SUMS
```

Check the published snapshot before regeneration. Runtime and RSS columns,
fit timings and platform-specific rendering can change. Run the generators
in a separate checkout if preserving measured files. Source data are read
from the Phase 4A sessions iterator under /media/robotica/2TB, limited to
anchored 3d_runs and 3d_consolidation records. The run column is the archive
key. Each decision history must match the numbered view files, stamps, poses
and frame tags. The source index records hashes without copying sensor files.
The external prototype runner accepts --source pointing to the original
methodology directory with prototypes and results. Its source is not vendored.

The root CSV contains one row per chronological prefix. final selects the
last view, det_confirmed comes from 4A re-assessment, baseline is the optional
original history status. conditional excludes unknown, boundary and omission
inputs. joint includes them. det_ planning columns describe independent
deterministic probes. rows.csv uses zero-based rows, +1 far and −1 near.
Blank target metrics denote count mismatch or undefined estimates. Infinite
quantiles mean open tails. support_error measures the planning proxy separately.
Omission labels start at zero. fit.csv and convergence.csv record stage timing
and numerical precision respectively. No historical observations were altered.
