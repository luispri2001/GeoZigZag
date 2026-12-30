# OB-R1 · archived simulation and synthetic checks only

Base 0f67410. Recheck the independent review against immutable source.
Hypothesis: per-view density loss, terminal quantile compression and an
unanchored physical prior explain endpoint failure even when L0 has support.
Pair 24 sessions, all chronological prefixes and Phase 4A deletion keys.
Track individual endpoints, evidence survival, intervals, open mass, cost
and projected mission geometry before consulting labels. Hold shared GPS
options and shields fixed. Report abstentions and missing estimates in full.
Neither proxy accuracy nor a common confirmation qualifies as row evidence.
Stop before new worlds on any unresolved false confirmation, nonidentifiable
far ground model or unstable deployment gate. No dispatch. Confounders include
fixed associations, repeated seeds, pixel density, slope and occlusion.

## Reproduction, 2026-12-30

Source analysis c15b796, base 0f67410. Use the complete branch checkout,
the same mounted archive and the original external review folders. Python
3.10, NumPy, pandas, Shapely and Matplotlib from the Phase 4B.1 environment.
Use the archive keys and fingerprints in experiments/phase4b1/sources.csv.
The original frozen tables remain unchanged. The audit wrapper expects
the archived validation folder under the user's local scratch workspace.
It redirects outputs in a temporary directory. Generated CSVs are compact
derived data. Raw clouds remain outside Git. Run generators in a fresh
checkout to preserve timing measurements in the published snapshot.

~~~bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218
export ROS_LOG_DIR="$(mktemp -d)" MPLCONFIGDIR="$(mktemp -d)"
export PYTHONPATH=.:ros2/geozigzag_gazebo:$PYTHONPATH
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
sha256sum -c experiments/phase4b1b/SHA256SUMS
python3 -m experiments.phase4b1b.audit
python3 experiments/phase4b1/reproduce_neon.py
python3 -m experiments.phase4b1b.replay
python3 -m experiments.phase4b1b.forensics
python3 -m experiments.phase4b1b.mechanisms
python3 -m experiments.phase4b1b.shared
python3 -m experiments.phase4b1b.figures
python3 -m pytest -q tests ros2/geozigzag_gazebo/test experiments/phase3d experiments/phase4a experiments/phase4b1
python3 -m pytest -q experiments/phase4b1b
~~~

Baseline regression recorded 751 passes and 11 loopback-related failures in
the restricted environment. All 39 tests in the four affected files passed
with local sockets enabled, including the 11 affected cases. Count once for
762 legacy cases. The new suite adds 12 tests. No simulation launch.

~~~bash
python3 -m pytest -q tests/test_phase2_local_planner_web.py tests/test_phase3c_api.py tests/integration/test_coverage_api.py tests/test_web_server.py
~~~

Two complete replays reproduced endpoints, funnel, prior, row and omission
tables byte-for-byte, and the same prefix values excluding wall-clock columns.
Rows are zero-based, views one-based and omission labels zero-based.
Directions are +1 far and −1 start. Infinite quantiles are open. Blank point
estimates mean abstention. Blank truth fields indicate an association mismatch.
The shared table was generated separately after the repeated replay. The
root results CSV includes diagnostic geometry, not executed trajectories.
The initial pre-implementation tests failed for missing interfaces. The
far-weed regression then exposed a disputed bound at 10.65 m for a 7 m row.
The corrected implementation makes both limits unknown on unresolved conflict.
