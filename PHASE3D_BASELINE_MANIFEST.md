# Phase 3D deterministic baseline manifest

## Identity and evidence

Branch `phase3d/consolidation`. Protected runtime `e86270aef6d41bf2d18f5d90a9ebf91303f5dfb1`. Offline ledger introduced in `abb22d4d7af04e13a36ed75c57b08bc2044b58cc`. Use the report revision for offline tools. Original attempts retain their own full Git IDs in [the ledger](PHASE3D_EXPERIMENTAL_RESULTS.csv). Never treat older executions as guarded. No release to main or hardware.

| Location | Role |
|---|---|
| `/media/robotica/2TB/geozigzag_phase3c_runs` | Historical 3C records |
| `/media/robotica/2TB/geozigzag_phase3d_runs` (N) | Independent historical data, e2e sessions and installed sim_base |
| `/media/robotica/2TB/geozigzag_phase3d_consolidation` (R) | Consolidation, including failures |
| `R/{nav,survey,anchor}/e2e/<run_name>/result.json` | Exact code, scenario, seed, generated scene path, spawn, settings, process returns, stages and evaluator |
| `R/ledger_final/<run_name>.json` | Derived metrics including per-aisle tracking, evidence hashes and sampled gaps as applicable |
| `R/dnav_D01_final/{manifest.json,triplet.json,comparison.png}` | Strict E03 comparison |
| `R/rigid_frames.json`, `R/baseline/clearances.json` | Historical twelve-session checks |
| `R/survey/endpoint_support/<run_name>-final-endpoint.json` | Single-view and omission evidence, optional refit |
| `R/survey_metrics/D11_plan_a033402` | Offline mission export from adaptive11 |
| `R/{regression676.log,regressionFinal.log,regressionPinned.log,browser659b.log,browserarchived-e292.log}` | Regression logs. Earlier browser659.log retained separately |
| `R/ui` | Captured Studio evidence |

Paths in the ledger are absolute. Beneath each run inspect `studio_sessions/<session_id>/recon/{view_*.npz,decision.json,progress.json}`, `mission/mission.json`, `mission/waypoints.yaml` and `execution/execution_result.json` within that session. Inspect `world/{track.world,poses.csv,contacts.csv}`, `nav2.log`, `navigation/{capture.json,phase3c_nav2.yaml,phase3c_nav2.launch.py,waypoints.yaml,bag/metadata.yaml}` and `analysis/{dispatch.json,quality.json,gps_enu.csv,truth.csv,*.jsonl}` at run level. Availability depends on stage. The capture manifest records the rosbag command and file checksums. The ledger hashes the generated world and optional recovery tree. File hashes include embedded paths. Use normalized settings and GPS bytes for paired comparisons.

## Environment

Ubuntu 22.04.5, ROS 2 Humble, Gazebo Classic 11.10.2, Nav2 ThetaStar and regulated pure pursuit 1.1.20, robot_localization 3.5.4. Python 3.10.12, NumPy 1.24.2, SciPy 1.10.1 and Shapely 2.0.6. Assumes the archived overlay, mesh assets, plugins, Studio browser dependencies and host ROS packages. A checkout alone cannot recreate this installation. SHA-256 checks relative to N/sim_base follow.

```text
c572d0493cd317ab7736d0b7264a2fdb21230625b36f6a818b7720f704c48df1  libgzz_pose.so
081ddc5a0b5f9e35ecefb76c69597aa2dd492be2576a08b971985f2a455e323b  libcontacts.so
b5037fd60450392714b9363559db630d8fbf56c014f92c889c2577a460469692  install/geozigzag_gazebo/share/geozigzag_gazebo/config/nav2/phase3c_nav2.yaml
```

## Recover without simulation

From the report checkout use a fresh output directory. The ledger expects a complete immutable archive and cached bag extractions. A fresh cache is necessary whenever any inputs or analysis code change. The result hash alone cannot detect changes to individual streams. Retain the mounted paths in result.json. The cache and CSV use exclusive creation.

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2/geozigzag_gazebo:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218
R=/media/robotica/2TB/geozigzag_phase3d_consolidation
N=/media/robotica/2TB/geozigzag_phase3d_runs
OUT=$(mktemp -d "$R/replay.XXXXXXXX")
python3 -m experiments.phase3d.baseline_results "$R" "$OUT/cache" "$OUT/results.csv"
cmp PHASE3D_EXPERIMENTAL_RESULTS.csv "$OUT/results.csv"
python3 -m experiments.phase3d.triplet "$R/nav" D01 "$OUT/E03"
r="$R/survey/e2e/D11_long18_beyond_sensor_blind_adaptive11"
python3 -m experiments.phase3d.endpoint_support "$r"/studio_sessions/*/recon/decision.json --checkout "$PWD" --refit --output "$OUT/support.json"
python3 -m experiments.phase3d.survey_metrics "$r" --output "$OUT/survey.json"
python3 -m experiments.phase3d.diagnose "$R/nav/e2e/D09_rows8_reg_wide_M1c" "$OUT/diagnosis"
python3 -m pytest -q tests ros2/geozigzag_gazebo/test experiments/phase3d
```

For new recordings run diagnose once per dispatched run into its fresh `analysis` subdirectory after the recorder closes. Do not mix bag time with an earlier frozen survey clock. The triplet tool rejects incompatible routes or registration. The ledger preserves failed rows and suppresses successful tracking fields when status or registration fails. Missing cells are unavailable or inapplicable. Historical missing adaptive flags must be interpreted using decision budgets and the runtime revision. Frozen rows inherit their source survey evidence and add no independent observations.

## Simulation recipe

Use a clean detached runtime, the same shell setup and the archived overlay. Guard against other simulator processes and competing jobs. One Gazebo, localhost, domain 221, namespace /wildboar_sim. Monitor both filesystems and preserve 15 GiB. The runner refuses launch below 19 GiB on its output filesystem and cancels execution below 16 GiB. M1c occupied about 470 MiB and repeat11 about 68 MiB, without a guarantee for future runs. Never reuse an output name. Do not run these commands against hardware.

```bash
git rev-parse HEAD
git status --short
df -h . "$R"
campaign=$(mktemp -d "$R/revalidation.XXXXXXXX")
python3 -m experiments.phase3d.run_campaign D11_long18_beyond_sensor_blind \
  --runs-root "$campaign/survey" --suffix _auto11 --adaptive \
  --record-navigation --arm distance-both --spacing 1.8
python3 -m experiments.phase3d.run_campaign D11b_shifted_start \
  --runs-root "$campaign/survey" --suffix _shifted11 --survey recon --adaptive
python3 -m experiments.phase3d.run_campaign D12_long18_studio_edit \
  --runs-root "$campaign/survey" --suffix _guarded12 --record-navigation --arm distance-both
python3 -m experiments.phase3d.run_campaign D01_e03_margin_audit \
  --runs-root "$campaign/nav" --suffix _DNAV_D01_B --record-navigation \
  --frozen "$N/e2e/D01_e03_margin_audit_r2" --arm baseline --spacing 1.8
```

Check result.json after every attempt. A process exit code does not establish mission success. Never rerun an unguarded failure to reproduce contacts. For a protected comparison use the same runtime for every arm. Select scenario IDs from `experiments/phase3d/scenarios.py`, use the exact frozen_source path and arm, spacing, stride and survey columns of the CSV. Use --adaptive only for enabled runs, --record-navigation for full execution and --survey anchor for stationary checks. Omit --frozen for blind trials. D12 hard-codes an operator confirmation and 18 m edit. D11 has no edit. Historical and guarded results remain distinct.

| Parameter | Value |
|---|---|
| GPS path | 0.50 m samples, 1.15 m headland, 0.30 m clearance, 0.85 m exit margin, automatic corner, skid steer |
| Survey | Default stride 3, depth limit 15 m, 44 observations / 13 m / 300 s or adaptive 80 / 35 m / 700 s |
| A / B / C | 3.5 m and cost 2 / 1.8 m and cost 2 / 3.5 m and cost 0. C is diagnostic only |
| M1a / M1b / M1b_global | baseline / recovery / recovery-both. Wait 1 s replaces empty layer clears locally or on both maps |
| M1c / protected candidate | distance / distance-both. Standard 0.15 m DistanceController and corresponding empty-map recovery |
| Safety | Stateful goal checker 0.06 m and 0.12 rad, progress radius 0.15 m and 20 s, collision checks retained. No obstacle-layer claim |

Implementation paths are relative to the branch root. See `experiments/phase3d/{run_campaign,frozen,recovery,navigation,diagnose,paired_metrics,clearance_campaign,baseline_results}.py`, `experiments/phase3b/{active,active_fit,active_sensor,active_safety,flank}.py`, `geozigzag/{longitudinal,auto_recon,nav2_gps_executor}.py` and [recording contract](experiments/phase3d/REVALIDATION.md). Configuration changes apply only to generated simulation variants. Arming and cancellation remain operator responsibilities outside the isolated simulator.

## Archive integrity note

The preliminary `R/ledger` and `R/first.csv` include a shifted11 snapshot captured before final evaluation. They are retained as intermediate evidence only. Use `R/ledger_final` and `R/final.csv`. The independent check uses `R/independent_ledger` and `R/verified.csv`. A terminal-looking status can appear before teardown. The exporter now requires the final total_wall_s field and rejects changes to result.json. The `watchdog_completed` column preserves discrepancies with the executor's completed count. Action time is simulated, while trial and survey wall times are elapsed host time.

The final export at tool revision 4d79bf2 and independent recomputation both produced 39 data rows and SHA-256 `028e678e41243663e312ba08b0acf2d224a6527f968d252c130bb0b1b8f95afa`. The two builds used the same archived sensor streams and evaluator. This verifies replay consistency, without providing an independent validation of the measurement model.
