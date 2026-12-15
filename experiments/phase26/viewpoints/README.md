# GZZ-P26-VIEWPOINTS-20261215

Run from the repository root with the simulation overlay described in
[Phase 2.6](../README.md). Capture in the local simulation shell only. Use a new
artifact directory. Optional scene and profile arguments allow a bounded retry.

```bash
python3 -m experiments.phase26.viewpoints.capture /tmp/new-viewpoints
```

For offline replay use ROS Humble and:

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
python3 -m experiments.phase26.viewpoints.diagnose /path/to/PR8/artifacts
python3 -m experiments.phase26.viewpoints.analyze fit /tmp/new-analysis /tmp/new-viewpoints/{nominal,holdout}_{longitudinal,transverse,elbow,complement}
python3 -m experiments.phase26.viewpoints.analyze score /tmp/new-analysis /tmp/new-viewpoints/{nominal,holdout}_{longitudinal,transverse,elbow,complement}
```

Use `python3 -m experiments.phase26.viewpoints.heading CASE_DIR...` for the
post-hoc odometry versus IMU heading cross-check.

For archived datasets concatenate each named ZIP's .p00, .p01, etc. in order
and unzip into the corresponding case directory. Verify checksums first.
Case coverage is a sampled lane-axis proxy. Clearance is path centreline to
finite wall polygon. The encoder sets distance budgets only. Causal TF remains
the pose input. Truth and the independent projections are restricted to
score/diagnose. Keep any run without a valid geometry as an abstention.
Case labels containing holdout refer to the pre-existing world name. Both
worlds were previously seen and are development evidence.

The two camera-intensive analyses overlapped with simulator activity. Report
replay/fit costs as measurements of these runs, without ranking wall times by
strategy. Source timestamps are simulation time. Shutdown sends SIGINT to each
process separately with Gazebo's display still running. See capture.json and
launch.log for process outcomes and recorder metadata for actual topic rates.

The next station suggestions are experimental and depend on evidence available
at the chosen cutoff. Neither advisory output nor the replay invokes the
controller or changes the existing planner gates.
