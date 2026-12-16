# Phase 2.8 | Practical localization for rapid surveys

This is an isolated ROS Humble/Gazebo 11 research workflow. The practical
localizer reads only wheel forward velocity, IMU attitude/rate and static
sensor transforms. It initializes its local position and yaw from the first
accepted wheel sample. The camera fit uses the existing height, travel and
geometry gates. Timing uses simulation header timestamps and recorded receive
ordering. Unlike the native encoder TF chain, yaw is independent of the
differential wheel displacement. There is no travel-scale correction.

The planar EKF has state x, y, yaw, forward speed and yaw rate. It predicts
with the twist model, fuses measured forward speed and gyro z, then optionally
corrects with relative IMU heading. It exposes the latest discrete state on
an average 30 Hz schedule. Measurements integrate in causal wheel receipt
order, discard reversed wheel headers, use the most recent eligible IMU
sample within 60 ms and stop after an unbridgeable pose gap. This deterministic
comparison is analogous to the archived Wildboar local planar EKF. The
archived filter uses a 15-state model, wheel pose in differential mode, ZED
twist and IMU angular z. The simulated bags have no ZED odometry. This
experiment does not run the ROS filter executable or reproduce deployment
behavior. Covariances in config.yaml are declared engineering assumptions.

## Reproduce

From the repository root, source ROS Humble and use the survey Python environment.
Use the full Phase 2.7 result archive and recordings. Keep them immutable.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
P27=/path/to/phase27-raw-cases
F27=/path/to/phase27-results/final
A=/tmp/new-phase28
mkdir -p "$A/final"
for c in longitudinal transverse elbow complement; do
  /usr/bin/time -v python3 -m experiments.phase28.replay "$P27/$c" "$F27/$c/tf.jsonl" "$A/final/$c"
done
python3 -m experiments.phase28.evaluate "$P27" "$F27" "$A/final"
```

Phase 2.7 files select the identical TF-admitted image timestamps. They are
not read as candidate poses. Only the evaluator reads world/poses.csv and
ground_truth.json after all practical per-frame extractions exist. Use the
unmodified output of xacro from the compatible simulation description with
`python3 -m experiments.phase28.encoder_audit MODEL.urdf "$P27"/{longitudinal,transverse,elbow,complement}`.
The yaw gain is diagnostic and never feeds the estimator.

For exact held-out replay use the archived wide and asymmetric bags, sidecars
and YAML profiles. For new simulation only, build the Phase 2.7 plugin in
a separate directory using its README and follow its domain isolation
instructions. Select an unused domain 221 and its local Gazebo master.

```bash
python3 -m experiments.phase28.holdout_capture "$A" /path/to/libgzz_pose.so /path/to/phase27/install "$A/final/gate.json"
python3 -m experiments.phase28.holdout "$A" "$A/holdout-results"
```

The held-out comparison uses only the frozen wheel and relative IMU method.
Both the 2 m prefix (estimated distance) and complete traversal preserve the
initial oblique and stationary evidence. Order is independent of the truth.
Measured field bounds condition planning after the fit. End planes and
headland dimensions are separate experimental inputs. Confirmed headlands are
scored as longitudinal polygons, not treated as the planner's uniform inset.
No ROS topics are published during processing. No simulated-GNSS axis flip
has been added to any localization or georeferencing component.
