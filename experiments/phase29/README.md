# Phase 2.9 | Complementary survey and Neon handoff

The comparative run uses the Phase 2.8 wide scene and the same wheel/IMU
localizer, segmentation, estimator and planner settings. The historical
transverse-only fit and samples remain immutable. A local Gazebo profile
adds an along-row view and pass after a transverse approach. See
[PROTOCOL.md](PROTOCOL.md) and [REPORT.md](REPORT.md).

## Neon interface v1.0

```bash
python3 -m experiments.phase29.guidance /absolute/path/to/imu_full.fit.json
# Supply the same reconstruction config used by the fit if it differs.
python3 -m experiments.phase29.guidance /absolute/path/to/fit.json --config /absolute/path/to/config.json
```

The output schema is [guidance.schema.json](guidance.schema.json).
The Python adapter is `experiments.phase29.guidance.guidance(fit, config)`.
The command takes a Phase 2.8 window-fit JSON or a geometry-result JSON
containing `status`, `diagnostics` and optional `geometry_model`. It
writes exactly one UTF-8 JSON object to stdout. Unreadable or invalid
inputs return exit code 2 with stderr. All outputs carry
`kind=geozigzag.survey_guidance`, `schema_version=1.0`, `shadow=true`
and `mission_approved=false`. Consume `status` as the decision key
and present `reason` and `observation` to an operator.

| Status | Meaning |
|---|---|
| `MORE_LONGITUDINAL_EVIDENCE` | Common support gate failed. Propose a view along the row family. |
| `REVIEW_MISSION_CONSTRAINTS` | The estimator returned ready geometry. Inspect the external constraints and planner independently. |
| `CHECK_SENSOR_INPUTS` | The fit records zero usable paired observations. |
| `REVIEW_GEOMETRIC_EVIDENCE` | A different gate needs inspection. |

For a support failure, `evidence` carries observed common and contiguous
span, their respective thresholds and deficits in metres, common intervals
and wall support. `limiting_walls.latest_start` and `earliest_end` refer
to wall indexes in that fit, with ties retained. They come from supported
intervals. Discontinuous intervals remain visible independently. Intervals
are in the estimator's row coordinate, with no global heading or global
wall identity implied. A span deficit is a geometry metric and never a
translation budget. Missing fields are null or absent. The interface contains
no speed, waypoint or actuation fields. Guidance can be consumed per
checkpoint from the archived `*.guidance.json` files.

## Reproduce

Use the compatible ROS Humble/Gazebo 11 description, the Phase 2.7 native
pose plugin and the Phase 2.7 isolation instructions. Build this revision's
Gazebo package into a clean install so the observation-runner log includes
ROS-time stage markers. Use only localhost domain 221 and its private master.
The raw bags, marker logs and world sidecars are archived with checksums.

```bash
A=/tmp/new-phase29-experiment
mkdir "$A"
python3 -m experiments.phase29.capture "$A" /path/to/libgzz_pose.so /path/to/sim/install
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
python3 -m experiments.phase29.analyze "$A" /path/to/phase28/wide /path/to/phase28/heldout-results/wide "$A/results"
```

For archived replay, place finalized exterior and central runs directly
under A, including drive.log. Use the complete Phase 2.8 wide results
directory (frames.jsonl and pose_stream.json). Prefix selection for both
views is retrospective using causal poses and simulation markers. Candidate
fits never use truth. Scores replay the same planner on independently provided
simulated boundaries after fitting. Headland polygons are checked separately
from the uniform planner inset. The archived figure uses encoder/IMU paths
registered with the known spawn. No stop decision is sent to any controller.
