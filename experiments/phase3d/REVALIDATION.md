# D-NAV — prospective paired simulation protocol

Question. Does departure from a straight GPS leg appear in the global plan, controller reference, estimated motion or truth? Reject the global-plan-only explanation if the plan stays on the chord within map resolution while the estimated track leaves it by more than that resolution. Examine time-aligned signed errors, controller projection, latency, heading and localization before assigning cause. A local projection is not a measured trajectory.

Compare 3.5 and 1.8 m sampling separately on E03 and E10. Freeze world, seed, spawn, GPS YAML hash, Nav2 parameters, robot description, costmaps and all speed and safety limits within pairs. If independent reconnaissance changes the YAML, report unmatched runs and do not infer a spacing effect. Keep failed runs. No new controller or agricultural plan changes. Record CPU load, simulation clock stalls, slip, recovery behaviors and TF errors as possible confounders. Stop on contact, missing safety signals, recorder failure or loss of the 15 GiB reserve. No real acquisition or concurrent simulator. Initial diagnostics are offline only.

## Evidence and scope

Baseline daf1a48. The capture flag is off by default. The executor retains full precision of the submitted map positions and quaternions, source indices, per-pose construction times, action submission time, acceptance, observed waypoint transitions and terminal observation time. Dispatch is the local time just before calling BasicNavigator. Feedback is sampled and may skip indices. Check nav2.log for per-index success. Acceptance alone does not establish traversal.

The independent recorder starts before Nav2 under the existing simulator lock, domain 221 and localhost only. It snapshots the installed Nav2 launch and parameters, spawn config, original YAML and model-only hull with hashes. It uses standard rosbag2 SQLite CDR with simulation receive times. A separate simulation plugin already writes poses and contacts. No ground truth topic is subscribed to. Truth is joined only in the post-run tools. The agricultural planner, reconstruction, controller and costmap settings remain unchanged.

| Evidence | Source | Interpretation |
|---|---|---|
| Original mission | navigation/waypoints.yaml and session mission exports | Full WGS84 positions, phases, actions and yaw, before thinning |
| Submitted targets | session execution/execution_result.json and analysis/dispatch.json | Ordered map PoseStamped fields and source indices, including explicit yaw |
| Global reference | /plan | Every received planner revision in map |
| Controller | /received_global_plan, /lookahead_point, /lookahead_collision_arc | Regulated Pure Pursuit transformed reference, carrot and predicted arc. Rotation shim or recovery may interrupt these |
| Estimated motion | /global_odom, /wildboar_sim/odom, /tf, /tf_static | Fused map trajectory and separate wheel odometry in odom. Wheel positions must not be interpreted directly as map |
| Orientation and commands | /wildboar_sim/imu/data, /cmd_vel_nav, /wildboar_sim/cmd_vel | IMU yaw and angular rate, pre-smoother and downstream Twist. Behavior server shares the upstream topic. Twist has no absolute yaw or source stamp |
| Position checks | /wildboar_sim/gnss/fix, /clock | Antenna coordinates and status, ROS simulation time. Full covariance remains in bag |
| Environment | both costmaps, updates and published footprints | Full grid data remains in bag. JSONL includes occupied/unknown counts. Updates may be absent with always_send_full_costmap |
| Executed motion and gap | world/poses.csv, world/track.world, world/contacts.csv | Recorded base pose, independent finite-radius stem geometry and physics contacts. Never fed into control |

No topic called local_plan is assumed. The estimated trajectory is motion observed by localization. The actual simulated trajectory comes from the independently recorded base pose. A prediction or transformed plan must never be scored as actual motion.

## Offline checks completed

The installed Wildboar description (wildboar_common 71e6f2f) contains 46 collision elements. Projecting each into base_link, bounding continuous wheel rotation and taking the convex hull gives **0.425012 × 0.298002 m**. The non-simulation and simulation Xacro variants produced the same hull. The camera overlay changes height. The [model](jabali_collision.json) contains mesh and expanded-description digests. Check it against the deployed revision and payload before reuse. This is a conservative planar envelope of the specified collision geometry, without Nav2 padding, terrain attitude or a physical tape measurement. It cannot certify dimensions of any fleet unit. The Phase 3C claim of 0.26 m wheel half-width is not supported by this description.

| Recorded simulation | Disk r=0.30 m | 3C Nav2 polygon | URDF hull | Hull minimum time | Limiting stem |
|---|---:|---:|---:|---:|---|
| E03 | 6.7 mm | 7.3 mm | 145.0 mm | 104.903 s | plant_r001_p0024 |
| E10 | −22.6 mm | −12.3 mm | 124.3 mm | 170.104 s | plant_r002_p0001 |

[Archived replay](archived_clearance.json) uses the prior estimated window from the last observation plus one second, complete poses at gaps up to 5 ms, and the minimum signed distance from the oriented polygon boundary to each stem center minus its radius. Inside centers receive negative distance. Hull and rectangle minima are sampled, not continuously swept. The disk is swept. Do not equate any envelope overlap with a contact, or reduce safety margins to fit a favorable envelope. The archived E03 and E10 logs contain 8 and 7 lines matching “Extrapolation Error” respectively. Inspect timing alongside TF in new runs. These messages alone do not explain lateral deviations.

Run from the branch root. Requires Humble, survey/dev dependencies, Shapely 2 and trimesh 4.5.3 for STL regeneration. No graph required.

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2/geozigzag_gazebo:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1
python3 -m pytest -q experiments/phase3d tests/test_phase3c_api.py tests/test_phase3c_geo_recon.py tests/test_phase3d_audit.py
archive=/media/robotica/2TB/geozigzag_phase3c_runs
share="$HOME/easynav_sim_ws/install/share/wildboar_description"
source "$share/local_setup.bash"
scratch=$(mktemp -d)
xacro "$share/robots/wildboar.urdf.xacro" > "$scratch/robot.urdf"
python3 -m experiments.phase3d.footprint "$scratch/robot.urdf" "$share" --archive "$archive" > "$scratch/check.json"
python3 - "$scratch/check.json" <<'PY'
import json, sys
from pathlib import Path
base = Path("experiments/phase3d")
check = json.loads(Path(sys.argv[1]).read_text())
assert check.pop("archived") == json.loads((base/"archived_clearance.json").read_text())
assert check == json.loads((base/"jabali_collision.json").read_text())
PY
```

The 47 targeted tests passed on the audit host. Test fixtures cover actual Humble CDR serialization in a synthetic SQLite schema, missing streams, reversed timestamps, no extrapolation across stale commands or truth gaps, registration mismatch, offset/rotation of asymmetrical footprints and an isolated mock recorder. No live bag, controller or Gazebo behavior was validated here.

## Costmaps and available obstacle sources

Static source review only. The project simulation [mapping](../../ros2/geozigzag_gazebo/config/mappings/simulation.yaml) exposes /wildboar_sim/camera/points. The [Phase 3C parameters](../../ros2/geozigzag_gazebo/config/nav2/phase3c_nav2.yaml) use 5 cm rolling grids in map with 6 m local and 30 m global windows, inflation only, no obstacle markings and a 0.60 × 0.56 m footprint. RPP collision checks cannot detect an unmarked stalk. Keep this baseline for attribution.

In the local easynav_sim_ws/src checkout inspect the following sources before any transfer.

- wildboar_navigation 6e82de9, wildboar_navigation/params/costmaps.yaml. Both costmaps specify a 0.30 × 0.30 m footprint. It undercovers the model by about 62.5 mm at each longitudinal end before padding. Both use nav2_costmap_2d::VoxelLayer, named voxel_layer locally and obstacle_layer globally. The global list also enables StaticLayer. Verify an actual map source. Both mark and ray-clear ZED PointCloud2 from 0 to 5 m, with a 0.10 m minimum height and 3 m configured maximum. The voxel volume is only 16 × 0.05 m from z=0. A mark threshold of 3 merits a sparse-stem sensitivity test. Check ground elevation, missing depth, self-returns and clearing on slopes.
- The bringup.launch.py and navigation.launch.py substitutions use an absolute zed_pointcloud_topic defaulting to /wildboar2/zed/point_cloud/cloud_registered. Verify the actual namespace, topic, timing, QoS and TF at the cloud stamp. A YAML entry alone does not establish delivery.
- wildboar_sensors 1a593f3 describes ZED2i. wildboar_localization 5aca23c includes point_cloud_xyzrgb.launch.py producing that cloud and obstacles_detection.launch.py producing rgbd_ground and rgbd_obstacles. Check for duplicate native and derived cloud publishers. Only zed_pointcloud appears in observation_sources. The rgbd_ground clearing block is inactive and rgbd_obstacles is not selected. The Livox include is commented in wildboar_description/urdf/sensors/all_sensors.urdf.xacro. No operational LiDAR or physical sensor availability is inferred.
- In a **separate** future simulation arm, use stock VoxelLayer with the verified absolute simulation cloud, correct sensor transform, mounting height, marking and clearing. Verify known obstacle insertion/removal, missed narrow stems, persistent ghosts, loss of cloud and unknown space before changing the baseline. Keep raw clouds out of the default bag for storage. Use a short separately budgeted cloud capture for that arm. No hardware configuration has been changed.

## Coordinated revalidation only after exclusive simulator release

Do not start during another campaign. Use an isolated output root, no other simulator, a reviewed existing sim_base installation and a unique suffix for each attempt. Check installed Nav2 files against this branch, library versions, world seed and model hashes. Keep the existing domain/port locks and safety rules. Use the same software and speed limits for both spacings. The following is one future run, not an unattended batch.

```bash
archive=/media/robotica/2TB/geozigzag_phase3c_runs
runs=/media/robotica/2TB/geozigzag_phase3d_navigation
case_id=E03_irreg3_v6_t0
spacing=3.5
suffix="_nav_${spacing}_$(date -u +%Y%m%dT%H%M%SZ)"
df -h "$archive"
python3 -m experiments.phase3c.run_e2e_studio "$case_id" --runs-root "$runs" \
  --sim-base "$archive/sim_base" --suffix "$suffix" --min-spacing-m "$spacing" --record-navigation
run="$runs/e2e/$case_id$suffix"
ros2 bag info "$run/navigation/bag"
python3 -m experiments.phase3d.diagnose "$run" "$run/analysis"
```

Repeat separately for E10_unseen_5row_irreg and each spacing after reviewing the preceding evidence. A 600 × 600 global grid at 1 Hz plus 120 × 120 local grid at 2 Hz gives about 0.39 MB/s before overhead, about 175 MB for 450 simulated seconds. Budget 2 GiB initially per instrumented run including paths, TF, media and derived data, then measure with du and revise. The prior E10 directory was 144 MiB without this bag. The runner requires 19 GiB free before launch, 17 GiB before instrumented dispatch and requests cancellation below 16 GiB during polling. Monitor throughput separately to protect the 15 GiB reserve. No deletion. Late recorder failures or incomplete metadata invalidate analysis even if navigation reports completion.

The analyzer requires one finalized SQLite bag, a fresh output directory and matching immutable YAML. For a separately verified physical perimeter, add `--measured-footprint FILE` with JSON fields robot_id, measurement_id, units equal to m, frame equal to base_link and xy listing ordered perimeter vertices in forward/left metres. Keep the input and results private. Use separate output folders for each model.

Read quality.json before comparison.csv. Reject missing required topics, wrong types, reversed stamps, absent TF edges, large TF/odometry/clock gaps, invalid fixes, unassociated legs or incomplete action. A zero exit is a data-quality check only. Verify effective QoS, frame IDs, TF coverage at each anomaly, feedback, actual contacts and log errors independently. Check every bag for dropped messages and time reversals. Large gaps and incomplete turns need manual review. Save failures without treating them as zero deviations.

Map registration uses only a translation from matched WGS84 targets and /fromLL map positions. A maximum residual over 10 mm blocks comparisons. Do not fit a rotation to suppress a yaw defect. Each revision is assigned to a unique goal endpoint within 60 mm. Exclude the approach to goal zero and ambiguous endpoints. Positive cross-track means left of the directed GPS leg. plan_peak_m is the signed extremum over the entire revision, not the instantaneous error. global_track_distance_m is unsigned distance from the estimate to that path. The local distance uses the base origin for base_link paths. Commands and local references use the last receive time within 500 ms. Twist lacks a source stamp. Nearest truth must be within 10 ms of the estimate stamp. These are diagnostic association gates, not changes to safety or agricultural acceptance limits.

For each minimum gap, examine the corresponding plan revision, local reference, measured yaw, command age, downstream angular rate, localization error and TF. Separate pivots and recoveries from straight legs. A reference already displaced before motion points toward planning. A centered reference with rising estimated distance points toward tracking. Divergence of estimate from truth implicates localization or timing. Preserve uncertainty when channels disagree. Record minimum gaps, signed peaks, tracking RMS and command latency per leg, together with the original contact CSV and source hashes. Never use GT as an online stopping signal or planner input.
