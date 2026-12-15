# Phase 2.6 | Offline survey review and Gazebo capture

Start at the repository root on Ubuntu 22.04 with Humble, the survey dependencies,
Shapely, matplotlib and OpenCV. See PROTOCOL.md for the frozen questions.
The controller is outside this workflow. No automatic stop, geographic approval or export.

## Operator path

1. Obtain a boundary and confirm crop ends, obstacles and usable turning space independently.
2. Run `bash experiments/phase26/review.sh /absolute/path/to/bag /tmp/new-review`.
   Use a new directory. Check survey.json for rates, timing, missing inputs, TF span,
   camera identities and GNSS quality. Inspection alone uses
   `python3 -m experiments.phase26.session inspect BAG`. One SQLite file per session.
   Header clocks are used for sensors and receipt times for multiplexed TF rates.
   TF span is a coarse screen. Replay checks actual transform availability.
3. In Studio open Coverage → Import rosbag → Acquisition review. Load
   survey.trace.json, choose the closest **synthetic** size and move the window slider.
   Sensor summary covers the whole bag. Only the decision uses prefix evidence.
   If a block loses a wall, seek a different view across the gaps. A repeated pass
   along the same lane may contribute little. Never infer unseen ends from stability.
4. Use the existing recording workflow separately for supported real recordings.
   Confirm geometry and external constraints before generating and inspecting the
   offline candidate. Keep simulation local. Never transfer its origin to a real field.
   Trace review has no write access to planning state. Live collection is disabled.

For the next authorized physical session, verify wheel input to EKF and continuous
30 Hz local pose first. Compare short stationary raw and native JPEG Q90 recordings
at unchanged cadence. Retain registered 32FC1, both calibrations, TF, IMU, primary
and ZED odometry, fix and receiver telemetry. Omit only the recorded wheel topic.
Check image stamps and alignment, TF gaps, RTK transitions, CPU, temperature, disk,
dropped messages and controller responsiveness. Verify the publisher quality separately.
Revert to raw if checks fail. Only then consider supervised lateral/headland views
and a measured independent survey. No hardware throughput or geographic claim.

## Isolated simulation

Use the compatible easynav_sim_ws simulation description, Humble Gazebo Classic 11,
Xvfb and software GL as in GZP2-NOM-SIM-001. Build in a fresh shell.
Use an unused local domain 221 and master port 11566, without any bridge.
The launcher clears inherited ROS settings. No commands are sent during replay.

```bash
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/gzzbuild/log build --base-paths ros2/geozigzag_gazebo --build-base /tmp/gzzbuild/build --install-base /tmp/gzzbuild/install --symlink-install
D=experiments/phase26
A=/tmp/new-evaluation
S=ros2/geozigzag_gazebo/config/scenarios/baseline.yaml
N=nominal
Y=0.0
bash "$D/sim.sh" launch "$A/$N" "$S"
# Repeat variables in separate terminals after sensors appear
bash "$D/sim.sh" topics "$A/$N"
bash "$D/sim.sh" record "$A/$N" "$S"
# After all subscriptions succeed
bash "$D/sim.sh" drive "$A/$N" "$S" "$D/straight.yaml" "$Y"
```

Stop the recorder with Ctrl-C after trajectory completion, wait for metadata,
then interrupt launch separately. Repeat with N=holdout, S=experiments/phase26/holdout.yaml,
Y=0.6108652381980153. Startup waits affect frame counts. Use archived bags for exact replay.
Optional fourth record argument --jpeg selects an advertised compressed transport,
without setting quality. Verify format and calibration afterwards. Missing topics
fail closed. The 2 GiB floor only checks initial space. roundtrip.yaml specifies a
lateral out-and-back on the headland, unmeasured here. Existing observation profiles
cover corner views. Gap and offset affect the middle row. Thickness, heading, count,
field and row lengths (hence headlands), spawn and noise remain YAML parameters.
Occlusion comes from visible surfaces. No independent occluder generator yet.

## Reproduce measured comparisons

Download the three Gazebo parts in 03_Simulation and SHA256SUMS from the results archive.
Concatenate in numerical order, verify, then unzip in a fresh A directory.
Use archived Phase 2.3 frame evidence P and immutable original bag directory B.
The estimator reads only bag data or frame evidence. Only score reads truth.

```bash
cat GZP2-P26-20261215-Gazebo.zip.part0{0,1,2} > GZP2-P26-20261215-Gazebo.zip
sha256sum -c SHA256SUMS
unzip GZP2-P26-20261215-Gazebo.zip -d "$A"
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
for bag in "$B"/geozigzag_{straight,roundtrip}_20261210_*; do
  python3 -m experiments.phase26.session inspect "$bag" > "$A/${bag##*/}.json"
done
python3 -m experiments.phase26.fixture "$A/nominal/bag" "$A/jpeg/bag"
for N in nominal holdout jpeg; do
  python3 -m experiments.phase26.session inspect "$A/$N/bag" > "$A/$N.json"
  GEOZIGZAG_TOPIC_IMU=/wildboar_sim/imu/data GEOZIGZAG_SOURCE_BAG="$A/$N/bag" GEOZIGZAG_RECONSTRUCTION_OUT="$A/$N/full" /usr/bin/time -v python3 scripts/phase2/reconstruct_rgbd_bag.py
done
for N in nominal holdout; do
  /usr/bin/time -v python3 -m experiments.phase26.replay "$A/$N/bag" "$A/$N/frames.jsonl"
done
python3 -m experiments.phase26.verify "$A"
/usr/bin/time -v python3 -m experiments.phase26.compare "$P" "$A"
python3 -m experiments.phase26.score "$A"
python3 -m experiments.phase26.summary "$A"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ros2/geozigzag_gazebo:"$PYTHONPATH" python3 -m pytest -q tests/test_phase2*.py ros2/geozigzag_gazebo/test
```

Replay uses the Phase 2.3 hold at exposure and receive cutoff, with exact calibration
allowed to arrive later. Prefix fits are recomputed offline from frame evidence.
The archive also contains unsuccessful early checks. See REPORT.md for interpretation.
