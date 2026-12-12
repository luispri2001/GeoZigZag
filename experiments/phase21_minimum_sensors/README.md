# Minimum sensor information for row reconstruction

This offline study uses only Straight, Roundtrip 1 and Roundtrip 2. See [PROTOCOL.md](PROTOCOL.md) for frozen criteria and [the Phase 2.1 baseline](../phase21_sensor_acquisition/README.md) for the original replay. The recorded bags, calibration and source configuration remain immutable. The depth adapter is generated outside the Git tree and is only invoked by this experiment. No ROS graph or robot is needed.

## Reproduce

Use the survey runtime documented in the repository README and ROS 2 Humble message packages, including the recorded UBlox types. Set the bag directory and an empty external results directory. The baseline outputs come from the prior scientific evidence bundle with inputs supplement, extracted together.

```bash
export GEOZIGZAG_BAG_ROOT=/absolute/path/to/the/six-recording-directory
out=/absolute/path/to/new-results
reference=/absolute/path/to/extracted-phase21-acquisition-archive
study=experiments/phase21_minimum_sensors
JOBS=3 bash "$study/matrix.sh" "$out"
JOBS=3 bash "$study/matrix.sh" "$out" depth-no-wheel
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=95
export PYTHONPATH="$PWD:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 "$study/observability.py" "$GEOZIGZAG_BAG_ROOT" "$out/observability"
/usr/bin/python3 "$study/observability.py" "$GEOZIGZAG_BAG_ROOT" "$out/observability" \
  /absolute/path/to/archived/observability/annotations.json
MPLBACKEND=Agg /usr/bin/python3 "$study/analyze.py" "$out" "$reference"
```

The bag list is hard-coded to the three requested recordings. Check their hashes against the archived observability JSON and full-data manifests. Each run stores its realized config, command, derived topic counts and CDR payload sizes, exit result, pipeline files and GNU time logs. Derived DB3 copies are removed when the command completes. The no-RGB stock reader failure is an expected compatibility result, so consult each run's exit file. The no-EKF cases remove world-pose TF edges and remap the primary topic to ZED with native alignment. Their failure includes absence of the ground-height reference supplied by the removed TF. It cannot rule out a correctly grounded ZED-only estimator.

The RTK and RGB analyses are preflight studies. They quantify pose coverage and the sensitivity of manually selected lines to an assumed ground plane. Their clocks are diagnostic and omit the full reconstruction cost. The monocular probe uses recorded TF for camera pose, estimates apparent edge separation, and does not infer a wall count or produce a mission. Absolute geometry differences are only reported within a common frame. The no-GNSS result is local primary TF geometry, with no geographic anchor or bearing.

For analysis without reading any recording, unpack the experiment evidence and the two prior evidence ZIPs to separate directories, then pass the experiment and prior archive paths to the analysis command above. The archive carries script/config hashes, the frozen baseline manifests and the exact marked RGB pixel coordinates.
