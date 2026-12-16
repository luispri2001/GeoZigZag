# GZZ-P27 | Simulator pose isolation

Base revision 882d92f. ROS Humble, Gazebo Classic 11.10.2, Gazebo
development headers, local simulation description overlay, Python survey
dependencies and pyproj. See [protocol](PROTOCOL.md) and [report](REPORT.md).

Raw bags and world poses are in separate files. The simulator samples
parent-link and sensor pose during WorldUpdateEnd, writes in world axes,
and applies the native camera to ROS optical rotation (right/down/forward).
It publishes no ROS topics. The plugin attaches only when explicitly passed
through the localhost-only experimental capture wrapper. Camera mount agreement
is verified on the matched frames. Use an unused local domain 221 and master
port 11566. No ROS bridge.

```bash
A=/tmp/GZZ-P27-reproduction
mkdir "$A"
source /opt/ros/humble/setup.bash
colcon --log-base "$A/colcon-log" build --base-paths ros2/geozigzag_gazebo --build-base "$A/build" --install-base "$A/install" --symlink-install
g++ -std=c++17 -O2 -shared -fPIC experiments/phase27/pose_recorder.cc $(pkg-config --cflags --libs gazebo) -o "$A/libgzz_pose.so"
g++ -std=c++17 experiments/phase27/geo_probe.cc $(pkg-config --cflags --libs gazebo) -o "$A/geo_probe"
"$A/geo_probe"
python3 -m experiments.phase27.capture "$A" longitudinal transverse elbow complement
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
for c in longitudinal transverse elbow complement; do
  /usr/bin/time -v python3 -m experiments.phase27.replay "$A/$c" "$A/results/$c"
done
python3 -m experiments.phase27.geodesy "$A"/{longitudinal,transverse,elbow,complement}
python3 -m experiments.phase27.attitude "$A"/{longitudinal,transverse,elbow,complement}
python3 -m experiments.phase27.oblique "$A"/results/{longitudinal,transverse,elbow,complement}
python3 -m experiments.phase27.score "$A" "$A/results"
```

For exact reproduction use archived bags, sidecars and profiles rather than
reacquiring. Concatenate ZIP parts with the same stem, verify SHA-256 and
extract each ZIP into its own named case directory. Make results in a new
directory. Per-frame matching uses only the last physics sample no more
than 5 ms before the image header. The paired fit excludes all TF-rejected
frames. The extra sidecar matches indicate timestamp availability only.

The scorer opens true geometry only after fitting. Boundary and endpoint
counterfactuals borrow simulated longitudinal planes and boundary corners
as if independently supplied. The endpoints attach to the fitted wall axes.
They never correct orientation, spacing or lateral identity. For planner
compatibility only, the temporary copy populates fields consumed as crop-wall
segments. Those fields represent synthetic bounds, never observed intervals,
and the copy is discarded. The measured headland polygons are checked in
evaluation. Separate negative controls place their 3 m longitudinal depth
in the planner's uniform headland inset. The resulting infeasibility is an
interface finding, independent of how much turning space the physical field has.
