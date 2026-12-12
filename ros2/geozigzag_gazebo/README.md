# GeoZigZag Gazebo Classic Simulation

This ROS 2 package creates repeatable agricultural field scenarios and spawns the Wildboar robot description in Gazebo Classic. It publishes simulated odometry, GNSS, IMU, RGB-D camera, TF and joint data for software development and offline reconstruction experiments.

The simulator runs in ROS domain **220**, with localhost-only ROS discovery and the default namespace **`/wildboar_sim`**. The launch file also assigns a domain-specific local Gazebo master. It does not connect to a physical robot. Avoid using another simulator or process on the same host that owns the corresponding Gazebo master port.

## Requirements

Use Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic 11. Set up ROS and its apt
repository using the [Humble installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
The package uses the ROS 2 `gazebo_ros` integration and these runtime dependencies:

- `gazebo_ros`, `gazebo_plugins`, and `hector_gazebo_plugins`
- `robot_state_publisher`, `xacro`, `rclpy`, `launch`, and `launch_ros`
- `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `std_msgs`, Python NumPy and PyYAML
- The external `wildboar_description` package, including its simulation URDF, meshes, sensor definitions and Gazebo plugins

RViz 2 is optional and required only with `rviz:=true`. `teleop_twist_keyboard` and `x-terminal-emulator` are optional and required only with `teleop:=true`. Install ROS packages from the ROS 2 Humble repositories or through the lab's maintained ROS environment. For example:

```bash
sudo apt update
sudo apt install \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-plugins \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions \
  python3-rosdep
```

Install `hector_gazebo_plugins` through the package source available for the target Humble installation or its maintained overlay. The Wildboar model references `libhector_gazebo_ros_magnetic.so`, so a missing plugin can prevent the magnetometer from loading. Resolve package dependencies for this package after sourcing ROS and the Wildboar workspace:

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths ros2/geozigzag_gazebo --ignore-src -r -y
```

`wildboar_description` is maintained outside this repository. Obtain the authorized Wildboar description source and its required package or plugin overlays through the lab's supported distribution process. Build those packages in a ROS workspace, then source that workspace's `install/setup.bash` after the ROS setup file. Cloning GeoZigZag does not install the robot model or its Gazebo plugins.

Before building, check that the sourced description has the simulation structure expected by this package:

```bash
ros2 pkg prefix wildboar_description
xacro "$(ros2 pkg prefix wildboar_description)/share/wildboar_description/robots/wildboar.urdf.xacro" \
  simulation:=true > /tmp/wildboar-simulation.urdf
```

The camera-enabled launch expects the description to include the `zed_camera_link_joint` mount and the `zed_camera_sensor` RGB-D plugin. The laboratory image used for this documentation had an older description with a `zed_camera_joint` instead. That version launched with camera sensors disabled, but the default camera-enabled launch stopped during description validation. Use a compatible Wildboar description revision when RGB-D simulation is required.

## Build

Source ROS and the external Wildboar workspace, then build this package from the repository root:

```bash
source /opt/ros/humble/setup.bash
source /path/to/wildboar_ws/install/setup.bash
(cd ros2 && colcon build --packages-select geozigzag_gazebo)
source ros2/install/setup.bash
```

Replace `/path/to/wildboar_ws` with the workspace containing the compatible
description and overlays. `(cd ros2 && colcon list)` should show the package.
This layout keeps colcon's build, install and log directories under the ignored
`ros2/` paths. Launch and run the inspection commands below from the repository root.

## Launch the field simulation

The package launch entry point is:

```bash
ros2 launch geozigzag_gazebo phase2.launch.py gui:=true
```

The defaults are `gui:=false`, `rviz:=false`, `camera_sensors:=true`, `namespace:=wildboar_sim`, and ROS domain 220. Set `gui:=true` to open Gazebo Classic's graphical client. To open RViz as well, use `rviz:=true`. The RViz view starts with the mapped odometry frame. It does not load a custom display configuration.

For a headless server with RGB-D sensors enabled:

```bash
ros2 launch geozigzag_gazebo phase2.launch.py \
  gui:=false rviz:=false camera_sensors:=true
```

To disable the camera sensors, use `camera_sensors:=false`. This removes the camera and depth sensor elements from the spawned robot model. It does not disable GNSS or IMU.

The launch file sets `ROS_DOMAIN_ID=220`, `ROS_LOCALHOST_ONLY=1`, and a local Gazebo master URI using port `11345 + ROS_DOMAIN_ID`. Domain 220 uses Gazebo master port 11565. It rejects a collision if the optional `physical_domain_id:=N` is set equal to the simulation domain. Set a different simulation domain with `ros_domain_id:=N` when another local simulator already uses 220. The valid ROS domain range is 0 through 232. Choose an unused Gazebo master port too.

The namespace controls robot nodes and mapped relative topics. The default namespace is `wildboar_sim`. The shared `/clock`, `/tf`, and `/tf_static` topics remain rooted in the isolated simulation ROS domain.

## Scenarios and observation profiles

The default scenario is `baseline.yaml`. Available scenario files are `baseline`, `extended`, `narrow`, `noisy`, `rotated`, and `wide`. Pass an absolute path or a path relative to the current directory:

```bash
ros2 launch geozigzag_gazebo phase2.launch.py \
  scenario:="$(ros2 pkg prefix geozigzag_gazebo)/share/geozigzag_gazebo/config/scenarios/wide.yaml" \
  gui:=true
```

Observation profiles describe stationary sensor viewpoints or scripted multi-pose observations. Available profiles are `static_frontal`, `static_ranges`, `oblique_left`, `oblique_right`, `multiple_headings`, `partial_headland`, `opposite_headland`, and `complete_headland`.

Launch a stationary observation profile like this:

```bash
ros2 launch geozigzag_gazebo phase2.launch.py \
  profile:="$(ros2 pkg prefix geozigzag_gazebo)/share/geozigzag_gazebo/config/observations/static_frontal.yaml" \
  gui:=true
```

Profiles that move the simulated robot run the `observation_runner` and publish commands to the mapped `cmd_vel` topic. For example, `complete_headland` drives between four simulated field corners. `observation_pose:=NAME` selects a named pose from a profile. `initial_x_m`, `initial_y_m`, `initial_z_m`, and `initial_yaw_deg` override the initial field-local pose when needed. Inspect a profile YAML before running it to understand its movements and duration.

Scenario parameters include field dimensions and heading, crop-row count, length, spacing and height, origin, robot starting pose, camera calibration, sensor rates and noise. The `noisy` scenario exercises configured measurement noise. These are simulation settings, not measured properties of a real field or robot.

## Inspect topics and sensor data

The topic map is defined in [`config/mappings/simulation.yaml`](config/mappings/simulation.yaml). Default mapped topics include:

| Stream | ROS topic |
|---|---|
| RGB image and calibration | `/wildboar_sim/camera/rgb/image_rect_color`, `/wildboar_sim/camera/rgb/camera_info` |
| Registered depth and calibration | `/wildboar_sim/camera/depth/depth_registered`, `/wildboar_sim/camera/depth/camera_info` |
| Point cloud | `/wildboar_sim/camera/points` |
| GNSS | `/wildboar_sim/gnss/fix`, `/wildboar_sim/gnss/velocity` |
| IMU | `/wildboar_sim/imu/data` |
| Odometry and velocity commands | `/wildboar_sim/odom`, `/wildboar_sim/cmd_vel` |
| Observation events | `/wildboar_sim/observations/events` |
| Clock and transforms | `/clock`, `/tf`, `/tf_static` |

The image topics are available when camera sensors are enabled and the external model/plugin versions match the camera interface expected here. Inspect the running graph from another terminal after sourcing the same environments:

```bash
source /opt/ros/humble/setup.bash
source /path/to/wildboar_ws/install/setup.bash
source ros2/install/setup.bash
export ROS_DOMAIN_ID=220
export ROS_LOCALHOST_ONLY=1

ros2 node list
ros2 topic list
ros2 topic info /wildboar_sim/odom --verbose
ros2 topic echo --once /wildboar_sim/odom
ros2 topic hz /wildboar_sim/imu/data
```

The launch sets the ROS and Gazebo domain variables within its own process tree. Set the ROS environment in other terminals before using `ros2` tools. `ROS_LOCALHOST_ONLY=1` confines ROS discovery to this host. It does not isolate processes from each other on that host.

## Record a simulation rosbag

The launch argument `record:=false` is reserved and does not start a recorder. Start `ros2 bag record` explicitly in a second terminal. The `in_sim_domain.sh` helper runs ROS commands with domain 220 and localhost-only discovery. It also accepts a physical-domain value and refuses an equal domain:

```bash
source /opt/ros/humble/setup.bash
source /path/to/wildboar_ws/install/setup.bash
source ros2/install/setup.bash

ros2 run geozigzag_gazebo in_sim_domain.sh \
  --physical-domain-id 42 -- \
  ros2 bag record -o /path/to/output/field_run \
  /clock /tf /tf_static /wildboar_sim/robot_description \
  /wildboar_sim/odom /wildboar_sim/joint_states /wildboar_sim/cmd_vel \
  /wildboar_sim/gnss/fix /wildboar_sim/gnss/velocity /wildboar_sim/imu/data \
  /wildboar_sim/camera/rgb/image_rect_color \
  /wildboar_sim/camera/rgb/camera_info \
  /wildboar_sim/camera/depth/depth_registered \
  /wildboar_sim/camera/depth/camera_info /wildboar_sim/camera/points \
  /wildboar_sim/observations/events
```

Replace `42` with the physical ROS domain ID if known, or omit
`--physical-domain-id 42` when that information is unavailable. Use
`--domain-id N` if you launched the simulator on a different domain. The recorder does not issue motion commands. Check that the selected profile has finished and stop recording with Ctrl-C. The output path must not already contain the requested bag. Camera images and point clouds produce large bags. Omit camera topics when `camera_sensors:=false`.

## Reproducing archived simulation experiments

The committed YAML scenarios, observation profiles, package tests and launch configuration are reproducible from this repository revision. Historical recordings, simulator overlays, mission references and generated experiment outputs are stored separately and may require additional paths or older software revisions. Consult the [Phase 2 research release index](../../docs/research_release.md) and the [scientific simulation archive](https://drive.google.com/drive/folders/1JAHxlYIOPXM1q3Fr3GvDC6_BQgcVYZQL) for the preserved evidence. Do not assume those external datasets or overlays are installed by this repository.

### Nominal pilot plan-only replay

For the Attempt 019 reference, use the bag
`baseline_seed7_complete_headland_attempt_005` and the frozen mission
`mission_attempt019_from_pilot002.json`. Copy
[`configs/phase2_nominal_mvp.json`](../../configs/phase2_nominal_mvp.json)
to a local path. Set `source.rosbag`, `regression_reference.mission` and
`ros.setup_files` to the corresponding local assets and overlays. Keep the
two recorded SHA-256 values in the config so the replay checks both inputs.

From the repository root, with the [survey environment](../../README.md#development-setup)
active and a new output directory path:

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=220
bash scripts/phase2/run_phase2_pipeline.sh \
  --config /absolute/path/to/local-nominal-mvp.json \
  --out /absolute/path/to/new-plan-only-run
```

The plan-only replay keeps execution disabled. Inspect `manifest.json`,
`planning/mission_candidate.json` and `planning/regression_comparison.json`.
When the assets are in the locations specified by the tracked config, the
historical regression can also be run directly:

```bash
python -m pytest -q tests/test_phase2_pipeline.py \
  -k test_plan_only_entry_point_reproduces_the_attempt_019_reference
```

## Package tests

The scenario and geometry tests run without a live Gazebo instance. To run
the package tests after building, source ROS and the external workspace:

```bash
source /opt/ros/humble/setup.bash
source /path/to/wildboar_ws/install/setup.bash
(cd ros2 && colcon test --packages-select geozigzag_gazebo && colcon test-result --verbose)
```

From the repository root, the test modules can also be run with pytest when the ROS Python modules are available:

```bash
PYTHONPATH="$PWD/ros2/geozigzag_gazebo${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m pytest -q ros2/geozigzag_gazebo/test
```

## Laboratory launch check

On 2026-12-12, the package built successfully with ROS 2 Humble and the laboratory's external Wildboar workspace. A headless launch with `camera_sensors:=false` spawned Wildboar in domain 220. ROS discovery showed `/wildboar_sim/odom`, `/wildboar_sim/gnss/fix`, `/wildboar_sim/gnss/velocity`, and `/wildboar_sim/imu/data`. A sample odometry message was received.

The laboratory's installed `wildboar_description` revision did not match the camera mount expected by the default launch. Consequently, the default launch with camera sensors enabled was not validated there. The `hector_gazebo_plugins` package was absent from the ROS overlay, so the magnetometer plugin was unavailable. Follow the requirements above and repeat the camera-enabled launch with the compatible description and plugin overlay before relying on simulated RGB-D topics.
