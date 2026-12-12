# GeoZigZag Studio

GeoZigZag Studio is a local web application for planning agricultural routes and coverage missions. It helps operators define a field, review crop-row geometry, configure vehicle and clearance parameters, and export waypoint plans for further review.

## Features

- Geographic **Mission Route** planning with editable waypoints and safety zones.
- **Coverage** planning for differential, skid-steer and Ackermann vehicles.
- Rosbag import for offline RGB-D field reconstruction, with GNSS-assisted geographic output when available.
- Local metric planning when a recording has no usable GNSS reference.
- Manual correction of field extent, row direction, row spacing, anchor position and boundary geometry.
- Mission exports for common mapping and vehicle workflows.

## Install and launch

The standard installation needs Python 3.10 or later with `venv` support (`python3-venv` on Ubuntu). No ROS installation is needed for geographic routing or manual coverage planning.

```bash
git clone --branch main https://github.com/luispri2001/GeoZigZag.git
cd GeoZigZag
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m geozigzag --host 127.0.0.1
```

Open <http://127.0.0.1:8000>. The server prints the selected address if it uses another port. Map backgrounds, OpenStreetMap features, Spanish Cadastre data and public elevation tiles need an internet connection; the local planner and manual field tools can run without those services.

### Optional terrain and GeoTIFF support

GeoTIFF elevation input requires Rasterio:

```bash
python -m pip install -r requirements-dem.txt
```

### Optional ROS 2 runtime for reconstruction

Rosbag reconstruction is supported with ROS 2 Humble on Ubuntu 22.04. Install the system ROS packages, source ROS, then create an environment that can access ROS's Python packages:

```bash
sudo apt install python3-venv ros-humble-ros-base ros-humble-rosbag2-py \
  ros-humble-rosbag2-storage-default-plugins ros-humble-tf2-ros
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv-survey
source .venv-survey/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements-survey.txt
GEOZIGZAG_BAG_ROOT=/absolute/path/to/rosbags bash scripts/run_studio.sh
```

Open <http://127.0.0.1:8788>. Install and source any additional ROS message packages used by a recording before launching Studio. The survey dependencies include OpenCV, NumPy, SciPy and Matplotlib; ROS bag, message and TF libraries are provided by ROS rather than pip.

## Plan a mission

### Mission Route

1. Search for places or select points on the map to build an ordered route.
2. Add, move, reorder or remove waypoints; draw safety zones where needed.
3. Choose a routing strategy and review the route and mapped obstacle warnings.
4. Download the waypoint CSV, YAML, ArduPilot `.waypoints` file or plan JSON.

### Coverage

1. Draw a rectangle or polygon around the working area.
2. Set crop-row spacing and direction, waypoint spacing, start corner, robot type, headland and body clearance.
3. Generate the rows and turns, review the displayed route and clearance, then export the plan.

The planner models geometry and nominal vehicle kinematics. Soil slip, changing terrain, unrecorded obstacles and actual vehicle tracking are not simulated.

## Reconstruct a field from a rosbag

Place ROS 2 SQLite (`.db3`) recordings under the configured bag root, or set `GEOZIGZAG_BAG_ROOT` when launching Studio. Select **Import rosbag**, choose a recording and configuration, validate it, and start offline processing. The recording must include supported RGB-D camera data, camera calibration, odometry and the required TF transforms. GNSS topics can georeference the reconstruction when their messages and frame information are available.

Review the detected parameters and diagnostics before generating a plan. The workflow distinguishes observed values from inferred or assumed values. You can manually set missing field extent and row parameters, move the first-lane anchor, or edit the proposed field boundary. If the bag has no geographic reference, use the local metric view; its coordinates are not WGS84 until you provide a geographic anchor.

Reconstruction exports are Mission JSON and waypoint CSV. Importing a rosbag does not execute a robot mission.

## Current limitations

- Acquisition is offline: Studio imports existing rosbag recordings and does not record live sensor data.
- Reconstruction requires ROS 2 Humble, SQLite (`.db3`) bag storage and compatible message definitions, plus suitable camera calibration and TF data.
- Field extent and row geometry may be partly inferred. Review the evidence, fill missing values and confirm the boundary before planning.
- Geographic map and elevation services depend on external data availability and coverage.
- Plans are geometric proposals. Studio does not control a robot or guarantee safe execution in changing field conditions.

## Screenshot

![GeoZigZag Studio coverage planning](assets/studio-coverage.png)

## Attribution and development

Developed by Luis Prieto López at the University of León.

Research, simulation and advanced development documentation is maintained on [`develop`](https://github.com/luispri2001/GeoZigZag/tree/develop).
