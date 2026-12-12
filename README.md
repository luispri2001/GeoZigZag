# GeoZigZag Studio

GeoZigZag Studio is a local web application for planning agricultural field
coverage and geographic missions. Draw a field or reconstruct one from an
existing RGB-D recording, review the geometry and vehicle clearance, and export
a plan for offline use.

![Mission Route workspace showing a geographic plan](docs/images/studio-mission-route.png)

![Coverage workspace showing field rows and headland turns](docs/images/studio-coverage.png)

## Install and start

The standard web installation needs Python 3.10 or later, pip, Git, and a
modern browser. On systems that package Python's virtual environment support
separately, install it before running these commands.

```bash
git clone --branch main https://github.com/luispri2001/GeoZigZag.git
cd GeoZigZag
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m geozigzag --host 127.0.0.1
```

Open [Studio on localhost](http://127.0.0.1:8000/). Use the port printed by
the server if 8000 is occupied. Start the Python server from the repository root
so the browser and the local APIs are available together.

The web installation supports manual planning, browsing server-side recording
metadata, and reviewing existing survey runs. Creating a new reconstruction
requires the [optional ROS runtime](#optional-ros-2-runtime-for-reconstruction).
Maps and uncached data from external services require network access.

## Mission Route

1. Open **Mission route**. Find a place by name or enter decimal coordinates as
   `latitude, longitude`.
2. Add ordered targets from the waypoint drawer or directly on the map.
3. Choose direct interpolation, local costmap A*, or the optional OSRM service.
   Local A* can account for mapped buildings, water and vegetation, manual
   semantic zones, and DEM slope. Review the layers and any service errors.
4. Generate the route, inspect it on the map, then download the plan.

Mission Route is for geographic route preparation. Use **Coverage** for turns
constrained by the selected vehicle model.

## Coverage

1. Select **Coverage → Manual configuration**. Draw a field polygon or load
   the built-in geometric demo.
2. Enter bearing, row and waypoint spacing, start corner, and headland inset.
   Choose differential, skid-steer, or Ackermann and supply the clearance and
   steering parameters for the vehicle and implement.
3. Generate the route. Inspect the work rows and turns before exporting. A
   field that cannot accommodate a checked turn can require a larger headland,
   a different row layout, or a correction to the field boundary.

Use **Import rosbag** for semi-automatic coverage. You can start with partial
observations and complete missing parameters during review. A boundary edited
by the operator can extend the planned area beyond the observed rows.
[Headland and clearance reference](docs/robot_headlands.md)

## Optional ROS 2 runtime for reconstruction

Use ROS 2 Humble and its system Python on Ubuntu 22.04. Install the Humble ROS
base, ROS Python rosbag reader, SQLite storage plugin and standard message
packages using the [official Humble installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
With the ROS apt repository configured:

```bash
sudo apt install ros-humble-ros-base ros-humble-rosbag2-py ros-humble-rosbag2-storage-default-plugins ros-humble-tf2-ros
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv-survey
source .venv-survey/bin/activate
python -m pip install -r requirements-survey.txt
python -c 'import rosbag2_py, rclpy, tf2_ros, cv2, scipy'
GEOZIGZAG_BAG_ROOT=/absolute/path/to/recordings bash scripts/run_research_studio.sh
```

The optional launcher opens [Studio on port 8788](http://127.0.0.1:8788/).
The bag root must contain completed ROS 2 SQLite recordings with
`metadata.yaml` and their referenced `.db3` files. It is a path on the
computer running Studio. The launcher writes jobs and runs under
`$GEOZIGZAG_STATE_ROOT`, which defaults to the `research-release` directory
under the Studio Phase 2 data root. See the [survey workflow](docs/phase2/web_workflow.md)
for paths, command-line use, and error recovery.

### Recording inputs

Studio's bundled browser reconstruction profile uses the following Wildboar 2
topic names. Preserve their timing, camera calibration, and transform frames.

| Role | Topics |
|---|---|
| Required RGB-D and calibration | `/wildboar2/zed/rgb/color/rect/image`, `/wildboar2/zed/rgb/color/rect/camera_info`, `/wildboar2/zed/depth/depth_registered`, `/wildboar2/zed/depth/camera_info` |
| Required pose and extrinsics | `/wildboar2/odom`, `/tf_static`, and `/tf` for the configured primary TF source |
| Recommended for localization comparison | `/wildboar2/wheel/odometry`, `/wildboar2/zed/odom`, and `/wildboar2/imu` |
| Recommended for geographic operation | `/wildboar2/fix`, `/wildboar2/navpvt`, the antenna transform to `base_link`, and configured GNSS diagnostics |

Source the overlay that supplies the matching `ublox_msgs` types when using
receiver telemetry recorded with those types. Inspect the
[profile](configs/phase2_wildboar2_survey.json) for exact topics, frames and
sensor tolerances.

### From recording to plan

1. Open **Coverage → Import rosbag**, choose a recording and validate it.
2. Start processing or open a saved run. Reconstruction compares the available
   primary EKF/TF, ZED and wheel odometry sources. Studio restores active job
   status after a browser refresh.
3. Inspect the observations and review the field geometry. Enter missing values,
   edit the working boundary and anchor as needed, and confirm assumptions such
   as inferred ends and headland space.
4. Select **Generate mission**. Review the lane and turn clearance checks,
   then export the plan if generation succeeds.

A valid GNSS alignment places the metric reconstruction on the WGS84 map.
When localization cannot establish geographic alignment, Studio shows the
geometry in local metric XY. You can also load a local geometry JSON in
Coverage and explicitly review it before generating a plan.

## Mission exports

| Workflow | Formats |
|---|---|
| Geographic Mission Route and manual Coverage | CSV, YAML, Plan JSON, ArduPilot `.waypoints` |
| Coverage from a reconstruction or local geometry | Mission JSON and waypoint CSV, with frame and review information |
| Coverage CLI | Plan and request JSON, CSV, YAML, GeoJSON and ArduPilot `.waypoints` |

Mission JSON and CSV keep frame and provenance information where supported.
For local survey exports, coordinates are in metres. Geographic waypoints use
WGS84. Coverage action-aware exports distinguish driving from stationary
rotation. ArduPilot WPL contains positions at zero relative altitude and
omits stationary rotations and headings.

## Repository layout

| Path | Contents |
|---|---|
| `web/` | Browser interface, map tools and workflow state |
| `geozigzag/` | Web APIs, coverage, geographic services, RGB-D geometry and GNSS alignment |
| `configs/` | Recorded-survey profile, demo and planner compatibility fixtures |
| `scripts/` | Optional ROS-enabled launch and offline reconstruction entry points |
| `tests/` | Application, planner and browser regression tests |
| `docs/` | User workflows, architecture and planning contracts |

For developer setup, simulation and reproducibility, see the
[research branch](https://github.com/luispri2001/GeoZigZag/tree/develop).

## Troubleshooting

| Symptom | Check |
|---|---|
| Page loads but APIs fail | Run the Python server from the repository root. Open its printed localhost URL. |
| Recording is missing or invalid | Set the allowed bag root, close the recording, and check its metadata and database files. |
| Job reports a missing ROS import or topic | Source Humble and the required overlays in the launch shell. Verify the imports and the recording's topic names. |
| Lane count extends beyond the working area | Check lane count, spacing, anchor and boundary together. Widen the boundary only where the physical field supports the added work. |
| No checked turn fits | Verify clearance, steering limits, headland space and inferred row ends. Edit the parameters or boundary and regenerate. |
| Downloads are unavailable after editing | Regenerate the plan using the revised inputs. |
| Map, terrain or semantic data is unavailable | Check connectivity and provider errors. For planning without terrain, select **Off** and start the server with `--no-dem` if needed. |

## Current limits

Studio prepares offline plans. It does not command a robot or verify that the
physical field is safe to traverse. Reconstruction assumes a dominant family of
approximately parallel rows. Partial surveys, RTK outages and disagreement
between odometry sources can limit what the application can infer. Review
inferred field extent and turn clearance on site. External maps can omit real
obstacles, and cached data can be out of date. Studio is intended for local use
and has no hosted authentication.
