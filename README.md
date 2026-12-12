# GeoZigZag Studio — research milestone

A local web application for agricultural field coverage and geographic mission
planning. Draw a field on the map, configure rows and robot kinematics, preview
the route, and download waypoints and plan metadata. The research pipeline turns
recorded RGB-D, pose and optional GNSS evidence into editable field coverage.

- **Geographic planning** provides map-based mission routing and manual coverage.
- **Phase 2** connects Gazebo experiments, offline field reconstruction,
  localization source arbitration and operator-reviewed coverage.
- **Phase 2.1** reduces replay cost while preserving the Phase 2 outputs on the
  archived regression cases.

This milestone supports offline research and plan export. Vehicle execution and
field navigation validation are outside this release.
[Research milestones and evidence](docs/research_release.md)

## Install and run

Requires Python 3.10 or newer.

```bash
git clone --branch v0.2.0-research https://github.com/luispri2001/GeoZigZag.git
cd GeoZigZag
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m geozigzag
```

Open [localhost:8000](http://localhost:8000/). The server prints the actual port
and tries the next one if the default is busy. `make serve` is equivalent.
Do not use `file://` or a standalone static server: coverage and geospatial
features require the included Python APIs.

```bash
python -m geozigzag --port 8080 --no-auto-port
python -m geozigzag --help
```

Runtime dependencies include Shapely (field geometry), Pillow (DEM tiles),
pyproj (Catastro coordinate transforms) and PyYAML (read-only rosbag metadata
catalogue). Leaflet and map imagery load from public
services. Uncached elevation, Catastro, OSM and optional OSRM requests require
internet access; downloaded geospatial responses are cached locally.

## Map navigation

Use **Find a place** on the map to search by locality or postal code. Select
a result to center the map, or enter decimal coordinates as `latitude, longitude`
(for example, `42.93932, -6.31943`). **Fit map** returns to the planned field or
mission. Coordinate entry does not make a geocoding request.

Name lookup uses [GeoNames](https://www.geonames.org/) data through the
[Open-Meteo Geocoding API](https://open-meteo.com/en/docs/geocoding-api) and
requires internet access. The public API is available for
[non-commercial use](https://open-meteo.com/en/terms).

## Field coverage

Open [Coverage](http://localhost:8000/?mode=coverage), draw a rectangle or polygon,
then configure row spacing, waypoint spacing, bearing and start corner.

The **Robot & headland turns** panel supports:

- **Differential drive:** stop, rotate in place, move to the next row, rotate.
- **Skid-steer / tracked:** the same ideal geometry; soil slip is not modelled.
- **Ackermann:** forward Dubins turns; minimum radius comes from wheelbase and
  maximum steering angle.

Set the body clearance radius and headland inset. Clearance must enclose the
complete robot and implement about the rotation centre, or rear axle for
Ackermann. Press **Generate route**: working rows are green and turns orange.
A turn that cannot fit inside the checked field/headland prevents export.
Changing parameters invalidates downloads until regeneration.

**Load reproducible field demo** provides a fixed geometric example. It is not a
survey of real land use or obstacles at those coordinates. The same planner is
available from the command line:

```bash
python -m geozigzag.coverage_cli
python -m geozigzag.coverage_cli --robot differential
python -m geozigzag.coverage_cli --config configs/robot_coverage_demo.json
```

Each run creates a new timestamped directory under `outputs/`. `--out outputs/my-new-run` selects an explicit directory; existing directories are
rejected to prevent overwriting results.

See [robot headland planning](docs/robot_headlands.md) for parameters, geometry,
actions and limitations.

## Phase 2 field survey

Open **Coverage** and choose **Import rosbag**. Validate a server-side recording,
process it, or open a saved run. Reconstruction compares EKF/TF, wheel and ZED
odometry where available. With a valid GNSS alignment the map shows WGS84
coordinates. Otherwise the application uses local metric XY.

Review observed, inferred and configured values before export. The map and
coordinate editor support correcting field vertices and the row anchor.
A reviewed boundary can extend coverage beyond the surveyed rows. The
planner checks lane and turn clearance and abstains when it cannot produce
a supported plan.

### Install the survey runtime

Use ROS 2 Humble with the system-compatible Python interpreter and a virtual
environment that can import the ROS Python packages:

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv-survey
source .venv-survey/bin/activate
python -m pip install -r requirements-survey.txt
python -c 'import rosbag2_py, rclpy, tf2_ros, cv2, scipy'
GEOZIGZAG_BAG_ROOT=/path/to/recordings bash scripts/run_research_studio.sh
```

Install the Humble SQLite rosbag storage plugin and standard message packages
if missing. Source an overlay with the recording's matching `ublox_msgs` types
to use full receiver telemetry. The optional GeoTIFF dependency is in
`requirements-dem.txt`. A web-only installation can use `requirements.txt`
and review saved results without ROS.

The launcher defaults to [localhost:8788](http://127.0.0.1:8788/). Its data
root defaults to `~/.local/share/geozigzag/phase2` when `XDG_DATA_HOME`
is unset. It stores launches under `research-release/runs` and
`research-release/jobs`. Set `GEOZIGZAG_PHASE2_ROOT`,
`GEOZIGZAG_STATE_ROOT`, `GEOZIGZAG_BAG_ROOT`, `GEOZIGZAG_PORT`,
or `GEOZIGZAG_PYTHON` to configure the launch. The module also accepts
repeated `--phase2-bag-root` arguments.

### ROS inputs and offline replay

| Role | Wildboar 2 survey topics |
|---|---|
| Required image and calibration pairs | `/wildboar2/zed/rgb/color/rect/image`, `/wildboar2/zed/depth/depth_registered`, and their RGB and depth `camera_info` streams |
| Required pose and extrinsics | `/wildboar2/odom`, `/tf_static`, and `/tf` for the configured primary TF source |
| Recommended for source arbitration | `/wildboar2/wheel/odometry`, `/wildboar2/zed/odom`, `/wildboar2/imu` |
| Recommended for geographic operation | `/wildboar2/fix`, `/wildboar2/navpvt`, the antenna transform and configured GNSS diagnostics |

Use a closed SQLite rosbag directory whose metadata names the verified database.
For a source or output elsewhere, pass paths explicitly:

```bash
python -m geozigzag.phase2_pipeline --config configs/phase2_wildboar2_survey.json \
  --bag /path/to/recording --out /path/to/new-run --gnss-mode auto
```

Use `--gnss-mode disable` for local metric reconstruction. The [survey pipeline
reference](docs/phase2/wildboar2_real_survey_pipeline.md) documents exact topic
names and frame contracts. The [web workflow](docs/phase2/web_workflow.md)
documents parameter editing, API routes and exports.

## Mission routing

The normal URL opens **Mission route**, with local semantic A* and the real DEM.
Use the waypoint drawer or click the map to add ordered targets. Strategies are
Direct interpolation, Local costmap A*, and optional OSRM paths.

Local A* downloads a bounded corridor of public semantic data before generation.
Spanish Cadastre supplies buildings where available; OSM adds buildings, water,
forest and scrub. Buildings/water are blocked, forest/scrub add traversal cost,
and DEM slope adds cost or blocks steep cells. Manual semantic zones are also
supported. Missing mandatory data or invalid obstacle clearance produces a
visible error. DEM failures never silently substitute synthetic or flat terrain.

This is geographic route preparation. Mission paths do not enforce the robot
headland kinematics used in Coverage.

### Elevation inputs

The default real DEM uses public AWS Terrarium tiles, cached under
`data/dem_cache/`. Alternative inputs:

```bash
# GeoTIFF support is optional.
python -m pip install -r requirements-dem.txt
python -m geozigzag --dem-geotiff /path/to/elevation.tif

# Existing raw Terrain-RGB tiles with metadata.json and dem/.
python -m geozigzag --terrain-world /path/to/terrain-directory
```

`--no-dem` disables server elevation; also select **Off** in the UI to plan
without it. `--no-catastro` is available for locations outside its coverage or
explicit diagnostics. Catastro caches use `data/catastro_cache/`, and OSM caches
use `web/osm_semantic_cache/`. Caches and route outputs are not committed.

## Exports

Web downloads: CSV, YAML, Mission Planner/ArduPilot `.waypoints` and Plan JSON.
Coverage CLI also exports GeoJSON and `.waypoints`.
Coordinates are WGS84 latitude/longitude; yaw is in radians counterclockwise
from east. Quaternions use the same planar ENU orientation.

Coverage exports retain `action` (`drive` or `rotate`) and `phase` (`row` or
`headland`). A stationary rotation intentionally repeats a position with a new
yaw. Consumers must stop and execute that action rather than deduplicating it.
The ArduPilot WPL export is a position-only mission at 0 m relative altitude:
it removes consecutive duplicate positions and does not encode yaw or stationary
`rotate` actions. ArduPilot's vehicle controller therefore determines how turns
are driven. Plan JSON includes robot settings, route geometry and metrics. Survey exports carry their frame, provenance and execution-authorization
metadata. The simulated pilot controller is documented separately.

See [obstacle evaluation](docs/obstacle_evaluation.md) for the current planner
scope and why obstacle count alone cannot define an optimality threshold.

## Tests

```bash
python -m pip install -r requirements-dev.txt
make test
make test-integration
```

Tests cover coverage kinematics, containment, exports, DEM decoding, Catastro,
OSM parsing/caches, web contracts, API/CLI consistency and output protection.
Core planner and web API tests use fixtures. ROS-enabled survey tests require
the survey dependencies. The optional GeoTIFF test needs rasterio. Legacy pilot
replay tests that depend on external datasets document their inputs in the
[research release guide](docs/research_release.md).

## Repository layout

```text
web/                  Browser application and planning workspaces
geozigzag/            Web APIs, routing, coverage, reconstruction and GNSS
geozigzag/field_survey/  RGB-D observations and field geometry
configs/              Demo, recorded-survey and historical simulation profiles
scripts/              Studio launcher, offline replay and evaluation
ros2/                 Gazebo package and simulation support
tests/                Unit, HTTP/CLI and browser regression suites
docs/                 Architecture, workflows, contracts and evidence index
outputs/ and data/    Local route output and geospatial caches
```

[Architecture and coordinates](docs/architecture.md)

## Troubleshooting

- **API unavailable:** start `python -m geozigzag` from the repository root and
  use the port printed by the server.
- **No turn fits:** increase headland, change row direction/spacing, or review
  the vehicle dimensions and steering limits.
- **DEM/semantic request fails:** check connectivity and the visible error.
  Cached areas can be reused; uncached public data needs a working service.
- **Stale downloads:** regenerate after changing the field, robot or routing
  parameters.
