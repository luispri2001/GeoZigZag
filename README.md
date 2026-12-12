# GeoZigZag research and development

This branch contains GeoZigZag Studio, its offline field-survey pipeline, the
ROS 2/Gazebo research environment, and reproduction tools. For the stable web
installation and operator workflows, use the [Studio guide on main](https://github.com/luispri2001/GeoZigZag/blob/main/README.md).

## Architecture

| Layer | Location and responsibility |
|---|---|
| Browser | `web/index.html` and `web/static/` implement separate Mission Route and Coverage workspaces, the map and local metric views, parameter review, and mission downloads. |
| HTTP and geographic services | `geozigzag/web_server.py` serves Studio and the coverage, OSM, Catastro and elevation APIs. Geographic mission routing runs in the browser. |
| Coverage | `geozigzag/robot_coverage.py`, `headland.py` and `robot.py` build and check rows and turns for supported vehicle models. `phase2_field_planner.py` adapts reconstructed geometry to the planner. |
| Survey orchestration | `phase2_recordings.py`, `phase2_bag_integrity.py`, `phase2_jobs.py` and `phase2_web_api.py` manage read-only bag validation, persistent jobs, saved results and reviewed plans. |
| RGB-D and localization | `phase2_pipeline.py` orchestrates `scripts/phase2/reconstruct_rgbd_bag.py`, `geozigzag/field_survey/`, GNSS alignment and evidence-based odometry arbitration. The replay optimizations retain the three localization candidates. |
| Research | `ros2/geozigzag_gazebo/` provides simulated scenarios, sensor mappings and observation profiles. `scripts/phase2/` also holds research evaluation and experimental pilot tools. |
| Contracts and tests | `docs/phase2/contracts/`, `tests/` and the Gazebo package tests cover the planner, sensor and frame contracts, replay behavior and browser workflows. |

See the [application architecture](docs/architecture.md) and
[coverage planner contract](docs/phase2/contracts/planner.md) for coordinate
conventions and clearance rules.

## Research milestones

- **Geographic planning** delivered the map-based mission route and manual
  coverage workflows.
- **Phase 2** added isolated simulation, recorded RGB-D reconstruction,
  GNSS/RTK georeferencing, source arbitration, and operator-reviewed offline
  planning. The experimental Gazebo pilot belongs to the research environment.
- **Phase 2.1** reduced offline replay overhead while preserving decisions and
  outputs on the validated recordings. The archived results identify the actual
  baseline, candidate and recording hashes.

`v0.2.0-research` is the frozen integrated research milestone.
[Research release and experimental evidence](docs/research_release.md)

## Development setup

Use Python 3.10 or later for the web application. For ROS-enabled development,
start with ROS 2 Humble on Ubuntu 22.04 and install the ROS base, Python bag
reader, SQLite storage plugin and TF dependencies from the
[Studio runtime guide](https://github.com/luispri2001/GeoZigZag/blob/main/README.md#optional-ros-2-runtime-for-reconstruction).

```bash
git clone --branch develop https://github.com/luispri2001/GeoZigZag.git
cd GeoZigZag
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv-survey
source .venv-survey/bin/activate
python -m pip install -r requirements-survey.txt -r requirements-dev.txt
python -c 'import rosbag2_py, rclpy, tf2_ros, cv2, scipy'
```

For web-only development, use a regular virtual environment with
`requirements-dev.txt` and run `python -m geozigzag --host 127.0.0.1`.
Optional GeoTIFF support is listed in `requirements-dem.txt`. A development
server reads the checked-out web files, so refresh after frontend changes and
restart after backend changes.

To test the survey UI, use a local recording root and an isolated writable
state directory. Configure receiver message overlays before starting the server
if the recordings use custom types.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
export GEOZIGZAG_BAG_ROOT=/absolute/path/to/recordings
export GEOZIGZAG_STATE_ROOT="$HOME/.local/share/geozigzag/studio-dev"
export GEOZIGZAG_PORT=8788
bash scripts/run_research_studio.sh
```

Open [Studio on localhost](http://127.0.0.1:8788/). See the
[web workflow](docs/phase2/web_workflow.md) for acquisition, parameter review,
and artifact layout. The [Gazebo guide](ros2/geozigzag_gazebo/README.md)
covers the separate simulator build, sensor checks, and recording workflow.

## Regression tests

From the repository root with the survey runtime active, run the standard
Python suite and the Gazebo package's source-tree tests:

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
export PYTHONPATH="$PWD/ros2/geozigzag_gazebo${PYTHONPATH:+:$PYTHONPATH}"
python -m pytest -q tests ros2/geozigzag_gazebo/test
```

Two historical replay tests require external artifacts. Restore the recorded
bags and mission reference as described by the
[research release guide](docs/research_release.md#reproduce) and the
[Gazebo guide](ros2/geozigzag_gazebo/README.md). For a machine without those
assets, append
`-k 'not test_plan_only_entry_point_reproduces_the_attempt_019_reference and not test_real_wildboar2_test_bag_abstains_safely_and_generates_visualizations'`
to run the self-contained suite. Install `requirements-dem.txt` to exercise the optional
GeoTIFF test. Source-tree simulator unit tests do not require a live world.

With Studio running, use Node.js 20+ and the browser runner:

```bash
npm install --no-save playwright@1.50.1
npx playwright install chromium
STUDIO_URL='http://127.0.0.1:8788/web/index.html?terrain=off' \
node --test --test-concurrency=1 tests/browser/{planning-state,studio,phase2}.cjs
```

Add `ui-ux-editor.cjs` and `phase2-real.cjs` when the saved ROBUST runs,
the Straight web fixture, and the original Roundtrip 1 bag are available.
Those suites select the required paths and run IDs through Studio. To avoid
writing into archived data, put references under a separate development run
root and write new results there. Set `CHROME_PATH` to use an installed Chrome
or Chromium and `SCREENSHOT_DIR` to retain browser evidence.

## Reproduce existing experiments

- For recorded RGB-D data, follow the [field survey reference](docs/phase2/wildboar2_real_survey_pipeline.md).
  Use the argument paths and commit identifiers associated with the experiment,
  and write each replay to a new output directory.
- For simulated data, start with the [Gazebo guide](ros2/geozigzag_gazebo/README.md).
  Historical pilot reproduction also needs the matching robot overlays,
  specific recording, frozen mission reference and matching checksums.
- For measured replay performance, use the revisions, commands and input
  hashes in the [optimization evidence bundle](https://drive.google.com/drive/folders/1ZV0BqzcMGEs_3N_XhLK_KafdxxMv7AEH).

The [scientific archive](https://drive.google.com/drive/folders/1ZMjhb2hSwkPZD14-Yjgc2PQvbwNmgb6v)
contains measurements, figures, reference outputs and experiment records. The
[research release index](docs/research_release.md) maps milestones to Git tags
and archive folders. Raw recordings, local state, cache files, credentials and
generated runs belong outside Git.

## Branch workflow

`develop` is the permanent research branch and the starting point for new work.
`main` is the permanent stable Studio branch. Review and test an application
change on `develop`, then promote the selected application commit or patch to a
temporary integration branch based on `main`. Review the diff against `main`,
run the applicable Python and browser regression tests, verify any affected
survey replay, and merge the reviewed integration. Remove the temporary
branch after promotion. Apply the same review to shared contracts and their
tests. A full branch merge would restore research-only paths to `main`.
Preserve historical tags when promoting changes.
