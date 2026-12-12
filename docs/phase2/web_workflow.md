# Studio field survey workflow

Install the [optional ROS runtime](../../README.md#optional-ros-2-runtime-for-reconstruction)
to process new recordings. From the repository root, with the survey environment active:

```bash
export GEOZIGZAG_BAG_ROOT=/absolute/path/to/recordings
bash scripts/run_research_studio.sh
```

Open [Studio on localhost](http://127.0.0.1:8788/) and select **Coverage**.
The launcher binds to loopback. Stable Studio uses closed recordings and
existing survey artifacts.

| Setting | Purpose |
|---|---|
| `GEOZIGZAG_BAG_ROOT` | Allowlisted server directory containing recording folders |
| `GEOZIGZAG_STATE_ROOT` | Parent of `runs/` and `jobs/` and defaults to `research-release` under the Phase 2 data root |
| `GEOZIGZAG_PHASE2_ROOT` | Data root and defaults to `${XDG_DATA_HOME:-$HOME/.local/share}/geozigzag/phase2` |
| `GEOZIGZAG_PORT` | Loopback port and defaults to 8788 |
| `GEOZIGZAG_PYTHON` | Python executable and defaults to `python3` from the active environment |

The module takes repeated `--phase2-bag-root` arguments and can be pointed to a
saved run collection using `--phase2-runs-dir`. New web replays are placed under
that directory in `browser-imports/`, so choose a writable location for new jobs.

## Rosbag import and processing

1. Choose a bag that is already stored under an allowed server root. The
   browser receives an opaque `recording_id`, not the server path, and displays
   the recording name, duration, size, message count, topics and inferred sensor
   types.
2. Select **Validate recording**. Validation reads `metadata.yaml` and runs
   SQLite `quick_check` and message-count checks in read-only mode. An invalid
   recording stays blocked from processing.
3. Optionally select **Also create an experimental proposal using assumed
   parameters**, then start processing. The job manager launches the existing
   `geozigzag.phase2_pipeline` with the allowlisted `wildboar2_survey` config,
   an argument list, and `shell=False`. Each job gets a unique output folder at
   `<phase2-runs-dir>/browser-imports/job_<job_id>`.
4. The job continues if the browser refreshes or closes. On reopening the
   Coverage workspace, the UI recovers active jobs from the server. It
   reports the actual stage, elapsed time, bounded log tail and errors; it does
   not synthesize a percentage. Cancellation requests a graceful interrupt and
   retains partial artifacts. If the web server restarts during a job, its
   persisted status becomes `INTERRUPTED` for operator inspection.
5. To reopen completed data, expand **Previously processed experiments** and
   select a run. This reads the existing artifacts and does not start the
   pipeline again.

The current UI processes the recording as catalogued. Segment/time-window
selection still belongs to the existing pipeline CLI (`--time-window-ns`);
the UI does not create bag copies or rewrite original recordings.

## Parameter review and planning

The review shows all six mandatory parameters: `row_direction_deg`,
`row_spacing_m`, `lane_count`, `row_length_m`, `row_anchor_xy_odom_m`, and
`headland_m`. Each row shows the saved value, automatic estimate (when present),
source, uncertainty, provenance, units, coordinate frame, and any assumption
rationale. Missing values remain blank. Operators can edit each scalar and
both lane-anchor coordinates; the saved run summary remains unchanged.

Planning is available after every mandatory value is populated and reviewed.
Changed values, assumed/missing values, and estimates that have not passed the
backend automatic-acceptance gate require an explicit confirmation. A blocked
request identifies the values that still need correction or confirmation. The
server validates the review against the immutable run summary, makes a planning
copy of the geometry, and calls the existing planner. Existing clearance
checks and abstention statuses remain in force. A reviewed grid spacing is
checked alongside measured gaps. Direction edits reproject wall positions onto
the revised axes. Fragmented coverage retains its original direction unless
the operator defines a separate manual field.

Partial geometry remains useful when the automatic planner abstains. The canvas
can show observed RGB-D points, odometry trajectory, partial wall candidates,
inferred lanes, and any separate experimental proposal. Experimental proposals
remain labeled **UNVALIDATED EXPERIMENTAL** with their assumption count. An
accepted mission is labeled **ACCEPTED PLANNING RESULT · EXECUTION DISABLED**.

## Coordinate and safety contract

A run with a valid GNSS reference and `local_enu` geometry overlays the
reconstructed rows, inferred or observed endpoints, supported extent, survey
trajectory, obstacles and route on the main map. The working polygon marks the
planner's safety inset. A run without valid georeferencing uses the central
metric canvas. JSON preserves the local metric frame and carries WGS84 outputs
when available. CSV uses WGS84 degrees for geographic waypoints and metric
columns for local waypoints. The export sets `execution_authorized: false`.

Backend confirmation items remain visible until the operator explicitly
acknowledges them for the plan. Review keeps the original parameter value,
provenance and uncertainty in the exported evidence. Turning space and inferred
endpoints still require physical verification. The plans remain offline.

## API additions

The local JSON import accepts a reconstructed field for offline planning after
explicit review. The standalone request sends `local_geometry_confirmed: true`
and exports the operator acknowledgement with the offline plan. Geographic
metadata in a standalone local upload is ignored.

The UI uses these web acquisition routes:

- `GET /api/phase2/recordings` and `POST /api/phase2/recordings/validate` for
  server-rooted, read-only catalog and integrity checks.
- `GET /api/phase2/jobs`, `GET /api/phase2/jobs/<job_id>`,
  `POST /api/phase2/jobs`, and `POST /api/phase2/jobs/<job_id>/cancel` for
  persistent processing jobs.
- Existing `GET /api/phase2/runs`, `GET /api/phase2/runs/<run_id>`, asset routes,
  and `POST /api/phase2/plan` for prior-run review and planning.
- `parameter_review` on `/api/phase2/plan` for six-value validation,
  confirmation, and planning-copy adaptation. The optional `confirmations` object records explicit acknowledgements of non-scalar items such as `row_endpoints`.

## Command-line replay

Run from the root using the survey environment. The output path must be new.

```bash
python -m geozigzag.phase2_pipeline --config configs/phase2_wildboar2_survey.json \
  --bag /absolute/path/to/recording --out /absolute/path/to/new-run --gnss-mode auto
```

Use `--gnss-mode disable` to reconstruct in local metric coordinates. Inspect
the [survey profile](../../configs/phase2_wildboar2_survey.json) for input names
and synchronization tolerances. The [planning contract](contracts/planner.md)
describes the separate coverage API and its geometry conventions.
