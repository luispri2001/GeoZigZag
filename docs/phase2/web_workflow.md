# Phase 2 Web Workflow

## Start the release candidate

The unified planner runs manual geographic planning and Phase 2 rosbag review
in the same workspace. The backend is pinned to
`93347f74bbfedc5b770944182ab45bb0ca88b1d4`
(`phase2-wildboar2-robust-estimation-2026-12-10`).

Run from the root of `phase2/release-candidate` on the operator computer.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93
phase2="$HOME/.local/share/geozigzag/phase2"
mkdir -p "$phase2/web_release_candidate"
python3 -m geozigzag.web_server \
  --host 127.0.0.1 --port 8786 --no-auto-port \
  --phase2-bag-root "$phase2/rosbags/wildboar2" \
  --phase2-runs-dir "$phase2/artifacts" \
  --phase2-jobs-dir "$phase2/web_release_candidate"
```

Open [GeoZigZag Studio](http://127.0.0.1:8786/web/index.html).
The job manager adds fresh runs under `artifacts/browser-imports` and keeps job
metadata under the selected job directory. Existing run folders are read in
place. For a test with no DEM or Cadastre requests, add
`--no-dem --no-catastro` and use the query string `?terrain=off`.
The Leaflet assets and basemap use existing external providers.

### Manual acceptance check

1. Choose **Manual configuration**. Draw a field or load the coverage demo.
   Change row spacing, generate the route, and export a plan. The manual
   mission tools remain available in the **Mission route** tab.
2. Choose **Import rosbag**. Validate Roundtrip 1 (`125159`) and start
   processing. Refresh while it runs and check that the stage and elapsed time
   resume. The completed run should show the EKF selection, three walls, two
   lanes, and the 71-waypoint proposal on the geographic map.
3. Review the inferred row ends on the map. Edit or confirm headland clearance
   using independently available information. Click **Generate mission** and
   export JSON and CSV. JSON retains the metric frame and the WGS84 positions.
   Geographic CSV labels its coordinates WGS84. Both are offline exports.
4. Load the Roundtrip 1 `local_only` run and confirm the local metric display.
   Open Full 2 and confirm the localization abstention and blocked generation.
   Switch to **Manual configuration** and confirm the manual field and route are
   still available.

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
   Field survey workspace, the UI recovers active jobs from the server. It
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

The UI uses the [backend handoff contract](contracts/WEB_UI_BACKEND_HANDOFF.md) and these web acquisition routes:

- `GET /api/phase2/recordings` and `POST /api/phase2/recordings/validate` for
  server-rooted, read-only catalog and integrity checks.
- `GET /api/phase2/jobs`, `GET /api/phase2/jobs/<job_id>`,
  `POST /api/phase2/jobs`, and `POST /api/phase2/jobs/<job_id>/cancel` for
  persistent processing jobs.
- Existing `GET /api/phase2/runs`, `GET /api/phase2/runs/<run_id>`, asset routes,
  and `POST /api/phase2/plan` for prior-run review and planning.
- `parameter_review` on `/api/phase2/plan` for six-value validation,
  confirmation, and planning-copy adaptation. The optional `confirmations` object records explicit acknowledgements of non-scalar items such as `row_endpoints`.

No perception, odometry, wall association, geometric estimation, or planner
algorithm was changed for this frontend integration.

## Historical Segment A and B review

The following existing artifacts were loaded through the browser against the
stable baseline. Their source bags and run folders were read only; neither bag
was reprocessed for this review.

| Segment | Existing result | Browser review |
|---|---|---|
| `segment_a_pre_spin_0_116s_wall_assoc_fix` | `ABSTAINED_SPACING_INCONSISTENT`; 7 wall candidates and 6 irregular navigable gaps; experimental proposal with 3 assumptions (101 waypoints, 33.42 m, minimum clearance 0.400 m) | Partial geometry and proposal are visible. The proposal is explicitly unvalidated; the automatic planner remains abstained. |
| `segment_b_post_restart_174_211s_wall_assoc_fix` | `PLAN_READY_EXECUTION_DISABLED`; 2 walls, 1 navigable lane; accepted route with 25 waypoints, 11.68 m and minimum clearance 0.513 m | Accepted route is visible with execution disabled; the separate experimental alternative can also be inspected. Replanning returned `PLANNED` with GNSS and execution authorization false. |

These are real experimental artifacts, not simulated measurements. Screenshots
are in [`screenshots/phase2-survey-web/`](screenshots/phase2-survey-web/).
`segment-a.png` and `segment-b.png` show the real run data. Filenames ending in
`-fixture.png` are captured by deterministic browser tests with mocked API
responses; they document loading, processing, review, and export states.

## Tests and screenshots

The Python integration tests cover the recording catalog, read-only validation,
job lifecycle/API, parameter review, and existing server/planner contracts:

```bash
python3 -m pytest \
  tests/test_phase2_recordings.py \
  tests/test_phase2_jobs.py \
  tests/test_phase2_local_planner_web.py \
  tests/test_phase2_contract.py \
  tests/test_web_server.py -q
```

Browser tests need Node.js 18 or newer, Playwright, and a Chrome/Chromium
executable. Set `NODE_PATH` and `CHROME_PATH` to the local installations if they
are not discoverable by Node/Playwright:

```bash
STUDIO_URL=http://127.0.0.1:8000/web/index.html \
CHROME_PATH=/usr/bin/google-chrome \
node --test tests/browser/phase2.cjs

STUDIO_URL=http://127.0.0.1:8000/web/index.html \
CHROME_PATH=/usr/bin/google-chrome \
node --test tests/browser/studio.cjs
```

The opt-in `tests/browser/phase2-real.cjs` suite reads the ROBUST artifacts and starts a fresh offline Roundtrip 1 reconstruction through the web UI.

The Phase 1 browser suite covers both geographic modes at 1440, 1024, 768, 390,
and 320 px widths. Screenshot capture can be enabled by setting
`SCREENSHOT_DIR` to a directory under `docs/phase2/screenshots/phase2-survey-web/`.

## Integrating backend estimator changes

Start integration from the consolidated `phase2/reusable-pipeline` baseline and
carry the isolated `phase2/survey-web` frontend/integration changes forward.
Preserve the run, parameter-summary, asset, and route field names in the handoff
contract. Additive backend fields are safe for the UI; changes to mandatory
parameter meanings, units, provenance, automatic-acceptance status, or abstention
semantics need a coordinated contract update. Keep estimator and planner
algorithm changes in the backend workstream, then rerun the documented API,
browser, and real-artifact reviews against the combined branch.
