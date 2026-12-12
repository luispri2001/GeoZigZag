# GeoZigZag Studio — Unified Planning Implementation Plan

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep the original map-based manual planner while making rosbag estimation another source for the same editable mission-planning workspace.

**Architecture:** Add a small browser-side state model for source-specific geometry, shared parameter records, and stale/current missions. Reuse Leaflet and the existing manual planner, then connect the Phase 2 acquisition/review flow to the same settings, generation, status, and export surface. Render Phase 2 `odom` data in the central local-metric canvas unless a documented geographic transform is present.

**Tech Stack:** Existing Python `unittest`, vanilla JavaScript, Leaflet, the local GeoZigZag HTTP API, existing Playwright MCP browser automation. No new dependency.

**Spec:** `docs/superpowers/specs/2026-12-10-unified-manual-automatic-planning-design.md`

## Global Constraints

- No changes to perception, odometry, geometric estimation, or planner algorithms.
- No physical robot access, teleoperation, or mission execution.
- No new dependency.
- No manually entered geographic anchor in this iteration. Until a separately designed, explicit transform exists, `odom` data stays in local-metric view and is never projected onto GPS map.
- Existing Phase 2 artifact schema and endpoint contract remain authoritative.
- Preserve existing manual map tools, planner validation, wall-clearance checks, Phase 2 parameter provenance, uncertainty, and execution-disabled behavior.
- Do not merge into `main` or push this branch.

## Review Focus

- Switching between manual and Phase 2 sources while a manual mission exists must not discard the manual field, waypoints, route, or exports. Pin this in Task 2 browser assertions.
- Editing Segment A parameters must not promote partial walls or enable its accepted-plan route. Pin this in Task 2 assertions using an abstained run fixture.
- Segment B edits must preserve its automatic estimate, uncertainty, provenance, confirmation, and `execution_authorized=false`; the regenerated result must remain plan-only. Pin this in Task 2 and Task 3 browser assertions.
- Phase 2 geometry without a documented transform must remain in `odom` local view and never be drawn on the GPS map. Pin this in Task 3 browser assertions.
- Invalid or missing manual geometry and out-of-range planner inputs must keep generation/export blocked with actionable status while leaving the field editable. Pin this in Task 2 browser assertions and existing planner API tests.

## File Structure

- Create `web/static/planning-state.js`: source buckets, parameter provenance/override records, and mission revision/staleness state; no DOM or planner algorithms.
- Modify `web/index.html`: retain the map and original controls, incorporate acquisition/review into the existing settings, and place the local metric canvas in the central visualization area.
- Modify `web/static/studio.js`: separate acquisition source from coverage/mission mode, preserve manual state across source changes, use shared generation/status lifecycle, and gate canvas/layers by coordinate frame.
- Modify `web/static/phase2-survey.js`: publish loaded geometry, trajectory, run status, and saved parameter records to the shared state; keep partial geometry and proposals visibly distinct.
- Modify `web/static/phase2-workflow.js`: use the shared editable parameter records, expose the Phase 2 generation handler to the common action, and preserve the original estimate on manual override/reset.
- Modify `web/static/studio.css`: map-centered responsive layout, compact source/configuration panels, local-canvas view, clear provenance and warning styles.
- Create `tests/browser/planning-state.cjs`: Node built-in assertions for the shared state model, runnable on the installed Node 12 without external packages.
- Extend `tests/browser/studio.cjs` and `tests/browser/phase2.cjs`: retain the existing manual/Phase 2 coverage and add unified-source, provenance, regeneration, frame-safety, and screenshot scenarios.
- Update `docs/phase2/web_workflow.md` and `README.md`: document unified acquisition, manual fallback, local-vs-geographic behavior, provenance/override reset, and current transform limitation.

---

### Task 1: Shared planning state

**Files:**
- Create: `web/static/planning-state.js`
- Modify: `web/index.html`
- Create: `tests/browser/planning-state.cjs`

**Interfaces:**
- Produce `window.GeoZigZagPlanningState` and CommonJS exports with `getState()`, `setActiveSource(source)`, `loadPhase2Run(runData)`, `updateParameter(source, name, update)`, `setManualGeometry(geometry, parameters)`, `setMission(source, mission)`, `markEdited(source)`, `resetPhase2Parameters()`, and `isMissionCurrent(source)`.
- Sources are exactly `manual` and `phase2`; frames are explicit strings such as `geo` and `odom`.
- `loadPhase2Run(runData)` stores the run ID, source frame, geometry, status, original `parameter_summary`, accepted candidate, experimental candidate, and current values without mutating input data.
- A parameter update stores the operator value/confirmation separately from the source record's original automatic estimate, uncertainty, source, and provenance.
- A mission is current only when its saved revision equals the active source revision.

- [ ] **Step 1: Write the failing state tests**

Add these cases in `tests/browser/planning-state.cjs` using Node's built-in `assert` only:

1. `loadPhase2RunPreservesOriginalEstimatesAndStatus`: load a parameter with `automatic_estimate: 1.02`, `automatic_uncertainty: 0.1`, `automatic_provenance: "detected"`, and run status `PLAN_READY_EXECUTION_DISABLED`; assert all values are retained and `execution_authorized` is false.
2. `manualOverrideDoesNotReplaceAutomaticEvidence`: update row spacing to `1.1` with `confirmed: true`; assert the current value and override change while the original estimate, uncertainty, and provenance remain unchanged.
3. `resetRestoresRunValuesWithoutChangingSourceOrGeometry`: after editing, reset; assert the selected run and geometry remain, saved parameter values and review status return, and the Phase 2 mission becomes stale/cleared.
4. `sourceSwitchPreservesIndependentManualAndPhase2State`: create a manual field and mission, load Phase 2, switch to manual and back; assert neither source's geometry/parameters are overwritten.
5. `parameterEditInvalidatesOnlyItsSourceMission`: mark both sources planned, edit one source, and assert only that source is stale.

- [ ] **Step 2: Run the tests and confirm they fail**

Run: `node tests/browser/planning-state.cjs`
Expected: FAIL because `web/static/planning-state.js` and its API do not exist.

- [ ] **Step 3: Implement the state model**

Implement the listed API in `web/static/planning-state.js` as a small UMD-style module so the browser receives `window.GeoZigZagPlanningState` and the Node test can `require()` it. Return defensive snapshots; never mutate the `runData` argument or saved parameter summary. Load the module before `phase2-survey.js`, `phase2-workflow.js`, and `studio.js` in `web/index.html`.

- [ ] **Step 4: Run the state tests**

Run: `node tests/browser/planning-state.cjs`
Expected: all five assertions pass.

- [ ] **Step 5: Commit the state model**

```bash
git add web/static/planning-state.js web/index.html tests/browser/planning-state.cjs
git commit -m "feat(web): add shared planning state"
```

### Task 2: Unified acquisition and mission controls

**Files:**
- Modify: `web/index.html`
- Modify: `web/static/studio.js`
- Modify: `web/static/phase2-survey.js`
- Modify: `web/static/phase2-workflow.js`
- Modify: `web/static/studio.css`
- Extend: `tests/browser/studio.cjs`
- Extend: `tests/browser/phase2.cjs`

**Interfaces:**
- Consumes `window.GeoZigZagPlanningState` from Task 1.
- Produce `window.GeoZigZagPhase2Workflow.generateMission()` as the common action's Phase 2 adapter.
- `appMode` remains only `coverage` or `mission`; acquisition source is `manual` or `phase2` and is stored separately.
- Existing `#generateBtn`, route status, and export surface remain the common mission controls. The Phase 2 adapter uses the existing `/api/phase2/plan` review contract; manual generation keeps the existing `/api/coverage` contract.

- [ ] **Step 1: Add failing browser cases**

Extend the browser scenarios with these test names and assertions:

1. `manualPlanningStaysAvailableWithoutRecording`: with no recording selected, create/use the field demo, set row spacing to `0.8`, generate a route, assert `#runState` is successful, waypoints are visible, and the existing CSV/YAML/ArduPilot/Plan JSON links are enabled.
2. `changingAcquisitionSourcePreservesManualMission`: generate the manual demo mission, open Phase 2 acquisition/review, return to manual, and assert the field and generated waypoint count remain unchanged.
3. `phase2ParameterEditRetainsEstimateAndMakesMissionPending`: load the accepted fixture, edit row spacing, assert the original estimate/provenance/uncertainty remain visible and Phase 2 exports are stale until regeneration.
4. `segmentAParameterCompletionDoesNotAcceptPartialGeometry`: load an abstained fixture with partial walls and an experimental proposal, edit missing values, and assert generation stays blocked with an accepted-geometry message.
5. `segmentBReplansAsPlanOnly`: load the accepted fixture, edit and confirm a value, generate, and assert the request includes all six `parameter_review` entries while the result remains `execution_authorized: false`.
6. `futureAcquisitionModesRemainDisabled`: assert Quick capture and Live survey remain visible but disabled.

- [ ] **Step 2: Run the browser assertions against the current UI and confirm the relevant new assertions fail**

Use the existing browser at `http://127.0.0.1:8011/web/index.html` with the Playwright browser automation. Run the new assertions one at a time; expected failures are the hidden map/separate mode, lost manual state, or unavailable shared action described above. Keep the existing backend and rosbag fixtures read-only.

- [ ] **Step 3: Integrate acquisition into the existing settings and common action**

In `web/index.html` and `studio.js`, replace the independent `Field survey` application switch with a compact acquisition source control inside `#planningSettings`. Keep Coverage and Mission route modes. Do not hide or destroy the Leaflet map/manual controls when opening acquisition or review. Preserve the existing manual form IDs and bindings. Move Phase 2 source/job/review/export controls into the same settings and mission-status surface. Wire `#generateBtn` to the active source: manual continues to call `generateRobotCoverage()`; Phase 2 calls the new public `GeoZigZagPhase2Workflow.generateMission()`.

- [ ] **Step 4: Connect source and parameter records**

In `phase2-survey.js` and `phase2-workflow.js`, load each immutable run through `loadPhase2Run(runData)`, edit the shared Phase 2 record through `updateParameter`, and keep `automatic_estimate`, `automatic_uncertainty`, `automatic_source`, `automatic_provenance`, and `validation_status` visible after corrections. Make Reset restore only the selected run's saved values/confirmations and clear its Phase 2 mission, preserving the selected run and the independent manual field/mission.

- [ ] **Step 5: Run browser assertions and inspect both source states**

Run the Task 2 browser assertions via the Playwright automation against the active app. Expected: all six cases pass; Segment A is still blocked, Segment B's request contains the six reviewed values, both future capture modes remain disabled, and the manual demo remains independent.

- [ ] **Step 6: Commit the unified controls**

```bash
git add web/index.html web/static/studio.js web/static/phase2-survey.js web/static/phase2-workflow.js web/static/studio.css tests/browser/studio.cjs tests/browser/phase2.cjs
git commit -m "feat(web): unify manual and rosbag planning controls"
```

### Task 3: Frame-aware central visualization and live mission state

**Files:**
- Modify: `web/index.html`
- Modify: `web/static/studio.js`
- Modify: `web/static/phase2-survey.js`
- Modify: `web/static/studio.css`
- Extend: `tests/browser/studio.cjs`
- Extend: `tests/browser/phase2.cjs`

**Interfaces:**
- Consumes the source/frame, geometry, revision, and mission records from `GeoZigZagPlanningState`.
- Geographic manual geometry uses the existing Leaflet `fieldLayer`, `resultLayer`, `missionLayer`, and base layers.
- Local Phase 2 geometry uses `#metricSvg` inside the same central visualization area and remains labelled `odom` metres.
- The visualizer may use a geographic transform only when a validated transform is defined by the current artifact contract; the current contract defines none.

- [ ] **Step 1: Add failing frame/layer browser cases**

Add these assertions:

1. `odomRunWithoutTransformShowsOnlyLocalCanvas`: load Segment A or B without a transform; assert local `odom` canvas is visible, GPS layers are hidden, and no geographic switch is offered.
2. `manualGeographicPlanUsesOriginalMapLayers`: configure the manual field, generate a route, and assert the Leaflet map contains the boundary, inner safety/working area when available, row paths, headland paths, waypoints, and a start marker/orientation.
3. `sourceAndParameterChangesMarkThePlanPending`: after either source has a plan, change a parameter; assert the stale mission cannot be exported as current until Generate completes.
4. `localTrajectoryAndPartialWallsStayInOdomFrame`: load Segment A; assert trajectory and partial walls render in local metres, the first measured odometry pose is marked with its recorded yaw when that record exists, and the partial badge remains abstained/unvalidated.

- [ ] **Step 2: Run the new browser assertions and confirm they fail on the current split workspace**

Use the Playwright browser automation on the actual app. Expected: map/local views are separate workspaces, the Phase 2 view is not central with the manual planner, and the shared stale-plan state is absent.

- [ ] **Step 3: Place both visualizations in the map-centered canvas**

In `web/index.html` and `studio.css`, make `#metricWorkspace` a co-located alternate canvas inside `#mapWorkspace`; preserve the existing Leaflet instance and its GPS/street layers. In `studio.js`, select the canvas from active geometry source/frame, not acquisition navigation. Do not toggle geographic controls for `odom` data.

- [ ] **Step 4: Render supported layers and gate cross-frame overlays**

Reuse Leaflet layers for geographic manual boundaries, row paths/centerlines, working polygon/headland safety area, mission waypoints, and start pose. Reuse the local renderer for Phase 2 walls, partial candidates, trajectory, lane/headland paths, anchor, measured initial odometry pose/orientation from `odometry_comparison.streams.primary_odom.raw_start_pose` when available, and mission. Show source/status/provenance distinctly. Since the backend contract has no `odom` to WGS84 transform field, keep Segment A/B strictly local; do not infer a transform from map center, search, or default coordinates.

- [ ] **Step 5: Invalidate and restore mission state through the common actions**

On edits, increment the active source revision and display a pending message; enable exports only for a mission generated against the current revision. On source changes, restore that source's field, parameters, mission, and visualizer without clearing the other source's state.

- [ ] **Step 6: Run the frame/layer assertions and capture the browser results**

Use the Playwright browser automation on the active app. Expected: all four cases pass; both manual geographic and Phase 2 local visualizations use the same central area; no unregistered geometry appears on the GPS map.

- [ ] **Step 7: Commit the visualization integration**

```bash
git add web/index.html web/static/studio.js web/static/phase2-survey.js web/static/studio.css tests/browser/studio.cjs tests/browser/phase2.cjs
git commit -m "feat(web): unify geographic and local mission visualization"
```

### Task 4: Documentation and full verification evidence

**Files:**
- Modify: `docs/phase2/web_workflow.md`
- Modify: `README.md`
- Add: `docs/superpowers/specs/2026-12-10-unified-manual-automatic-planning-design.md`
- Add: `docs/superpowers/plans/2026-12-10-unified-manual-automatic-planning.md`
- Add screenshots to the task output directory outside tracked source files.

**Interfaces:**
- Documents Task 2 source controls and Task 3 coordinate-frame behavior.
- Screenshots show one manual geographic planning workflow, Segment A partial/abstained review, and Segment B accepted plan-only review using the actual saved artifacts.

- [ ] **Step 1: Update user documentation**

Document manual-only planning, rosbag acquisition and review, shared mission controls, parameter provenance/overrides/reset, accepted-vs-abstained behavior, execution disabled, and why current Phase 2 runs remain in local `odom` view. Do not describe manual geographic anchoring as available.

- [ ] **Step 2: Run the shared-state tests**

Run: `node tests/browser/planning-state.cjs`
Expected: all five assertions pass on the installed Node 12 with built-in modules only.

- [ ] **Step 3: Run the Python regression suite**

Run: `make test` with loopback socket permission for the HTTP-server tests.
Expected: full suite exits zero; record test count and skips. The project baseline attempted 296 tests and its only four errors were sandbox-denied loopback binds, so run with the required test-network permission. The existing real-bag test reads its DB3 in read-only mode and writes output to a temporary directory.

- [ ] **Step 4: Run the manual and automatic browser scenarios**

Use the actual app and Playwright browser automation to complete the manual generation/export flow, then load the real Segment A and B artifacts, correct a parameter, regenerate Segment B, and inspect pending/export states. Expected: no page errors, A remains abstained, B remains plan-only, and manual map planning still works with no bag selected.

- [ ] **Step 5: Save requested screenshots and verify the branch**

Save screenshots as local output artifacts for the manual workflow and the actual Segment A/B views. Avoid adding screenshots with unapproved private geographic coordinates to Git history. Run `git diff --check`, `make test`, the state test, and browser assertions; inspect `git status` and the complete diff.

- [ ] **Step 6: Commit documentation**

```bash
git add README.md docs/phase2/web_workflow.md docs/superpowers/specs/2026-12-10-unified-manual-automatic-planning-design.md docs/superpowers/plans/2026-12-10-unified-manual-automatic-planning.md
git commit -m "docs(web): document unified mission planning"
```

Before each commit, verify `git config user.name` and `git config user.email` match **Luis Prieto López** and the verified `luispri2001` account. Preserve the existing commits; do not push or merge.
