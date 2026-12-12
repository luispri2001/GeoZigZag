# GeoZigZag Studio — Unified Manual and Automatic Planning Design

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

## Intent

GeoZigZag Studio must retain the original map-centered manual planner while making Phase 2 rosbag estimation another source of field parameters in the same planning workspace. Operators need to define a field and plan without a rosbag, review and correct automatic estimates, and regenerate a mission without leaving the shared planning interface.

The current branch still contains the original Leaflet map and its manual planning controls. However, `setMode("survey")` hides both the Leaflet map and route controls, shows a separate local-metric SVG, and presents Phase 2's six-parameter review in a distinct survey workflow. The automatic and manual paths therefore behave like separate applications. This design joins their controls and lifecycle without replacing the existing planner or the Phase 2 backend contract.

## Goals

- Keep the original geographic map, field-definition tools, manual parameters, waypoint editor, route visualization, and export formats usable without a rosbag or robot.
- Present manual configuration and rosbag import as acquisition choices inside one mission-planning workspace.
- Feed automatic estimates into the same editable planning configuration used to create and regenerate a mission.
- Preserve each automatic estimate, uncertainty, source, provenance, confirmation state, and any operator override.
- Keep the planner's validation and clearance gates authoritative. Do not create an accepted plan from abstained geometry by weakening those gates.
- Keep a large central visualization. Render geographic data on the existing Leaflet map only when the data has a valid geographic reference; otherwise show a local-metric view in the same central workspace.
- Retain the disabled Quick capture and Live survey choices as future acquisition modes.

## Non-goals and constraints

- No changes to perception, odometry, geometric estimation, or planner algorithms.
- No physical robot access, teleoperation, or mission execution.
- No new dependency.
- No manually entered geographic anchor in this iteration. Until a separately designed, explicit transform exists, `odom` data stays in the local-metric view and is never projected onto the GPS map.
- No backend API or saved artifact schema change unless implementation reveals an unavoidable contract gap; any such gap must be reviewed before changing the contract.

## Approaches considered

### A. Reuse the existing planner shell and converge both sources in its planning state — selected

Keep the Leaflet map, its layers, current manual field editor, mission editor, and exports. Integrate the Phase 2 acquisition, saved-run selection, parameter review, and job status into the same compact settings area. Represent the active field, coordinate frame, shared planner values, parameter provenance, and mission in one UI state. The map/local canvas is selected by the coordinate data actually available, not by a separate application mode.

This approach follows the request to reuse the original implementation, minimizes regressions, and lets the existing geographic and local-metric planner adapters continue to enforce their current safety checks.

### B. Replace both screens with a new planning shell

Build a new UI and migrate every existing Leaflet/manual behavior into it. This could produce a cleaner component boundary, but duplicates or rewrites stable map code, increases regression risk, and adds unnecessary implementation scope.

### C. Keep separate geographic and survey workspaces, synchronize values between them

Retain the current workspace switch and mirror selected parameter values. This leaves two canvases and two planning lifecycles, risks stale or ambiguous values, and does not satisfy the unified-planner requirement.

Approach A is selected by the requirements: preserve and reuse the original planner, converge its configuration with automatic estimates, and keep coordinate-frame-specific rendering explicit.

## User experience and behavior

1. The existing planning workspace remains the primary application surface, with the original map/local visualization occupying the large central area and compact configuration controls alongside it.
2. The operator can choose **Manual configuration** or **Import rosbag** as ways to provide field information. Manual configuration remains complete without selecting a recording. Rosbag import, validation, processing, saved-run selection, Quick capture (disabled), and Live survey (disabled) remain available in the same settings flow.
3. Manual field shape, row parameters, robot configuration, mission controls, and exports remain connected to the existing manual planner. Existing values and route layers must not be discarded merely by opening or closing acquisition/review controls.
4. Selecting a Phase 2 run loads its immutable artifact values into the shared planning state. The parameter editor presents the current value beside the original automatic estimate, uncertainty, source, provenance, and validation status. Operator edits become manual overrides while the original estimate remains available; reset restores the saved values.
5. Editing a planning value marks the active mission as pending and updates the visualization/status immediately. Mission regeneration uses the existing planner adapter appropriate to the active geometry and coordinate frame. Export remains disabled or clearly marked stale until the current configuration has a valid plan.
6. Accepted runs and abstained runs retain distinct states. An abstained run such as Segment A can expose partial geometry and allow values to be reviewed or corrected, but its proposal cannot bypass the accepted-geometry gate. The UI explains what additional accepted or manually defined field geometry is needed before planning can proceed.
7. A valid geographic field or explicit geographic transform uses the existing Leaflet map and layers. `odom`-only runs without such a transform use the local metric visualization in the same central workspace. A view switch is offered only when the same geometry can be represented in both frames. No default map center, user search result, or field location is treated as a transform for local data.
8. Geographic and local visualizations should use the existing visual concepts and layer roles: boundary, crop walls/rows, row centerlines, survey trajectory, start pose/orientation, headland/safety area, mission, and waypoints. Only layers supported by the active frame and artifact are shown. Existing map base-layer controls and map interactions remain intact in geographic mode.
9. Provenance detail and diagnostics remain available in concise, collapsible sections with short labels and contextual help. Blocking conditions use actionable messages.

## State and integration boundary

The shared planning state must identify the active source (`manual` or `phase2`), geometry payload, frame (`geo` or local `odom`), coordinate-reference evidence, common planner parameters, parameter records, current mission, and whether the mission matches the current parameter revision. A value record keeps the saved/final value, original automatic estimate, uncertainty, source, provenance, validation/confirmation state, and optional manual override separately. Manual geography and Phase 2's local `odom` run remain distinct geometry records; choosing or reviewing one must not overwrite the other. The operator can switch the active source and recover the prior source's values and mission.

The manual geographic adapter continues to call the existing geographic coverage path with map-defined field geometry and existing robot settings. The Phase 2 adapter continues to load immutable saved runs and call `/api/phase2/plan` with the reviewed values. Both adapters use the same visible parameter editor, generation/status controls, stale-plan behavior, and exports while preserving frame-specific values and planner-validation rules. No adapter converts `odom` coordinates to WGS84 without a valid supplied transform.

The existing Phase 2 contract currently declares `gnss_used: false` and local `odom` geometry; it does not define an odom-to-WGS84 transform field or validation rule. Therefore current Phase 2 runs remain local-only. If a Phase 2 run abstained for geometry (as Segment A does), filling or confirming parameter values alone does not accept its wall candidates. Keep the existing backend gate and explain that mission planning requires an accepted run geometry. An operator-defined manual field is a separate, complete field definition in its own frame; do not silently combine it with the abstained candidate walls. The selected run and its partial evidence remain inspectable.

“Reset to saved values” restores the selected Phase 2 artifact's saved parameter values and original review/confirmation state and clears any Phase 2 mission generated from the edits. It does not change the selected run, replace field geometry, or discard the separately saved manual planning configuration.

The existing Phase 2 artifact schema and endpoint contract remain authoritative. Changes to `web/index.html`, `web/static/studio.js`, `web/static/phase2-survey.js`, `web/static/phase2-workflow.js`, and `web/static/studio.css` should be small and coordinated. Existing browser tests should be extended to cover the unified workspace, not replaced with a parallel mock implementation.

## Acceptance criteria

- A user can draw/configure a field, enter planning values, generate a mission, edit waypoints, view it on the geographic map, and export it without selecting a rosbag.
- The Phase 2 recording and processing flow remains functional in the same workspace; future capture modes remain visible and disabled.
- Loading an automatic result populates the shared editable values and retains original estimates, provenance, uncertainty, and any operator overrides.
- Changing a parameter invalidates the displayed mission/export until regeneration. Regenerating uses existing validation and clearance gates.
- Segment A remains visibly partial/abstained with its experimental proposal marked unvalidated; parameter edits and confirmation do not accept its candidate walls or bypass the planning gate.
- Segment B remains visibly accepted for planning while execution stays disabled.
- In the absence of a valid transform, neither Segment A nor Segment B geometry, trajectory, or mission is drawn on the geographic basemap; the local metric view shows available layers with `odom` labels.
- When a valid transform is supplied by a documented artifact contract, geographic layers appear on Leaflet and a local/geographic view switch is available. The current contract does not define such a transform, so the existing A/B artifacts remain local-only and this automatic overlay path is reported as unavailable; no transform is inferred or fabricated.
- Phase 1 geographic planning and Phase 2 API, review, abstention, and execution-disabled behavior pass their relevant regression tests.
- Browser automation captures the complete manual and automatic workflows and verifies their visible state.

## Risks and open implementation decisions

- The manual planner and Phase 2 review currently use different parameter representations and planner endpoints. The implementation must share the visible parameter editor and mission lifecycle without changing the meanings or units of frame-specific values.
- Segment A has partial walls but no accepted geometry. Preserve the server gate; do not treat manually confirming parameter values as acceptance of the geometry itself. If the operator needs a complete mission, they can define a separate manual field using the original manual planner.
- The current default geographic map center and field rectangle include coordinates. They may seed the existing manual geographic workflow only; they must never georeference a local Phase 2 run.
- If current artifacts do not contain a valid odom-to-geographic transform, that limitation must be stated in documentation and screenshots. Manual geographic anchoring is deferred.
