# GeoZigZag Studio Phase 2 Web Workflow Design

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

Date: 2026-12-10
Archived integration: `archive/phase2/survey-web`
Baseline: `ed2dd2d82c1c9c0c5abdae38f0f3a692e11afbe6` (tag `phase2-wildboar2-experimental-baseline-2026-12-10`)

## Intent

Make the existing GeoZigZag Studio usable end to end for an operator who selects a server-side ROS 2 bag, processes it, reviews estimated geometry, completes and confirms missing values, generates a local-metric mission, and exports it from the browser. Preserve geographic coverage planning as the Phase 1 workspace.

## What exists and constraints

- The current application is a dependency-light Python `http.server` with a Leaflet Phase 1 map and an early Phase 2 run/replan view.
- Phase 2 already discovers artifacts, serves reports and images, and calls the existing `plan_mission_from_geometry` planner. It does not expose a recording catalog or background processing jobs.
- The handoff contract defines local XY coordinates in `odom` metres and six mandatory planning values: row direction, row spacing, lane count, row length, lane anchor, and headland.
- The run artifact is immutable input to review. Manual values belong to the operator's plan draft; preserve the automatic estimate and its provenance separately.
- Keep Phase 1 behavior and public endpoints compatible. Do not edit perception, odometry, geometry-estimation, or planning algorithms, access a physical robot, or add execution controls.
- Use only recordings under configured server-side roots. Never accept a client filesystem path or shell fragment. Allocate unique artifact directories.

## Goals

- Separate geographic Phase 1 planning from Phase 2 local-metric field survey in the product navigation.
- Provide an accessible desktop-first workflow with explicit recording, processing, review, planning, and export stages.
- Make the current run's parameters and uncertainty legible, with editable values and explicit confirmation of inferred or assumed mandatory values.
- Process recordings in a server-side job that survives browser refresh/closure, exposes real status and errors, and can be cancelled safely.
- Recover prior runs and show existing Segment A/B evaluations without recomputing them.
- Keep the acquisition architecture ready for future stationary multisensor capture and manual driving capture, represented by disabled placeholders only.

## Non-goals

- Reconstruct the full field or alter perception/odometry/estimation/planner algorithms.
- Add ROS acquisition, robot control, GNSS, fabricated WGS84 output, or Phase 3 execution.
- Transfer multi-gigabyte recordings through the browser.
- Introduce a frontend framework, a database server, or a new job-queue dependency.

## Anti-goals

- Do not merge Phase 1 and Phase 2 coordinate systems or controls into a single overloaded panel.
- Do not turn an inferred or assumed estimate into a confirmed value without an operator action.
- Do not claim a percentage when the pipeline does not report measurable progress.
- Do not overwrite source bags, existing run artifacts, or saved automatic estimates.
- Do not label a generated route as authorization to execute it.

## Approaches

1. **Keep one combined map and add more panels.** This makes the smallest structural edit, but mixes GNSS geographic planning with local `odom` survey data and extends an already dense settings rail. Rejected because it conflicts with the requested separation and hierarchy.
2. **Add separate Phase 1 and Phase 2 workspaces in the existing Studio.** Preserve Phase 1 controls and map, give Phase 2 a dedicated acquisition/review/mission layout and local-metric canvas, and share common header, spacing, and component styles. Selected because it separates coordinate systems while preserving existing behavior and avoiding a framework migration.
3. **Run jobs in an external queue service.** This provides durable distributed job scheduling, but adds deployment and maintenance dependencies beyond the single-server application. Rejected for this scope.

For job execution, use an isolated Python integration module behind the existing HTTP server. The server validates a recording ID against configured roots, starts the existing pipeline with an argument list (never a shell), tracks the child process independently of the browser request, records progress/log tail, and supports status polling and safe cancellation. Store only run metadata and logs; the pipeline remains the owner of experiment artifacts.

## Product and workflow design

- Top navigation offers **Geographic planning** (Phase 1) and **Field survey** (Phase 2). Phase 1 keeps its current coverage and mission sub-modes.
- Phase 2 uses a visible step sequence: **Recording → Processing → Parameters → Mission → Export**.
- Recording offers **Import rosbag** as the only enabled mode. **Quick multisensor capture** and **Live manual survey** appear as clearly disabled future options with short explanations.
- A server-backed recording catalog shows bag name, size, duration, available topics/sensors, and integrity state. A server-owned opaque ID is the only selection value.
- Processing runs asynchronously on the server. A job ID is discoverable after page reload; stage progress is shown only when supported by pipeline output/artifacts. Elapsed time and actionable errors remain visible. Cancellation signals the pipeline and does not remove partial evidence.
- Selecting a previously processed run loads it directly. Matching a recording to an existing run is read-only and never reruns or overwrites it.
- Parameter review uses the backend `parameter_summary` and contract units/frames. Each parameter shows the automatic estimate, final draft value, provenance, uncertainty/evidence when present, and confirmation state. Editable mandatory values include `row_direction_deg`, `row_spacing_m`, `lane_count`, `row_length_m`, `row_anchor_xy_odom_m`, and `headland_m`. Robot/safety settings are editable advanced values.
- `detected`, `configured`, and `manual` values may be accepted as appropriate; inferred and assumed mandatory values require explicit operator confirmation or correction. Missing values remain blank. The UI never substitutes defaults for missing mandatory geometry.
- Parameter-review requests contain only `{parameters: {<name>: {value, confirmed}}}`. The server derives automatic estimate, uncertainty, source and provenance from the selected run's immutable `parameter_summary`; clients cannot relabel a weak estimate as detected. Assumed/missing values always need confirmation; detected/inferred values below automatic acceptance need confirmation; values passed by the backend acceptance gate and configured defaults are accepted. Editing or confirming a value sets final provenance to `manual` while preserving the original estimate/provenance.
- Mission generation remains disabled until all six mandatory values are finite, in range, and confirmed. The review adapter applies the accepted values to a planning copy and calls the existing planner. Original artifacts and automatic estimates remain unchanged. Validation abstentions remain visible.
- The local canvas shows available walls/rows, lane centers, anchor, trajectory, headlands, and route/waypoints. An experimental proposal is explicitly marked unvalidated when assumptions remain.
- Export uses local-metric JSON and tabular forms with units/frame metadata; it never manufactures latitude/longitude. Preserve existing Phase 1 exports.

## Backend/API extensions

Additive routes behind the current server:

- `GET /api/phase2/recordings`: list safe recording summaries from allowlisted roots.
- `POST /api/phase2/recordings/validate`: validate a selected recording ID and return metadata/storage integrity results.
- `GET /api/phase2/jobs` and `GET /api/phase2/jobs/<job_id>`: recover job state, logs, elapsed time, progress stage, and resulting `run_id`.
- `POST /api/phase2/jobs`: start a run from a recording ID and allowlisted pipeline configuration/options.
- `POST /api/phase2/jobs/<job_id>/cancel`: request graceful cancellation of an active pipeline.
- Extend `POST /api/phase2/plan` additively to accept a validated `parameter_review` payload and return the validated review/provenance alongside the current planner response. Existing callers and payloads continue to work.

Configure allowed bag roots and artifact root on the web server; default the bag root to the existing `~/.local/share/geozigzag/phase2/rosbags` store and keep explicit root configuration available for deployments. Resolve symlinks, enforce path containment, reject ambiguous IDs and malformed requests, and use unique timestamp/UUID output paths. Restrict pipeline config selection to known server-side configs.

## Validation and evidence

- Unit/integration coverage for catalog containment, metadata parsing, bag integrity, start/status/cancel, path traversal and argument injection, unique outputs, recovery, parameter provenance/confirmation gates, and legacy API behavior.
- Browser verification for Phase 1 coverage and mission routes, Phase 2 import/job/reload/recovery/parameter review/planning/validation/export, and disabled future modes.
- Exercise real Segment A and Segment B artifacts by loading and reviewing them without recomputation; use controlled small fixtures for job lifecycle and failure paths. Do not claim a full multi-gigabyte pipeline run unless it is actually completed.
- Capture screenshots of Phase 1 and the Phase 2 workflow stages at desktop size.

## Builder decisions

- Keep the existing Python server, vanilla JavaScript, and Leaflet. Add no frontend framework.
- Use server-side configured roots and opaque recording IDs rather than browser uploads.
- Let the pipeline produce immutable outputs; persist only job state/logs separately.
- Do not expose physical execution actions in the interface.
