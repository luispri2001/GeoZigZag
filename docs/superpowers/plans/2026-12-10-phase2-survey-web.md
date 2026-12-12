# GeoZigZag Studio Phase 2 Web Workflow Implementation Plan

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Deliver a browser-only Phase 2 rosbag-to-mission workflow in GeoZigZag Studio while preserving Phase 1 geographic planning.

**Architecture:** Add a Python server-side recording catalog and asynchronous job manager around the existing Phase 2 pipeline. Extend the Phase 2 API with a validated parameter-review adapter, then build separate Phase 1/Phase 2 workspaces in the existing vanilla JavaScript app.

**Tech Stack:** Python 3 standard library, existing Phase 2 pipeline/planner, `http.server`, vanilla JavaScript, Leaflet, existing Playwright browser harness.

**Spec:** `docs/superpowers/specs/2026-12-10-phase2-survey-web-design.md`

## Global Constraints

- Preserve existing Phase 1 behavior and public API contracts.
- Keep all Phase 2 planning in local `odom` XY metres; never fabricate GNSS/WGS84.
- Use only configured server-side bag roots and fixed server-side pipeline configurations.
- Never accept client paths or shell command fragments; launch the pipeline with an argument list and `shell=False`.
- Never overwrite original bags, run artifacts, or automatic estimates.
- Do not modify perception, odometry, estimation, or planner algorithms; do not expose physical execution controls.
- Add no framework or dependency unless a verified runtime need requires it.

## Review Focus

- **Symlinks and traversal in recording IDs:** add containment and ID rejection cases to `test_recording_catalog_is_rooted_and_rejects_traversal` in Task 1.
- **Large or malformed metadata and corrupt SQLite bags:** pin invalid/incomplete recording states in `test_rosbag_validation_reports_metadata_and_storage_failures` in Task 1.
- **Concurrent/repeated job requests and cancellation races:** cover duplicate submissions, unique output directories, status persistence across API reads, and cancellation in `test_job_manager_lifecycle_and_safe_output` in Task 2.
- **Automatic estimates that are below acceptance gates:** ensure a numerically complete inferred/assumed value cannot bypass confirmation in `test_parameter_review_requires_confirmation_and_preserves_estimate` in Task 3.
- **Legacy Phase 1 and responsive browser behavior:** retain the current coverage/mission browser checks and add Phase 2 interaction checks at desktop/mobile sizes in Task 5.

---

### Task 1: Server-side rosbag catalog and validation

**Files:**
- Create: `geozigzag/phase2_recordings.py`
- Modify: `geozigzag/web_server.py`
- Test: `tests/test_phase2_recordings.py`
- Test: `tests/test_web_server.py`

**Interfaces:**
- `discover_recordings(roots: Sequence[Path]) -> list[dict[str, Any]]` returns opaque `recording_id`, display name, size, duration, storage ID, topic/sensor summaries, and a lightweight metadata state; it never returns a server path.
- `resolve_recording(roots: Sequence[Path], recording_id: str) -> Path` resolves only an ID returned from configured roots, with symlinks and path traversal rejected.
- `validate_recording(path: Path) -> dict[str, Any]` checks rosbag metadata and SQLite storage integrity without modifying the bag.
- Web-server config accepts repeatable `--phase2-bag-root`; default is `~/.local/share/geozigzag/phase2/rosbags`.
- `GET /api/phase2/recordings` lists the catalog; `POST /api/phase2/recordings/validate` accepts only `{recording_id}`.

- [ ] **Step 1: Write failing catalog and validation tests.** Cover a valid two-topic fixture, malformed/missing metadata, SQLite `quick_check` failure, symlink escape, and traversal/unknown IDs.
- [ ] **Step 2: Run the focused tests and confirm they fail** because the catalog module/routes do not exist.
- [ ] **Step 3: Implement rooted catalog IDs, metadata parsing, read-only storage checks, and the two routes.** Keep client data to opaque IDs and reject paths outside resolved roots.
- [ ] **Step 4: Run `python3 -m pytest tests/test_phase2_recordings.py tests/test_web_server.py -q`** and confirm catalog and legacy server tests pass.

### Task 2: Asynchronous Phase 2 pipeline jobs

**Files:**
- Create: `geozigzag/phase2_jobs.py`
- Modify: `geozigzag/web_server.py`
- Test: `tests/test_phase2_jobs.py`
- Test: `tests/test_web_server.py`

**Interfaces:**
- `Phase2JobManager.start(recording_id: str, config_id: str, experimental_proposal: bool = False) -> dict[str, Any]` validates selection, allocates a unique output path, and launches `python -m geozigzag.phase2_pipeline` with `--config`, `--bag`, and `--out` arguments.
- `Phase2JobManager.list() -> list[dict[str, Any]]`, `.get(job_id: str) -> dict[str, Any]`, and `.cancel(job_id: str) -> dict[str, Any]` expose status, stage, elapsed time, bounded log tail, cancellation state, and final run ID.
- Only a server-side allowlist of configs is accepted. `GET /api/phase2/jobs`, `GET /api/phase2/jobs/<id>`, `POST /api/phase2/jobs`, and `POST /api/phase2/jobs/<id>/cancel` are additive routes.
- Job state is owned by the web server and is not tied to an HTTP request/page lifetime. Cancellation targets the pipeline process group and retains partial artifacts.

- [ ] **Step 1: Write failing manager/API tests.** Inject a controlled child process; assert safe argv construction, unique output paths, readable status after the start call returns, bounded logs, graceful cancel request, and rejection of client paths/configs/`execute` flags.
- [ ] **Step 2: Run `python3 -m pytest tests/test_phase2_jobs.py -q`** and confirm the new behavior is absent.
- [ ] **Step 3: Implement the job manager and routes.** Use `Popen(..., shell=False, start_new_session=True)`, persist job metadata in the configured Phase 2 state directory, and derive stage names from pipeline/log artifacts without inventing percentages.
- [ ] **Step 4: Run `python3 -m pytest tests/test_phase2_jobs.py tests/test_phase2_recordings.py tests/test_web_server.py -q`** and verify cancellation leaves artifacts intact.

### Task 3: Parameter review adapter and planning gate

**Files:**
- Modify: `geozigzag/phase2_web_api.py`
- Test: `tests/test_phase2_local_planner_web.py`
- Test: `tests/test_phase2_contract.py`

**Interfaces:**
- `validate_parameter_review(parameter_summary: dict[str, Any], review: dict[str, Any]) -> dict[str, Any]` accepts `{parameters: {name: {value, confirmed}}}` for all six mandatory fields; it derives provenance and estimates from the immutable run summary.
- Extend `replan_phase2_request` additively to accept `parameter_review`. Convert accepted `row_length_m`, `lane_count`, and `row_anchor_xy_odom_m` into a planning copy of the geometry model, pass supported settings through existing planner overrides, and call the existing `plan_mission_from_geometry` unchanged.
- Missing, out-of-range, unconfirmed inferred/assumed, or unsafe values return a validation error before planner invocation. Legacy payloads without `parameter_review` retain current behavior.

- [x] **Step 1: Write failing API tests.** Cover manual completion, explicit confirmation of inferred values, rejected assumed/unconfirmed values, missing lane anchor, estimate preservation, and planner clearance abstention.
- [x] **Step 2: Run `python3 -m pytest tests/test_phase2_local_planner_web.py::Phase2LocalPlannerWebTests::test_parameter_review_requires_confirmation_and_preserves_estimate -q`** and confirm the gate is missing.
- [x] **Step 3: Implement review validation and planning-copy adaptation** without editing `phase2_field_planner.py` algorithms or stored run files.
- [x] **Step 4: Run `python3 -m pytest tests/test_phase2_local_planner_web.py tests/test_phase2_contract.py -q`** and verify old planner API tests still pass.

### Task 4: Studio workspace and visual hierarchy

**Files:**
- Modify: `web/index.html`
- Modify: `web/static/studio.css`
- Modify: `web/static/studio.js`
- Test: `tests/browser/studio.cjs`

**Interfaces:**
- Top-level navigation switches between Phase 1 Geographic planning and Phase 2 Field survey; Phase 1 retains its Coverage and Mission route modes and existing controls.
- Phase 2 workspace reserves the large canvas for local-metric geometry and provides a five-step workflow rail with responsive empty/loading/error states.
- The acquisition view shows enabled Import rosbag and disabled Quick multisensor capture / Live manual survey cards.

- [x] **Step 1: Add browser checks** for the two workspaces, Phase 1 mode switching, disabled future acquisition modes, accessible labels, and no horizontal overflow at 1440, 1024, 768, 390, and 320 px.
- [x] **Step 2: Run the browser checks against the current app** and capture the expected structural failures.
- [x] **Step 3: Implement the workspace shell and cohesive styles** while keeping Phase 1 IDs or explicit compatibility hooks required by `studio.js`.
- [x] **Step 4: Run the browser suite** and verify Phase 1 route generation and mobile controls remain functional.

### Task 5: Phase 2 rosbag-to-mission browser workflow

**Files:**
- Create: `web/static/phase2-workflow.js`
- Modify: `web/static/phase2-survey.js`
- Modify: `web/index.html`
- Modify: `web/static/studio.css`
- Create: `tests/browser/phase2.cjs`
- Modify: `tests/browser/studio.cjs`

**Interfaces:**
- The workflow script calls the recording, validation, job, run-detail, and plan routes; it reconnects to an active job after refresh and opens prior processed runs directly.
- The review UI renders all six mandatory values with source/provenance, uncertainty/evidence, editable controls, explicit confirmation, and blocking reasons. Missing values stay empty.
- The mission canvas and exports use local `odom` units. Export at least JSON and CSV with frame/unit metadata; render experimental proposals with an unvalidated warning.

- [x] **Step 1: Add browser tests** for recording selection, validation errors, job progress/reload/cancel, prior-run recovery, partial parameters, manual completion, confirmation gating, planner abstention, mission export, and existing Phase 1 behavior.
- [x] **Step 2: Run the new browser tests against mocked API responses** and confirm the workflow controls are absent.
- [x] **Step 3: Implement the workflow, polling/reconnect behavior, parameter editor, metric mission display, and local-metric exports.** Do not show a fabricated completion percentage or expose execution controls.
- [x] **Step 4: Run the Phase 1 and Phase 2 browser suites** at desktop and mobile breakpoints and inspect screenshots.

### Task 6: Documentation, real-artifact review, and final verification

**Files:**
- Modify: `docs/phase2/contracts/WEB_UI_BACKEND_HANDOFF.md`
- Create: `docs/phase2/web_workflow.md`
- Create: `docs/phase2/screenshots/phase2-survey-web/`
- Modify: `README.md`

- [x] **Step 1: Document** the additive routes, allowed-root configuration, launch command, job recovery/cancellation, parameter confirmation, local-metric exports, and known limits.
- [x] **Step 2: Launch the app in the feature worktree and inspect existing Segment A and Segment B runs** through the browser; confirm originals are read-only and provenance is visible.
- [x] **Step 3: Capture screenshots** of Phase 1, recording selection, active processing, parameter review, and generated mission/export in `docs/phase2/screenshots/phase2-survey-web/`.
- [x] **Step 4: Run relevant backend, planner, contract, integration, and browser suites**; report exact commands/results and explicitly mark any unavailable real-bag execution rather than substituting a simulation claim.
- [x] **Step 5: Review `git diff`, confirm only `phase2/survey-web` changed, verify the local identity and GitHub email mapping for `luispri2001`, then commit with descriptive project-specific messages.**

**Implementation commit:** `6f3e082d63bbb7831ced0c029dac0e4ddc2ab416` (`feat(phase2): add rosbag survey web workflow`).
