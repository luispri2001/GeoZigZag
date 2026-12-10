# GeoZigZag Phase 2 — Backend & Perception to Web UI Handoff (Codex Frontend Contract)

Date: 2026-12-10  
Branch: `phase2/reusable-pipeline`  
Baseline Tag: `phase2-wildboar2-experimental-baseline-2026-12-10`  
Worktree: `/home/robotica/.codex/worktrees/phase2-sensorless-execution/GeoZigZag`  
Artifacts root: `/home/robotica/.local/share/geozigzag/phase2/artifacts`  
Verified suites: `278` general/pipeline tests OK + `44` ROS 2 Gazebo package tests OK (`1` skipped, `0` failures)

---

## 1. Ownership Split

- **Backend / Offline Perception / Odometry / Planner (consolidated on `phase2/reusable-pipeline`):** rosbag validation, variable `CameraInfo` association, `/tf` vs `/tf_static` conflict resolution, odometry validity & segmentation, 3-odometry comparison, geometrically coherent orientation-family scoring (`37ea151`), frame-deduplicated 1D KDE physical wall association with irregular-spacing preservation (`73a40dd`), autonomous parameter summary/completion, and HTTP API data exposure (`geozigzag/phase2_web_api.py`, `geozigzag/web_server.py`).
- **Frontend (`web/`):** the `phase2/survey-web` integration provides server-side rosbag selection/validation, asynchronous pipeline jobs, parameter review and confirmation, local-metric visualization/export, and the separate Phase 1/Phase 2 workspaces. This is additive to the stable backend contract. The consolidation commits (`c758d3c`–`73a40dd`) did not modify `web/`; the frontend integration is maintained on its own branch and does not change perception, odometry, estimation, or planner algorithms.

---

## 2. Offline Pipeline Commands, Flags & Exit Codes

### Full field-survey pipeline
```bash
source /opt/ros/humble/setup.bash
python3 -m geozigzag.phase2_pipeline \
  --config configs/phase2_wildboar2_survey.json \
  --bag /path/to/rosbag_dir \
  --out /path/to/new_output_dir \
  [--time-window-ns START_NS,END_NS] \
  [--complete-experimental-mission] \
  [--segmentation-mode {hsv,height_band,hsv_and_height,hsv_or_height}] \
  [--row-direction-deg {auto|<deg>}] \
  [--skip-odom-recon-compare]
```
Shell wrapper for Jetson / local Wildboar 2 bags:
```bash
bash scripts/phase2/run_wildboar2_pipeline.sh --bag /path/to/rosbag_dir [--time-window-ns ...] [--complete-experimental-mission]
```
- **Output directory guard:** refuses to overwrite an existing non-empty `--out` directory (`FileExistsError`).
- **Execution guard:** `--execute` is hard-blocked on any `real_robot` or `field_survey` configuration (exits `2`).
- **Preliminary estimator optimization:** in `field_survey` mode, `GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR=0` is set by default so `reconstruct_rgbd_bag.py` skips the unused combinatorial `estimate_field()` pass and runs `estimate_field_geometry()` directly.
- **Process exit codes:**
  - `0`: completed (`PLAN_READY_EXECUTION_DISABLED` or `PASS`), OR clean geometric/clearance abstention (`ABSTAINED_*`). Partial parameters, visualizations, and experimental proposals (if `--complete-experimental-mission` was supplied) are still emitted cleanly on `ABSTAINED_*`.
  - `2`: fatal input/calibration/TF error (`FAILED`) or blocked `--execute` safety refusal.

### Standalone odometry validity & segmentation analyzer (read-only)
```bash
python3 scripts/phase2/analyze_odom_validity.py \
  --bag /path/to/rosbag_dir \
  --out /path/to/odometry_validity_dir
```
Generates `odometry_validity.json`, `odometry_validity_timeline.csv`, and `odometry_validity.png`, listing valid intervals per source and non-bridged `segments` (`start_ns`, `end_ns`) ready to pass into `--time-window-ns`.

---

## 3. Run Artifact Directory Layout

Under `<output_root>/<run_name>/` (`discover_phase2_runs` discovers any folder up to depth 4 containing `manifest.json`):

- `manifest.json`: run metadata, `status`, `source.db3_sha256`, safety flags (`gnss_used: false`, `physical_robot_accessed: false`, `ground_truth_used_as_reconstruction_or_planner_input: false`), per-stage statuses (`reconstruction`, `odometry_comparison`, `planner`, `mission_export`, `experimental_mission`, `visualization`, `report`).
- `configuration.json`: exact resolved config snapshot.
- `reconstruction/`:
  - `frame_processing.json`: per-frame ledger, `counts`, `tf_edge_counts`, `tf_static_dynamic_conflicts`, `time_window_ns`, `camera_info_calibration` (calibration table, transitions, transition drop count), `observation_records`.
  - `observations.jsonl`: projected 3D points per line cluster (`points_odom_xyz_m`).
  - `reconstruction_preliminary.json`: auxiliary ledger (`status: "skipped_by_env"` in `field_survey`).
- `odometry/`:
  - `odometry_comparison.json` & `odometry_comparison.png`: `base_link`-equivalent SE(2)-aligned trajectory metrics (`primary_odom`, `wheel_odom`, `zed_odom`) + `/tf` consistency residual, scoped to `time_window_ns` when set.
  - `odom_reconstruction_comparison.json`: independent automatic geometry comparison across `primary_odom`, `wheel_odom`, and `zed_odom`, with per-source artifacts in `odometry/reconstructions/{wheel_odom,zed_odom}/`.
  - `experimental_mission_comparison.json`: when `--complete-experimental-mission` is set, compares completed parameter tables and offline experimental missions across all three odometry sources.
  - `odometry_validity.json` *(optional, present when produced alongside run)*: kinematic plausibility & multi-source consistency segments.
- `planning/`:
  - `parameter_summary.json`: **always emitted** (even on `ABSTAINED_*`); standardized parameter table with provenance (`detected` / `inferred` / `missing` / `assumed` / `manual` / `configured`), uncertainty, units, coordinate frame, and `mandatory_parameter_counts`.
  - `field_geometry.json`: emitted only when `estimate_field_geometry` returns `GEOMETRY_READY`.
  - `mission_candidate.json`, `planner_request.json`, `planner_response.json`: emitted only when automatic `plan_mission_from_geometry` returns `PLANNED`.
  - `abstention_report.json`: emitted on `ABSTAINED_*`; includes `"partial_estimates"` preserving all partial orientation families, wall candidates, spacings, and trajectory summary.
  - `experimental_parameter_completion.json`, `experimental_planner_request.json`, `experimental_planner_response.json`, `experimental_mission_candidate.json`: emitted when `--complete-experimental-mission` succeeds (`status: "EXPERIMENTAL_PLANNED"` or `"PLANNED"`), always flagging `execution_authorized: false`, `gnss_used: false`, `requires_operator_confirmation: true`, and full `assumed_parameters` rationales.
- `visualizations/`:
  - `topdown_reconstruction.png`, `topdown_reconstruction.svg`
  - `sample_rgbd_panels.png`
  - `topdown_experimental_mission.png`, `topdown_experimental_mission.svg` *(when `--complete-experimental-mission` plans a route)*
  - `topdown_experimental_{wheel_odom,zed_odom}.{png,svg}` *(per-source comparison plots)*
- `FIELD_EVALUATION_REPORT.md`: human-readable summary in Spanish.

---

## 4. Parameter Specification, Units, Coordinate Frames & Provenance

All geometric planning coordinates are **local metric XY in the rosbag `odom` frame (`units="m"`)**. Never treat them as WGS84/GNSS. Bearings (`row_direction_deg`) are in `[0, 180)` degrees **clockwise from local `+Y`**, matching `geozigzag.field_survey.geography.row_basis`: `along = (sin θ, cos θ)`, `normal = (cos θ, -sin θ)`.

### Six Mandatory Planning Parameters (`planning/parameter_summary.json -> parameters.<name>`)

| Parameter | Meaning | Units | Frame | Typical Automatic Source |
|---|---|---|---|---|
| `row_direction_deg` | Axial row bearing (`[0, 180)`) | `deg` | `odom` | Parallel line orientation consensus (or trajectory chord fallback as `inferred`) |
| `row_spacing_m` | Navigable inter-lane distance | `m` | `odom` | Equal-spacing clusters (`detected`) or median navigable macro-wall gap (`inferred`/`assumed`) |
| `lane_count` | Navigable interior lanes (`>= 1`) | `count` | `odom` | `wall_count - 1` (`inferred`) or trajectory/macro-wall lateral extent (`assumed`) |
| `row_length_m` | Common longitudinal pass length (`common_longitudinal_extent_m` companion `[s_lo, s_hi]`) | `m` | `odom` | Intersection of wall `s_interval_m` (`detected`/`inferred`) or clipped pose span (`assumed`) |
| `row_anchor_xy_odom_m` | Centerline point `[x_m, y_m]` of lane 0 (`s_mid`) | `m` | `odom` | Midpoint of first wall corridor (`inferred`) or centered on surveyed footprint (`assumed`) |
| `headland_m` | Turning clearance beyond row ends | `m` | `odom` | **Always `missing` from perception**; populated as `configured` (`complete_missing=False`) or `assumed` (`complete_missing=True`) |

Additional planner/robot settings included with `mandatory: false`, `final_provenance: "configured"`: `clearance_m` (`m`), `lateral_field_margin_m` (`m`), `point_spacing_m` (`m`), `wheelbase_m` (`m`), `max_steering_deg` (`deg`), `robot_kind` (`"differential"` | `"ackermann"`), `start_corner` (`"nw"` | `"ne"` | `"sw"` | `"se"`).

### Six-Class Provenance Taxonomy & Validation Separation

- **Legacy strict contract (`geozigzag/phase2_contracts.py::parameter_record`):** strictly restricted to `{"detected", "inferred", "configured"}` inside `field_geometry.json`, `mission_candidate.json`, and `parameters_by_status`. Passing `"assumed"` or `None` to `parameter_record` raises `ValueError`.
- **Extended survey parameter schema (`survey_parameter_record` & `parameter_summary.json`):** supports `{"detected", "inferred", "missing", "assumed", "manual", "configured"}`.
- Every entry in `parameter_summary.json` exposes:
  - `automatic_estimate`, `automatic_provenance` (`detected` | `inferred` | `missing`), `automatic_uncertainty`, `automatic_source`
  - `final_value`, `final_provenance`, `overridden_or_assumed`, `validation_status`
  - `assumption_record` *(non-null whenever `final_provenance == "assumed"`)*: `{parameter, assumed_value, units, reason_selected, why_not_estimated_automatically, expected_mission_impact}`.

---

## 5. Partial Results & UI Confirmation Requirements

1. **Always inspect `parameter_summary` even when `manifest.status` is `ABSTAINED_*`:** individual useful estimates (e.g., `row_direction_deg`, partial `row_spacing_m`, `row_length_m`, plus `partial_estimates.trajectory_summary` and `abstention_report.diagnostics.orientation_families`) are preserved so the UI can pre-fill fields instead of showing a blank form.
2. **Never disguise assumptions as measurements:** visually distinguish `detected` (green), `inferred` (blue/amber), `assumed` (warning badge with tooltip displaying `assumption_record.why_not_estimated_automatically`), `manual` (operator badge), and `missing` (required input prompt).
3. **Confirmation gate before validated planning:** any mission using `assumed` or `missing` mandatory parameters **must** remain labeled `unvalidated_experimental_proposal` (`requires_operator_confirmation: true`) until the operator explicitly confirms or edits each missing/assumed mandatory parameter (updating provenance to `manual` or operator-confirmed before treating the plan as ready for dry-run / future Phase 3 evaluation).
4. **Hard safety invariants:** `execution_authorized` is always `false`, `gnss_used` is always `false`, and `clearance_m` safety guards remain active on every replan (`ABSTAINED_CLEARANCE_UNSAFE` must be displayed cleanly, never bypassed).

---

## 6. HTTP Backend API Contract (`geozigzag/phase2_web_api.py` & `geozigzag/web_server.py`)

| Method & Route | Request / Query | Response & Status Codes |
|---|---|---|
| `GET /api/phase2/runs` | — | `200`: `{"runs": [{run_id, task_id, pipeline_mode, status, source_rosbag, gnss_used, physical_robot_accessed, has_geometry, has_mission, has_experimental_mission, has_parameter_summary, assets}], "count": N}` |
| `GET /api/phase2/runs/<run_id>` | Path param `run_id` (`^[A-Za-z0-9._-]+$`) | `200`: `{run_id, gnss_used: false, physical_robot_accessed: false, execution_authorized: false, manifest, configuration, geometry_model, mission_candidate, abstention_report, odometry_comparison, odom_reconstruction_comparison, frame_summary, observation_points_xy, trajectory_xy, parameters_by_status, parameter_summary, experimental_mission_candidate, experimental_parameter_completion, experimental_mission_comparison, odometry_validity, available_assets}` (`400` invalid id, `404` unknown id) |
| `GET /api/phase2/runs/<run_id>/asset/<asset_key>` | Allowlisted `asset_key`: `topdown_png`, `topdown_svg`, `experimental_topdown_png`, `experimental_topdown_svg`, `odometry_png`, `sample_rgbd_png`, `report_md` | `200`: binary/markdown payload (`Cache-Control: no-store`); `400` traversal/invalid id; `404` unknown key or absent asset |
| `POST /api/phase2/plan` | JSON `{run_id?, geometry_model?, config?, overrides?, parameter_review?}` (`overrides` allowed: `row_direction_deg`, `row_spacing_m`, `clearance_m`, `headland_m`, `point_spacing_m`, `lateral_field_margin_m`, `wheelbase_m`, `max_steering_deg`, `robot_kind`, `start_corner`) | `200`: `{gnss_used: false, physical_robot_accessed: false, execution_authorized: false, status ("PLANNED" \| "ABSTAINED_CLEARANCE_UNSAFE" \| "ABSTAINED_PLANNER_INFEASIBLE"), geometry_model, mission_candidate, parameters_by_status}`; `400` bad input/missing geometry or blocked `parameter_review`; `404` unknown `run_id` |
| `POST /api/coverage/local` | JSON `{vertices_xy, row_spacing_m, point_spacing_m, row_direction_deg?, start_corner?, row_anchor_xy?, lane_count?, crop_walls_xy?, frame_id?, robot?}` | `200`: direct local metric plan (`frame_id: "odom"`, `gnss_used: false`, `waypoints[]`, `row_paths_xy[]`, `headland_paths_xy[]`, `minimum_wall_clearance_m`); `400` validation/infeasibility error |

### Additive Web Acquisition and Job Routes (`phase2/survey-web`)

These routes are owned by `geozigzag/phase2_recordings.py`, `geozigzag/phase2_jobs.py`, and `geozigzag/web_server.py`. They accept opaque IDs only. Filesystem paths and shell fragments are never accepted from the browser.

| Method & Route | Request / Query | Response & Status Codes |
|---|---|---|
| `GET /api/phase2/recordings` | — | `200`: `{"recordings": [{recording_id, name, size_bytes, duration_s, message_count, storage_id, topics, topic_details, sensors, metadata_state}], "count": N}`. `recording_id` is an opaque server-rooted identifier; no path is exposed. |
| `POST /api/phase2/recordings/validate` | JSON `{recording_id}` only | `200`: `{recording_id, valid, metadata_state, storage_id, expected_message_count, actual_message_count, database_checks, errors}`. Invalid bags return `valid: false` with diagnostics; malformed/unknown IDs return `400`/`404`. Metadata and SQLite checks are read-only. |
| `GET /api/phase2/jobs` | — | `200`: `{"jobs": [job], "count": N}` for persisted server-side jobs. |
| `GET /api/phase2/jobs/<job_id>` | Opaque `job_<32 hex>` ID | `200`: job state and bounded log tail; `400` invalid ID; `404` unknown job. No bag/config/output paths are returned. |
| `POST /api/phase2/jobs` | JSON `{recording_id, config_id?: "wildboar2_survey", experimental_proposal?: boolean}`. No path, command, or execution field is accepted. | `202`: job record (`job_id`, `status`, `stage`, `elapsed_seconds`, `cancel_requested`, `run_id`, `run_status`, `error`, `validation`, `log_tail`). `400` invalid/unsupported input; `404` unknown recording. An identical active request is reused. |
| `POST /api/phase2/jobs/<job_id>/cancel` | Empty JSON object | `202`: updated job record with `cancel_requested: true` and `status: "CANCEL_REQUESTED"` while shutdown is pending; terminal state becomes `CANCELLED`. Partial artifacts are retained. |

Job status is reported from the actual pipeline process and artifacts (`PENDING`, `VALIDATING`, `RUNNING`, `CANCEL_REQUESTED`, `COMPLETED`, `FAILED`, `CANCELLED`, or `INTERRUPTED`). The UI reports stage and elapsed time; it does not invent a completion percentage. A server restart marks non-terminal persisted jobs `INTERRUPTED` so operators can inspect artifacts before retrying.

**Server configuration:** `--phase2-bag-root` is repeatable and defaults to `~/.local/share/geozigzag/phase2/rosbags`; only those roots are catalogued. `--phase2-runs-dir` defaults to `~/.local/share/geozigzag/phase2/artifacts`. Job metadata/logs default to `~/.local/share/geozigzag/phase2/web_jobs` and can be changed with `--phase2-jobs-dir`. Each import receives a unique output directory under `<runs-dir>/browser-imports/job_<id>`; existing directories are never overwritten. The pipeline is launched with a fixed argv and `shell=False`, using only the allowlisted `wildboar2_survey` config.

**Parameter review request:** `POST /api/phase2/plan` accepts `parameter_review: {parameters: {<mandatory_name>: {value, confirmed}}}` together with a saved `run_id`. All six mandatory keys must be present. The adapter checks units, `odom` frame, ranges, and confirmation against the immutable run's `parameter_summary`. A changed, assumed, missing, or below-acceptance value requires `confirmed: true`; missing values are not filled automatically. A blocked review returns `400` with `status: "BLOCKED"`, `blocking_parameters`, and field-level `issues`. Accepted values are applied to a planning copy; original run artifacts and automatic estimates remain unchanged. The successful result includes the normalized `parameter_review`, while the existing planner and clearance checks remain authoritative.

- **Top-level run status enum (`manifest.status`):** `RUNNING`, `PLAN_READY_EXECUTION_DISABLED`, `ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY`, `ABSTAINED_ORIENTATION_AMBIGUOUS`, `ABSTAINED_SPACING_INCONSISTENT`, `ABSTAINED_INSUFFICIENT_COMMON_SUPPORT`, `ABSTAINED_CLEARANCE_UNSAFE`, `ABSTAINED_PLANNER_INFEASIBLE`, `FAILED`.
- **`stages.experimental_mission.status`:** `EXPERIMENTAL_PLANNED`, `PLANNED`, `ABSTAINED_CLEARANCE_UNSAFE`, `ABSTAINED_PLANNER_INFEASIBLE`.

### Additive Backward-Compatible Payload Fields (`37ea151` & `73a40dd`)

All existing JSON shapes and status enums remain intact; the updates add read-only diagnostic and spacing metadata:
- **`diagnostics.orientation_families[]`** *(from `37ea151`)*: `quality_score`, `distinct_mode_count`, `strong_mode_count`, `multiwall_support`, `mean_obs_per_wall`, `mean_continuity`, `mean_line_rmse_m`, `separation_ratio`, `spacing_regularity`, `total_covered_span_m`.
- **`diagnostics.wall_association`** *(from `73a40dd`)*: `method` (`"frame_deduplicated_1d_kde_peak_valley"`), `bandwidth_m`, `relative_prominence_threshold`, `min_unique_frames_per_wall`, `raw_peak_count`, `prominent_peak_count`, `rejected_weak_peaks`, `rejected_low_support_peaks`, `duplicate_downweighted_observations`, `clutter_observations_filtered`, `kept_candidate_groups`, `kept_wall_count`.
- **Per-wall objects (`walls[]` & `partial_estimates.wall_candidates[]`):** `peak_offset_m`, `peak_relative_prominence`, `effective_frame_weight`.
- **Spacing & irregular-spacing fields:**
  - `geometry_model` (`GEOMETRY_READY`): `spacing_median_m`, `spacing_mad_m`, `navigable_lane_count`, `irregular_spacing_detected` (`false`).
  - `partial_estimates` (`ABSTAINED_*`): `spacing_mad_m`, `navigable_lane_count`, `navigable_lane_offsets_m`, `subnavigable_gap_count`, `irregular_spacing_detected`.
- **Inlier-majority spacing completion (`parameter_summary.json`):** when `>= 3` and `>= 65%` of `navigable_corridor_gaps` match the median within `equal_spacing_tolerance_m` despite an outlier wide bay (e.g., Segment A `2.056 m`), `row_spacing_m` stays `inferred` with `automatic_uncertainty` set to robust MAD and both `mad` and `rms` noted in `notes`.

---

## 7. Acquisition Modes: Current and Future

The frontend provides the first mode and keeps the remaining workflows as disabled placeholders:
1. **Mode 1 — Import existing rosbag (available in CLI and web UI):** operator selects an immutable server-side rosbag from configured roots, validates metadata/SQLite storage, and starts the existing offline pipeline. Completed artifacts feed the parameter review workflow. Segment selection remains a preprocessing/CLI responsibility (`--time-window-ns`) in this version.
2. **Mode 2 — UI-triggered manual survey recording (future):** disabled UI placeholder. A future implementation could start/stop a read-only `ros2 bag record` session on approved perception/odom/TF topics while an operator teleoperates manually; GeoZigZag will not send autonomous motion commands.
3. **Mode 3 — Stationary multisensor snapshot (future):** disabled UI placeholder. The future workflow may capture a short stationary RGB-D + TF + IMU + odometry burst, mark unobserved longitudinal length/lane count/headland as `missing`, and send reviewed parameters to the same local planner.

---

## 8. Recommended Starting Point & Verification Runs for Codex

- **Git starting point:** the stable integration point is `phase2/reusable-pipeline` at tag `phase2-wildboar2-experimental-baseline-2026-12-10`. The standalone frontend work is on `phase2/survey-web`; do not merge into `main` or modify perception/planning modules without coordinating contract changes.
- **Launch local web backend against recorded Wildboar 2 artifacts:**
  ```bash
  python3 -m geozigzag.web_server --phase2-runs-dir ~/.local/share/geozigzag/phase2/artifacts
  ```
- **Two verified real Wildboar 2 runs (`geozigzag_field_20261209_130857`) covering both main UI states:**
  1. **Accepted automatic mission (`PLAN_READY_EXECUTION_DISABLED`):**
     - `run_id`: `GZP2-P2-WILDBOAR2-SURVEY-002__segment_b_post_restart_174_211s_wall_assoc_fix`
     - State: `has_geometry: true`, `has_mission: true`, `has_experimental_mission: true`; EKF detects `row_direction_deg = 34.8° ± 2.62°`, `row_spacing_m = 1.025 m`, `2` walls, `1` lane, `10.19 m` span (`PLAN_READY_EXECUTION_DISABLED`: `25 wps`, `11.68 m`, `min_clr = 0.513 m`; completion counts `D=2, I=3, A=1` with only `headland_m` assumed). Wheel (`32.5°`, `4` walls) and ZED (`36.8°`, `5` walls) also reach `GEOMETRY_READY`.
  2. **Abstention + irregular spacing + experimental completion (`ABSTAINED_SPACING_INCONSISTENT`):**
     - `run_id`: `GZP2-P2-WILDBOAR2-SURVEY-002__segment_a_pre_spin_0_116s_wall_assoc_fix`
     - State: `has_geometry: false`, `has_mission: false`, `has_experimental_mission: true`; EKF extracts `7` physical walls at `41.0° ± 2.68°` with `6` navigable gaps `[1.214, 2.056, 1.158, 1.013, 1.132, 1.371] m` (`irregular_spacing_detected: true`), inferring `row_spacing_m = 1.186 m ± 0.113 m (MAD)` and `lane_count = 6`, with `EXPERIMENTAL_PLANNED` (`33.42 m`, `101 wps`, `min_clr = 0.400 m`, `D=1, I=2, A=3`).
- **Frontend implementation status on `phase2/survey-web`:** the web client lists runs and run assets, renders provenance and uncertainty for all six mandatory values, supports manual edits and required confirmation, and replans through the additive `parameter_review` adapter. It renders partial abstained geometry and experimental proposals separately from accepted planning results, and exports mission JSON/CSV with `odom` frame, metre/radian units, `gnss_used: false`, and `execution_authorized: false`. Segment A and B have been reviewed in the browser; this review reads their existing artifacts and does not rerun perception or planning.
- **Frontend-to-backend integration:** keep the additive catalog/job routes and the existing run/plan/asset shapes together when porting this branch. The frontend calls `/api/phase2/recordings`, `/validate`, `/jobs`, `/runs`, `/runs/<id>`, `/runs/<id>/asset/<key>`, and `/plan`; the geometric algorithms remain solely in the existing pipeline/planner.

---

## 9. Known Backend Limitations & Pending Backend Tasks

- **Non-uniform / variable `lane_offsets_m` planning (next backend priority):** `plan_mission_from_geometry` and `local_coverage_request` still generate fixed-pitch grids (`anchor + k * row_spacing_m`), so multi-bay irregular fields like Segment A (`2.056 m` bay) abstain on equal-spacing checks (`ABSTAINED_SPACING_INCONSISTENT`). Supporting explicit per-corridor `lane_offsets_m` is the next planned backend task.
- **Unintentional spin & open-loop wheel drift in the current bag:** Segment A (`0–116.5 s`) and Segment B (`174.15–210.69 s`) are separated by a `116.5–174.15 s` spin/restart interval (EKF jump `238.5 m`, ZED reset `43.9 m`), and Segment A Wheel odometry remains `ABSTAINED_ORIENTATION_AMBIGUOUS` due to `~25–45°` heading drift on grass turns.
- **Endpoints, headlands, and tape ground truth:** Most endpoints remain `inferred` (`segmentation_boundary` / `image_boundary`), `headland_m` is never measured by perception, and a new clean survey with physical ground-truth measurements is still pending.
- **Parked items:** Mode 2 (UI bag recording) and Mode 3 (stationary snapshot) remain roadmap items; Gazebo Turn-16 controller diagnostics remain parked for Phase 3 (`docs/phase2/phase3_deferred_diagnostics.md`).

## 10. Web workflow documentation and evidence

- Launch/configuration details and job behavior: [`docs/phase2/web_workflow.md`](../web_workflow.md).
- Browser screenshots are stored in [`docs/phase2/screenshots/phase2-survey-web/`](../screenshots/phase2-survey-web/). Files marked `*-fixture.png` are controlled browser-test responses; `segment-a.png` and `segment-b.png` show the existing real experimental artifacts.
- This frontend branch was tested against the stable baseline tag listed above. For integration with later backend estimation changes, preserve the current route shapes and six-parameter review contract; backend changes may add fields but should not rename existing fields or weaken abstention/clearance behavior.
