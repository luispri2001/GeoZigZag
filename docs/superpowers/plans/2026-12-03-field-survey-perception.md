# GeoZigZag Field Survey Perception Implementation Plan

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a ROS-independent geometric core that estimates three parallel wall rows from noisy RGB-D-derived ENU segments and emits a measured-lane planner payload.

**Architecture:** Keep observation contracts, robust geometry, field parameter estimation, geographic conversion, payload creation, synthetic fixtures, validation, and SVG visualization in focused modules. The estimator receives only transformed observations; synthetic truth is held separately for evaluation. Planner and navigation settings remain fixed inputs, apart from field spacing and lane geometry estimated from observations.

**Tech Stack:** Python 3.10+, standard library for estimation and SVG; existing GeoZigZag ENU/WGS84 helpers; existing Shapely planner for integration and collision validation. No ROS, OpenCV, NumPy, or new runtime dependency in this iteration.

**Spec:** Conversation request “GeoZigZag Phase 2 — Field Survey Perception”, first implementation iteration.

## Global Constraints

- Do not modify the planner, robot firmware, simulator, or other agents' worktrees.
- Do not add ROS bag or RGB-D topic assumptions before Agent 2/3 handoffs.
- Estimator inputs are synthetic or measured observations, never simulator ground truth.
- Public geographic points use `[latitude, longitude]`; local geometry uses ENU metres.
- `row_direction_deg` is bearing clockwise from north; positive lane normal is `(cos(theta), -sin(theta))`.
- Fixed `robot`, `point_spacing_m`, and `start_corner` settings stay separate from estimated field parameters.
- Report insufficient observations and observed/inferred endpoint status; add only explicit robot/headland margins to the route extent when endpoints are physically observed.
- Build an executable planner payload only when physical endpoint evidence is observed at both ends of every wall; preserve diagnostics and report the evidence gap otherwise.

## Review Focus

- Missing/short wall segments must not produce fabricated wall clusters or a ready planner payload.
- Outlier points and line segments must not rotate or shift the common row estimate beyond configured tolerances.
- Disconnected observed intervals must not be reported as continuous wall coverage.
- Missing endpoints must be labeled inferred; endpoint alignment and measured lane clearance are checked before payload creation.
- WGS84 conversion and bearing conventions must preserve sub-decimetre lane placement at field scale and agree with independent ellipsoidal distances.
- Three walls must produce exactly two interior lanes and route geometry must clear all buffered wall lines.

---

### Task 1: Observation contracts and separated synthetic fixtures

**Files:** Create `geozigzag/field_survey/__init__.py`, `geozigzag/field_survey/models.py`, `geozigzag/field_survey/synthetic.py`, `tests/test_field_survey.py`.

**Interfaces:** `WallSegmentObservation`, `SurveyDataset`, `SyntheticTruth`, `SyntheticCase`, and `make_parallel_wall_case(...)`. The estimator consumes `SurveyDataset`; truth is not nested in that input.

- [x] Write tests for valid local ENU observations, deterministic seeded noise/missing samples/outliers, and truth separation.
- [x] Run the focused test and confirm it fails because the field-survey contracts do not exist.
- [x] Implement immutable observation/config/truth dataclasses and the deterministic three-wall generator.
- [x] Run the focused test and confirm it passes.

### Task 2: Robust metric and field estimation

**Files:** Create `geozigzag/field_survey/line_fit.py`, `geozigzag/field_survey/estimator.py`; extend `tests/test_field_survey.py`.

**Interfaces:** `fit_segment_line(points_enu_m, config)`, `estimate_field(dataset, config) -> FieldEstimate`.

- [x] Test line fitting with XYZ height variation, point outliers, and insufficient support.
- [x] Test wall association, axial orientation modulo 180 degrees, median perpendicular spacing, two interior lane offsets, first-lane anchor, endpoint evidence/inference, coverage/residual/confidence, and survey distance.
- [x] Run each focused test to confirm the missing estimator behavior fails first.
- [x] Implement deterministic robust line fitting, capped common-orientation consensus, normal-offset clustering, observed-interval union/intersection checks, and explicit insufficient-observation errors.
- [x] Run the focused tests and confirm they pass.

### Task 3: Geographic geometry and planner payload

**Files:** Create `geozigzag/field_survey/geography.py`, `geozigzag/field_survey/payload.py`; extend `tests/test_field_survey.py` and create `tests/test_field_survey_planner.py`, `tests/test_field_survey_settings.py`.

**Interfaces:** `build_planner_payload(estimate, settings) -> dict`. Payload keys are `vertices`, `row_spacing_m`, `row_direction_deg`, `row_anchor`, `lane_count`, `crop_walls`, `point_spacing_m`, `start_corner`, and `robot`.

- [x] Test ENU/WGS84 round-trip and measured first-lane anchor placement at multiple bearings.
- [x] Test payload keeps fixed RobotProfile settings separate, uses observed endpoints with configured headland margins, and reports inferred endpoints as not ready while preserving diagnostics.
- [x] Test a current planner implementation returns two rows and that each route stays outside buffered wall lines; load the shared in-progress Agent 1 planner by an explicit test environment path, then use the local planner by default once integrated.
- [x] Implement conversion through `geozigzag.geometry` and construct the minimum field polygon from common observed extents plus configured robot/headland margins; preflight wall-end alignment and lane-to-wall clearance.
- [x] Run focused payload and planner integration tests and confirm they pass.

### Task 4: Validation and review visualization

**Files:** Create `geozigzag/field_survey/validation.py`, `geozigzag/field_survey/visualization.py`; extend `tests/test_field_survey.py`.

**Interfaces:** `evaluate_estimate(estimate, truth, planner_result=None) -> ValidationMetrics`; `render_survey_svg(dataset, estimate, truth=None) -> str`.

- [x] Test spacing/orientation/anchor/lane-count errors, mean/max lateral route error, collision status, observation count, survey distance, and deterministic SVG output.
- [x] Run the focused tests to confirm they fail before implementation.
- [x] Implement truth-only evaluation, route-to-wall distance checks, and dependency-free SVG diagnostics.
- [x] Run focused tests, then `python -m unittest discover -s tests` and confirm the complete suite passes (apart from existing skips).

### Task 5: Post-review robustness fixes

**Files:** Refine field survey estimation, payload checks, validation, local geodesy, and regression tests.

- [x] Reject long holes in per-wall RGB-D coverage even when endpoint patches are present.
- [x] Split multi-patch point clouds within a single observation and prevent interior endpoint candidates from trimming supported wall extents.
- [x] Prevent one long transverse segment from dominating orientation consensus and avoid materializing quadratic RANSAC pair sets.
- [x] Treat synthetic endpoint candidates as noisy measurements and validate axial reversal and one-to-one planner lane assignments.
- [x] Check endpoint offsets and lane clearance against both fitted wall lines and exported wall segments; dimension headlands from the furthest accepted endpoint/support extent.
- [x] Represent planner feasibility as not evaluated until the planner runs.
- [x] Make first-lane anchor validation direction-aware and keep lane assignment O(n log n).
- [x] Use WGS84 curvature radii in the existing local geometry helpers and check distance independently against WGS84 geodesics.
- [x] Run the complete test suite and the Agent 1 planner integration matrix.
