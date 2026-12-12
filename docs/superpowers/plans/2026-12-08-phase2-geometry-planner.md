# Phase 2 Geometry Reconstruction and Planner Integration Plan

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

> **For agentic workers:** Follow the task ownership, dependencies, and acceptance gates below. Keep implementation changes in the assigned isolated worktrees; the orchestrator owns shared coordination documents.

**Goal:** Reconstruct defensible local-metric field geometry from RGB-D, Odom, and TF evidence, integrate it with GeoZigZag, generate a mission, and validate/execute that mission in isolated Gazebo.

**Architecture:** Select the most spatially informative immutable rosbag using its recorded sensor and Odom evidence. Reuse the existing reconstruction pipeline and abstain if orientation families or physical endpoints remain ambiguous. In parallel, DeepSeek verifies the reconstruction-to-planner contract on synthetic inputs in its isolated worktree; only a frozen, hash-identified geometry payload may enter the real mission path.

**Tech Stack:** ROS 2 Humble, rosbag2 SQLite, Python RGB-D field-survey package, GeoZigZag planner, Gazebo Classic.

**Spec:** User request in the Phase 2 conversation; shared contract `/home/robotica/.local/share/geozigzag/phase2/shared-coordination/contracts/LOCAL_METRIC_RECON_TO_PLANNER.md` and existing survey/planner/execution protocols.

## Global Constraints

- Treat every source rosbag as immutable; write replay outputs under a new task-scoped artifact directory.
- Use RGB-D, local metric Odom, and TF only; do not use GNSS or simulator ground truth as reconstruction/planning input.
- Do not assume wall count, orientation, spacing, length, or endpoints.
- Preserve competing geometric hypotheses; abstain when the evidence does not select one defensibly.
- Keep the depth-controller callback issue parked and preserve its 0.65 m / 0.5 s safety gates; do not disable or relax them.
- Do not command physical robots, modify main, merge, discard existing work, or overwrite DeepSeek-owned files.
- Perform any moving capture or mission only in isolated Gazebo after validating the exact runner, guards, abort/cleanup behavior, and mission feasibility.
- Distinguish simulated, recorded, inferred, and measured evidence in every handoff.

## Review Focus

- Spatial coverage can be mostly yaw rotation; compare translation baseline, path length, bounded footprint, valid RGB-D, and TF coverage separately.
- High frame count does not establish cross-family wall identity or endpoint observability; keep geometry hypotheses and endpoint status explicit.
- Odom and TF may share common-mode pose error; exact internal consistency is not an independent localization reference.
- RGB-depth timestamps may be offset and leading frames may lack TF; reject or report unmatched observations rather than silently pairing them.
- Planner parameters have distinct units/semantics (`row_anchor`, `lane_count`, `crop_walls`); synthetic interface checks do not prove a real field mission is feasible.

---

### Task 1: Park callback diagnosis and select a source bag

**Owner:** Codex orchestrator.  
**Files/artifacts:** Shared `TASK_QUEUE.md`; existing survey handoffs; new `GZP2-P2-BAG-RANK-001` protocol/report/scripts.  
**Inputs:** Accepted nominal attempt-005 bag and previous holdout survey runs 001–006.

- [ ] Mark `GZP2-P2-DEPTH-TIMER-AB-009` complete/parked with its independent review; explicitly state that the autonomous-controller guard is unchanged.
- [ ] Recompute per-bag RGB-D counts, timestamps, Odom XY path length/net displacement/bounding footprint, and exact-time camera TF availability. Do not inspect simulator geometry.
- [ ] Rank candidates by spatial baseline and valid observation coverage, not database size or frame count alone; select one bag and record its hash and provenance.
- [ ] If no existing bag passes the coverage/TF/synchronization gates, prepare a separate scripted/teleoperated Gazebo capture protocol. Do not move until the capture runner and live safety/cleanup conditions are independently checked.

**Acceptance:** A reproducible comparison table identifies the best existing bag or documents why none is sufficient. The raw bags remain untouched.

### Task 2: Reconstruct field geometry from the selected bag

**Owner:** Codex orchestrator in `/home/robotica/.codex/worktrees/phase2-reconstruction-perception/GeoZigZag`; preserve its current diff and do not touch DeepSeek's perception worktree.  
**Files:** Existing `geozigzag/field_survey/` implementation and task-scoped replay adapter/output only after ownership and artifact-path checks.  
**Inputs:** Selected rosbag, calibration, Odom, and TF; no GNSS, simulator ground truth, or expected dimensions.

- [ ] Reuse the existing adapter and estimator; record exact bag/calibration/source hashes and output schema.
- [ ] Reconcile valid RGB-depth observations and exact-time camera-to-local-odom transforms. Report rejected frames and their reasons.
- [ ] Estimate orientation, offsets/separation, support length, coverage, residuals, and uncertainty without selecting a family by expected scene geometry.
- [ ] Classify endpoints as observed/inferred with evidence and uncertainty; do not promote image/segmentation/occlusion boundaries as physical terminals.
- [ ] Compare competing models and stop with an explicit abstention if model identity, endpoints, or pose consistency remain ambiguous.

**Acceptance:** A machine-readable local-metric reconstruction and review visualization are produced only when the evidence supports them. Otherwise, handoff states the specific missing observation and invokes Task 1's capture fallback.

### Task 3: Verify planner contract in parallel

**Owner:** DeepSeek (manual activation), worktree `/home/robotica/.codex/worktrees/phase2-reconstruction-planner/GeoZigZag`, branch `phase2/reconstruction-planner-adapter`.  
**Files:** Only the ownership list in `deepseek/PLANNER-INTEGRATION-001.md`; keep estimator, payload, and planner core read-only.

- [ ] Verify `row_anchor`, `lane_count`, and `crop_walls` semantics against implementation and documentation.
- [ ] Reuse the existing payload/adapter path when correct; otherwise add only a minimal local-metric adapter and synthetic contract checks.
- [ ] Preserve every ordered waypoint with yaw/action/phase, and round-trip local XY through the planner API using a neutral synthetic origin.
- [ ] Do not consume a real rosbag, ground truth, GNSS, or Gazebo state; do not generate a real mission until Task 2 geometry is accepted.

**Acceptance:** DeepSeek returns a reviewed diff/handoff with exact tests, units, assumptions, and limitations; no main merge or commit is required for this phase.

### Task 4: Freeze geometry and create a real mission

**Owner:** Codex orchestrator after Tasks 2 and 3 pass.  
**Inputs:** Accepted reconstruction plus the verified planner adapter contract.

- [ ] Require a complete, defensible field model, observed/inferred endpoint status, uncertainty, and independent review.
- [ ] Serialize planner input from the accepted reconstruction; calculate and record its SHA-256 before planning.
- [ ] Generate a mission using the planner's actual semantics; preserve ordered yaw/action/phase waypoints and wall collision constraints.
- [ ] Validate entry pose, row/lane feasibility, endpoint/turn geometry, robot clearance, complete waypoint order, and all stopping limits in a nonmoving/offline check.

**Acceptance:** Mission and geometry hashes, validation report, and predicted route are reproducible; no fabricated geometry is substituted for missing evidence.

### Task 5: Validate and execute in isolated Gazebo

**Owner:** Codex orchestrator (simulation only); independent reviewer validates the run evidence.  
**Inputs:** Frozen mission and geometry from Task 4.

- [ ] Verify isolated ROS domain/Gazebo master, no physical bridge or competing controller, safe start pose, live sensor freshness, motion limits, stop/abort handling, and bounded cleanup.
- [ ] Execute only after the mission feasibility and runner safety checks pass; preserve the immutable mission and record Odom/TF/events/commands in a new rosbag.
- [ ] Compare the recorded path and waypoint events with the planned route; report cross-track, heading, timing, completion, stop evidence, and limitations.

**Acceptance:** Bag integrity and mission completion are independently verified; any safety stop, missing TF/sensors, or unverified stop is reported as incomplete, with all artifacts preserved.


## User scope update — 2026-12-08

The first working prototype may use provisional assumptions for noncritical planner inputs. The row start and inter-row spacing must remain detected from RGB-D/Odom/TF; measured values, uncertainties, and assumed values must be clearly separated. Do not claim that the standard estimator accepted the current two/three-mode geometry. A separate pilot candidate is under independent review; if accepted for this limited purpose, keep the first mission within its 3.515 m common observed span and verify planner/footprint feasibility before Gazebo movement.
