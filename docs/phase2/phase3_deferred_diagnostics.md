# Phase 3 Deferred Diagnostics & Excluded Stale Artifacts

> Historical diagnostics. Local paths and worktree states below describe the laboratory at the time of those experiments.

Date: 2026-12-09
Former integration branch: archived as `phase2-wildboar2-robust-estimation-2026-12-10`.

This document preserves diagnostic findings explicitly parked outside the active Phase 2 scope (reconstruction → automatic parameter extraction → GeoZigZag planner integration → visualization).

## 1. Gazebo Turn-16 Controller Failure (Preserved for Phase 3)

- **Artifact directory:** `/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-PIPELINE-MVP-001/run-20261209T104632.117167Z`
- **Log / status:** `/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-PIPELINE-MVP-001/deepseek-handoff/exec-20261209T120000Z/pipeline.log`
- **Observed error:** `MISSION_FAILED: ControllerError: rotate waypoint 16 endpoint misses the planned position tolerance`
- **Context:**
  - Waypoint 16 is an in-place headland rotation anchor where `runtime_midpoint` policy resolves the pivot from live Gazebo odometry rather than prior-run tuning (`turn_adjustments_from_previous_execution_used: false`).
  - Historical attempt 019 (`GZP2-P2-PLANNER-PILOT-002/attempt-019/RESULT.md`) passed 24/24 with pre-tuned anchors at sequences `[16, 20]` (0.0099 m / 0.0097 m offset), whereas earlier attempts (014/016) also encountered waypoint-16 rotation tolerances.
- **Disposition:** Do **not** spend Phase 2 cycles tuning controller rotation anchors or relaxing the `0.02 m` / `0.03 m` / `0.03 rad` safety guards. Controller execution refinement and physical evaluation belong to Phase 3.

## 2. Autonomous Survey Depth Callback Gap (Parked)

- **Task & artifacts:** `GZP2-P2-DEPTH-TIMER-AB-009` (`/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-DEPTH-TIMER-AB-009/HANDOFF.md`) and validation `reviews/GZP2-P2-DEPTH-TIMER-AB-009-VALIDATION.md`.
- **Observed behavior:** Passive recorder/Gazebo load reproduced stale depth callback gaps (up to `1.367 s` even with timer off); exact DDS-vs-executor root cause remains open.
- **Disposition:** Autonomous exploration is outside Phase 2 scope (manual survey → recorded rosbag). Keep the `0.65 m` / `0.5 s` guards intact.

## 3. Intentionally Excluded Stale Worktrees

- `/home/robotica/.codex/worktrees/geozigzag-coordination/GeoZigZag` (`phase2/coordination-foundation`): contains 2026-12-04 coordination docs (`AGENTS.md`, `docs/coordination/phase2/*`, `2026-12-04` plans) superseded by `/home/robotica/.local/share/geozigzag/phase2/shared-coordination/` and the `phase2/reusable-pipeline` worktree. Not merged to avoid reintroducing obsolete instructions and tool constraints.
- `/home/robotica/GeoZigZag` (`main` dirty worktree): contains prototype WGS84 `measuredLaneControls` UI edits and unrelated `wb4_tools/wb4_zigzag.py`; left untouched. Phase 2 web UI integration uses native local-metric (`odom` XY, GNSS-free) endpoints and views instead.
