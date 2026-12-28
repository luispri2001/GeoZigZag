# Phase 3D consolidation

The [independent audit](AUDIT_74226fd.md) and [frozen campaign](NEON_6404b88.md) remain separate baseline records.

| ID | Owner | Dependency | Acceptance and evidence | Status |
|---|---|---|---|---|
| C1 | Root | Branch integration | Endpoint gate, GPS provenance, single simulator, campaign and final regression in geozigzag_phase3d_consolidation | [Closed report](../../PHASE3D_FINAL_REPORT.md) |
| C2 | Frontend | Branch integration | Studio states, live edits, responsive panel, legend, browser tests and screenshots in ui | Integrated |
| C3 | Offline validation | Historical runs | Twelve-scene clearance table, explicit margin, reproducible evaluator under experiments/phase3d | Integrated |
| C4 | Sensors | Audit safeguards | Fresh coherent GNSS/IMU gate, waiting, cancellation and cold-start tests under experiments/phase3b and tests | Integrated |

## Directed experiments on the consolidation branch

These are simulations. The unmodified D09 agricultural YAML (175 points,
SHA256 dcbbe91fad10d4bcb2e9fe26d53d31269b784979f7067c639b151e3e946ccff5)
produced 40 goals. Each run replayed the same sensor-derived start and
GPS export. The 1 Hz rate trigger in Humble was replaced in M1c by a stock
DistanceController at 0.15 m, the existing progress radius. All cases kept
the stateful goal checker (0.06 m, 0.12 rad), 20 s progress timeout,
RotationShim, RPP collision detection, costmap dimensions and velocity limits.

| Run | Commit | Single change from preceding arm | Outcome |
|---|---|---|---|
| M1a | 7c1ebff | Instrumented baseline | 0/40, progress failure then local clear, repeated aborts, controller shutdown -9 |
| M1b | 13a6df2 | Replace empty local clears with one-second Wait | 0/40, control resumed after failure, global clear then planner shutdown -9 |
| M1c | 5f28592 | Replan by translation | 40/40, 7/7 aisles, zero recorded crop contacts, 515.59 wall seconds in executor |

M1a and M1b show the failure moving from controller to planner after changing
the local recovery. They support a costmap currency problem. Neither directly
measures the internal InflationLayer flag. M1c avoided the progress failure
on this run. The subsequent M1b_global control still stalled at goal zero. The first
waypoint entered XY tolerance before yaw converged. The stateful checker
can latch XY, so simultaneous satisfaction in sampled EKF data is a separate
test from action success. Fourteen TF extrapolation messages requested data
1–2 ms ahead of the latest transform. Preserve these warnings in simulation
evidence and recheck timing before deployment.

Over 102,800 poses in the M1c action interval, including finite stem radii,
minimum gaps were −18.74 mm for the historical disk, −10.79 mm for the
historical Nav2 polygon and +126.78 mm for the URDF hull. The legacy
center-based disk metric of −9.7 mm excludes stem radius. Mean aisle RMSE
was 118.2 mm. Successful completion alone cannot establish acceptable tracking.
See the [historical envelope study](CLEARANCES.md) for model limitations.

Five D04 and five D11 cold starts at 5f28592 each recorded one stationary,
anchored gnss_imu observation and zero mover invocations. These runs
test view zero only. The archived rigid-frame check covered 217 views
from all twelve usable sessions. The maximum absolute XYZ discrepancy
between independently transformed local clouds and stored survey points
was 1.396 micrometres. Three transformed frames preserved endpoint decisions
and evidence counts. See PHASE3D_HANDOFF.md for ongoing experiments.

## D11 beyond the initial depth horizon

Live simulation at 6c1d14b, seed 2111. Use D11_long18_beyond_sensor_blind
with --survey recon --adaptive and a fresh output root. No length edit.
At view 14 the bilateral sweep converged laterally, with inferred length
14.812 m and zero views in range of the far headland. This was insufficient
for dispatch. The survey selected the nearest exterior side and processed
new stationary observations after each checked movement. At view 27 the
estimate reached 17.703 m. Four views were within range and **one** supplied
15 ground returns beyond the end. Terminal crop counts were 25, 2 and 2.
The evidence survived the return to the near headland at view 37. The
15 m depth limit and stride 3 were unchanged. The fitted end spread was
0.789 m. A shared observed end does not establish centimetric accuracy per row.

The 18 m nominal length was used only for scoring. Signed length error was
−0.297 m, bearing error −0.0244°, lateral MAE 3.66 mm and pitch MAE 1.08 mm.
Observed low-band support averaged 92.13% of 0.25 m bins. The survey took
185.893 wall seconds and travelled 21.446 m by estimated poses. Across
36,854 simulated poses between first and last view the minimum finite stem
gap to the URDF hull was 1.061 m. Zero crop contact rows were recorded.
Original and transformed evidence matched across all 37 views to within
1.404 micrometres in XYZ. Offline replay produced four export formats and
87 GPS waypoints, reduced to 14 or 24 Nav2 goals at 3.5 or 1.8 m. This was
a survey and offline planning experiment. No action was sent for this run.
