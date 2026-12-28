# Phase 3D continuity log

Branch `phase3d/consolidation`. Preserve the original audit and experimental branches.
The integration at d330f44 contains 74226fd and 6404b88. d12d6e4 gates planning
and dispatch on longitudinal evidence or recorded operator confirmation.
Offline replay confirmed D01–D10 and withheld D11/D12. No live validation yet.
The recovered runner stages a blind archived session and requires identical GPS bytes.
D01_r2, D02, D06 and D09 matched offline. Use the existing 2 TB consolidation
directory, never overwrite a run. One Gazebo, domain 221 on localhost, no hardware.

## Recovery on December 27

C2 UI, C3 clearance and C4 GNSS resumed in separate worktrees after quota interruption.
The main worktree remains untouched. Follow the earlier REPORT.md ownership split.
Neon's historical D09 analysis reports 980 s of command silence after local clearing
and a 1.675 rad heading error. The causal mechanism is unverified in a new run.
Next run M1a on D09 with bounded monitoring, then isolate costmap recovery and Goal 0.
Compare D01/D02/D06 at (3.5,2), (1.8,2), (3.5,0) before selecting any configuration.
In parallel extend endpoint observability and safe adaptive views for D10/D10b/D11/D12.
M4a needs ten cold starts on D04/D11. A complete representative campaign precedes
separate robustness arms. A safe refusal never counts as a completed mission.
No experiments active at recovery. Neon could independently check planner attribution
from captured bags once available. No external agent launch required.

## M1a live checkpoint

Published d3d2b16. M1a started from 7c1ebff at nav/e2e/D09_rows8_reg_wide_M1a,
replaying D09's GPS bytes from the estimated end of survey. All requested topics
subscribed. Goal 0 was (-0.03, 0.24) in map. Progress failure after 29.44 wall
seconds, local clear and repeated FollowPath aborts reproduced. Await bag analysis.
The running API reports current_waypoint, whereas completed_goals is terminal.
Use the live key for the 120 s guard. M1b substitutes a one-second Wait at both
empty local clears only. M1c additionally triggers replanning after 0.15 m of
translation (the progress radius), retaining the original goal tolerances.
These simulation-only trees do not apply to a sensor-backed costmap.

## Recovery isolation and GNSS

13a6df2 integrates the C4 anchor gate. M1a completed as a watchdog cancellation
at 0/40, zero crop events, 574 EKF samples, 0.788 mm registration residual,
controller exit -9. No matched aisle legs. M1b at 13a6df2 reproduced progress
failure, then the stock Wait completed and FollowPath resumed accepting plans.
M4a uses --survey anchor to stop after the first anchored RGB-D frame without
translation. --survey recon limits tests to perception. D10b_depth_boundary
shares D10's seed and changes only length, --stride 1 changes sampling only.

## Frame invariance and recovered components

Integrated C3 as 3bfab15 and Studio as 9e2661e. M1b resumed control after the
local failure but the next global clear blocked ComputePathToPose instead.
95 stop deadline errors were from planner_server, exit -9. Isolate global
clear on empty maps too. M4a running serially from detached 5f28592, then M1c.
The operator's 18 m translated counterexample reproduced before the fix.
Seven endpoint tests now pass. On all 14 archived D11_r2 frames the maximum
absolute XY difference between active_fit(local, pose) preprocessing and the
survey cloud is 9.45e-7 m. No second pose transform belongs in assess.
Replayed usable archives D01–D10 remain observed. D11_r2 and D12 have zero
in-range views and zero ground points beyond. Live flank validation pending.

## Adaptive implementation

Published 0ca6d71 including 0d4e67c, C2, C3, C4 and the Goal 0 evaluator.
The opt-in --adaptive simulation arm retains the existing bilateral readiness
test. If the end remains unverified, choose the nearer exterior, check each
translation against fresh depth and reserve return travel. Refit after each
view. Require the end to remain confirmed after returning to the headland.
The independent budget ceiling is 80 views, 35 m, 700 wall seconds, with a
0.85 m single-step cap. No fixed field length, ground truth or camera extension.
58 targeted offline tests passed. Next run D11 --survey recon --adaptive.

## Cold starts completed

M4a from 5f28592 passed 10/10 stationary first views, five each on D04
and D11 (anchor/e2e/*M4a*). All used gnss_imu, a geographic anchor and a
finite pose, with no mover invocation. This does not estimate reliability
on real hardware. M1c running. D11 adaptive11 queued after M1c at 6c1d14b.
For the newly observed global-clear failure use --arm recovery-both as an
isolated comparison against M1b. Exclude sensor-backed maps from these arms.

## Analysis and regression checkpoint

M1c passed Goal 0 with unchanged 0.06 m / 0.12 rad goal tolerances and
20 s progress allowance. Await the complete trajectory. D-NAV A/B/C queued
after adaptive11 in detached 5f28592. Each run writes an independent analysis
directory. Require identical exported and dispatched GPS bytes, source,
commit and normalized parameters across the triplet. Validate recorded
spacing and traversal cost. Compare against all recorded reconnaissance poses.
Studio browser regression initially had six ambiguous saved-run selectors.
e292783 scopes those tests to the panel containing surveyRunSelect. All 22
tests passed on rerun including manual and automatic planning. Historical
rosbag browser tests and the complete Python suite are separate and running.

## Operator procedure

Published 11eed3c. The eight additional archived browser cases passed, including
the raw Roundtrip 1 offline replay and structured manual editing. This brings
the browser total to 30/30. Inputs remained separate from the new jobs.
JABALI.md pins the consolidation checkpoint, waits for the anchor before any
stationary frame and distinguishes physical measurement from simulation.
The real acquisition freeze remains in effect.

## Archive-wide coordinate checks

The Python/ROS suite launched at 676a5ea finished with 635 passed in 286.44 s.
Later paired/survey tests passed separately (10). frame_check reproduced
the active_fit preprocessing over 217 NPZ views across all twelve usable
historical sessions. The maximum absolute XYZ discrepancy was 1.396 micrometres.
Three rigid frame changes per scene preserved all evidence counts and decisions.
Saved in rigid_frames.json. Reproduce with python3 -m experiments.phase3d.frame_check
followed by the individual run directories. M1c passed goal 25 of 40 at this checkpoint.

## M1c completion

M1c 40/40 goals, 7/7 aisles, zero recorded contacts, mean aisle RMSE
118.2 mm. All 102800 execution poses give minima −18.74/−10.79/+126.78 mm
(disk/Nav2/URDF including stem radii). 4838 of 5141 estimates associated
to directed legs, registration residual 0.815 mm. Fourteen 1–2 ms TF future
extrapolations. See REPORT.md. M4a complete and inactive voxel generator
published at 3475e60. adaptive11 reached lateral convergence at view 14,
14.812 m estimated, zero in-range views. Exterior survey in progress.

## adaptive11 completed

D11 at 6c1d14b confirmed 17.703 m automatically and returned to the near
headland, 37 views, 21.446 m, 185.893 s, minimum URDF gap 1.061 m, zero
contact rows. One view supplied all 15 ground returns. See survey/e2e/
D11_long18_beyond_sensor_blind_adaptive11 and REPORT.md. Replay generated
87 GPS points with no dispatch. D-NAV started D01 A at 5f28592. Next
check every triplet against paired_metrics, then run D10, D10b (both
strides), D12 and the remaining recovery arms before selecting a candidate.

## December 28 recovery

Recovered a033402 and the uncommitted lateral peak / triplet tools. All
three worker branches finished. No simulator remained active. Nine D-NAV
attempts completed including four failures. E03 C reached 10/10 with
32.3 mm mean aisle RMSE. D02 A and D06 C failed map registration at
3.585 and 6.448 m with contact records. Do not pool them into tracking
results. D06 B stopped on stale/invalid GNSS, D02 C stalled at Goal 0.
B12 completed with a manual 18 m edit. B11_gate rejected as required.
repeat11 running at a033402 to assess sensor evidence reproducibility.
Next guard ENU consistency before dispatch, test changed starting poses
and validate automatic end-to-end operation. No Phase 4 implementation.

## Protected validation checkpoint

Runtime e86270a on the isolated checkout. 1d2ac2c rejects misaligned
map axes before dispatch. Historical B12, although 14/14 after an operator
edit, failed registration at 2.765 m. Preserve it as invalid. Analysis
9fa7abd confirms adaptive11 loses confirmation on omission of NPZ 23,
24, 25 or 26 independently, with either fixed or refitted geometry.
repeat11 yielded 17.801 m, 35 ground points in two views, critical view
27. shifted11 yielded 17.765 m, 32 in two views, critical views 23 and 27.
Both returned in 39 observations, no recorded contacts during observation
windows. Guarded D12 underway. Next run the blind D11 full pipeline,
then recover the invalid D02 A and D06 C registrations as separate controls.
Original D-NAV locks verified. Preserve old failures. No Neon work required.

## Integral validation in progress

At 86d99f4, regressionPinned.log records 662 passes, zero skips. Earlier
regressionFinal.log contained one conditional skip before the local test
was pinned. D12 guarded12 at e86270a used explicit 18 m operator input,
14/14 goals and 2/2 aisles, 114.4 mm mean RMSE, 1.905 mm registration
and zero stem rows. auto11 observed 17.797 m, 31 points from two views
and returned at view 39. Dispatch began with 24 goals. Await completion,
then compare protected navigation controls and the regular D04 pipeline.

## D11 integrated result

auto11 completed 24/24 from 87 points, all four exports, registration
1.545 mm, aisle RMSE 38.7 mm, disk/polygon/hull 124.7/135.1/272.2 mm,
zero stem rows. Index 27 remained critical. Total 530.81 s wall. Protected
E10 A replay started after clean simulator teardown. Complete remaining
controls, verify ledger regeneration and publish without merging.

## Protected navigation controls

E10 A recovered valid registration, then stalled after the local clear.
R/guarded_D02_A_goal0.json reports zero nonzero upstream commands after
the estimated clear. D06 C and B completed at 16.1 and 46.2 mm respectively
without contacts. Input locks differ from the archived A only by commit.
D04 regular full trial is the last simulation. Next freeze its metrics,
regenerate the ledger in a second clean cache and verify the remote branch.

## Stop point after Phase 3D

Protected runtime e86270a, final offline tools 4d79bf2, branch
phase3d/consolidation. No active trial or delegated work. D04 completed
14/14 with 22.6 mm aisle RMSE, zero stem rows and 293 mm hull gap.
The two independent CSV builds matched byte for byte. The earlier preliminary
shifted11 cache is superseded, retained and documented. See PHASE3D_FINAL_REPORT.md
and PHASE3D_BASELINE_MANIFEST.md for paths, 39 outcomes, open issues and test scope.
Further work requires a decision on the next phase. No outstanding assignment
to Neon. Do not start research, deploy or merge automatically.
