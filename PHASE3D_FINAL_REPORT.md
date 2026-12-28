# Phase 3D consolidation and experimental validation

## Decision boundary

This report covers deterministic simulation, offline replay and synthetic tests. The reproducible unit is a versioned attempt, including the scenario, launch, acquisition, configuration, interventions and outcome. The [ledger](PHASE3D_EXPERIMENTAL_RESULTS.csv) retains failures. The [manifest](PHASE3D_BASELINE_MANIFEST.md) gives exact paths, commands and input hashes. [Future work](PHASE4_TECHNICAL_HANDOFF.md) remains a proposal. No robot access, physical acquisition, new controller, probabilistic model, scientific campaign or release merge took place.

## Recovery and lineage

Recovered the published consolidation branch at a033402, outstanding offline comparison work and completed subagent work. No active simulator or unfinished E03 C was found at recovery. The nine D-NAV recordings contained five completions and four unsuccessful attempts. The original workspace and independent branches remained separate. The frozen [historical study](experiments/phase3d/NEON_6404b88.md) and [technical audit](experiments/phase3d/AUDIT_74226fd.md) are provenance, with different code and denominators. Their 12 primary scenarios, earlier failed starts and today's attempts cannot be pooled. The [historical clearance audit](experiments/phase3d/CLEARANCES.md) retains the full twelve-scene comparison.

| Revision | Change or evidence |
|---|---|
| ee2bcac, 74226fd, 6404b88, d330f44 | Studio baseline, independent audit, frozen experiments and integration |
| d12d6e4, 0d4e67c, 6c1d14b | Gate, relative observability and bounded exterior policy |
| 7c1ebff, 13a6df2, 5f28592, a033402 | D09 and D-NAV controls, adaptive replay and recovery checkpoint |
| aaed45b, 1d2ac2c, e86270a | Lateral peaks, map-axis guard, live action window and changed start |
| 5941274, 9fa7abd, abb22d4, 86d99f4 | Scientific handoff, ablation, archive ledger and pinned regression |

The survey and navigation changes keep the original GPS planner and standard Nav2 stack. Frozen replays stage archived estimates and check actual exported bytes. Live runs start from sensor observations. A nominal field length enters evaluation and the explicit D12 operator control only. Ground truth poses, stem coordinates and contacts are evaluation channels. Scene generation necessarily uses scene parameters.

## D-NAV and navigation error attribution

Within each historical triplet the source session, GPS bytes and normalized captured Nav2 settings matched. A uses 3.5 m and traversal weight 2, B uses 1.8 m and weight 2, C uses 3.5 m and weight 0. No corner or agriculture rewrite. E03 used 45 GPS points, E10 101 and D06 71. Corresponding A/B/C goal counts were 10/14/10, 22/30/22 and 16/22/16. Exact hashes are in the ledger. Only E03 forms a complete, registered three-way comparison on 5f28592.

All lengths below are millimetres except time. Geometry is lateral row MAE. GPS is agricultural waypoint RMS relative to surveyed-world aisle centers. Registration is maximum map residual after translation. Global and local are the largest absolute normal offsets of the matched ThetaStar revision and controller reference from the GPS leg. Track and ref are RMS distances from the estimate to each reference, respectively. EKF is position RMS relative to synchronized truth. XTE is truth RMS relative to GPS on matched agricultural legs. Aisle is the mean of per-aisle ground-truth centerline RMSEs. These dependent quantities use different supports and cannot be subtracted as a variance decomposition.

| Run | Geometry | GPS | Reg | Global | Local | Track | Ref | EKF | XTE | Aisle |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| E03 A |18.4|21.6|1.00|210.5|216.5|14.6|19.1|3.2|77.9|94.1|
| E03 B |18.4|21.6|0.76|122.5|124.8|15.7|20.2|2.0|38.8|48.9|
| E03 C |18.4|21.6|0.90|56.3|61.7|14.4|17.3|2.3|12.8|32.3|
| E10 B |6.1|8.6|0.78|157.9|163.4|16.6|21.6|2.3|25.8|31.3|
| D06 A |5.2|4.4|0.66|229.4|248.2|9.1|13.9|2.9|96.2|109.6|
| D09 M1c |5.3|5.2|0.82|235.9|255.9|10.6|14.2|3.0|100.5|118.2|

The comparison uses action feedback and unique goal endpoints within 60 mm, local references up to 500 ms old and truth within 10 ms. Headlands and unmatched samples remain outside directed-leg scoring. E03 A/B/C matched 1115/1310, 1210/1410 and 1129/1289 estimates in the diagnostic association. The transformed controller plan is a reference. The executed motion is measured by world poses. See [method and topics](experiments/phase3d/REVALIDATION.md) and `R/dnav_D01_final/comparison.png`.

| E03 | Action s | Minimum coverage fraction | Disk / polygon / hull mm | Angular command TV per s | Stem rows |
|---|---:|---:|---|---:|---:|
| A |130.9|0.9998|−0.4 / 8.4 / 143.8|0.0737|0|
| B |140.9|0.9999|56.9 / 68.7 / 204.8|0.0880|0|
| C |128.8|0.9998|59.8 / 70.3 / 206.1|0.0642|0|

B reduced E03 mean aisle RMSE by 48.0% at +10.0 simulated seconds, with more angular command variation. C reduced it by 65.7%. The global departure already exists before the controller tracks it. Closely following references and comparatively small localization errors support a major planning contribution, with residual tracking, sampling and geometry effects. They do not prove exclusive causation. The inflation-only maps provide no meaningful obstacle-cost challenge. C remains a diagnostic. Removing the cost term could eliminate a useful preference for clearance on populated grids.

### Failed arms and geographic protection

* E10 A and D06 C had registration residuals 3.585 and 6.448 m. The recorder found 42,109 and 19,945 stem contact rows, grouped into 21,391 and 18,778 contiguous sequences. These are simulated contact records, not counts of individual impacts. URDF hull minima were −153 and −63 mm. E10 A logged one goal success while the cancelled executor reported zero. Preserve both sources. These attempts cannot measure nominal controller error.
* The earliest global odometry differed from truth by about +38.67° at 11.8 s and +82.97° at 11.6 s respectively. The next samples about 100 ms later were aligned. Converted goal axes retained approximately the early rotations. A startup race involving navsat_transform and the initial EKF orientation is plausible. This does not isolate a particular message or prove a cause. The original operator-edited B12 also failed registration at 2.765 m despite 14/14 goals and zero recorded stem rows.
* The executor now compares converted targets with ENU displacements before dispatch, allowing arbitrary translation and rejecting residuals above 10 mm. A single target requires auxiliary probes. Offline this rejects all three incompatible captures. It does not repair localization, validate absolute origin, continuously detect drift or prove that one-dimensional missions excite both axes. Preserve GNSS and cancellation checks.
* E10 C registered correctly but stalled on goal zero after a local clear. D06 B stopped on the GNSS validity/freshness monitor after about three simulated seconds, with zero completed goals. The bag held 60 valid fixes with roughly 0.20 s maximum intervals. Recording on a different subscriber does not establish timely executor receipt. No evidence justifies relaxing the monitor. Neither failure recorded stem contacts.

### Goal zero and D09

All D09 arms replayed the same 175-point mission. M1a stopped after local clearing. Substituting a one-second wait for local clearing in M1b moved the stall to the global recovery. M1b_global replaced both empty-map clears and retained control activity but still failed to complete goal zero after repeated progress failures. This weakens a single-cause explanation based on clear services or yaw alone. M1c used local wait and 0.15 m distance-triggered replanning, completing 40/40 goals and 7/7 aisles in 514.0 simulated seconds. The E10 M1c control completed 22/22 at 68.6 mm aisle RMSE. The stateful goal checker can latch position before heading converges. Fourteen short TF future extrapolations in M1c and non-real-time scheduling remain confounders. See [control details](experiments/phase3d/REPORT.md).

The D09 legacy disk gap of −9.7 mm uses center distance. Over 102,800 poses in the action window at up to 5 ms spacing, adding stem radius gives −18.74 mm. The oriented historical Nav2 polygon reaches −10.79 mm. The 0.425012 × 0.298002 m collision-model hull remains +126.78 mm clear. Zero physics stem records occurred. Two conservative envelopes overlap. This is a geometric warning even though the simulator did not report contact. The hull is a projected model, and the sampled test cannot exclude collisions between samples, payload effects or 3D vegetation contact. Keep the 50 mm diagnostic band separate from certified clearance. No reduction of margins is justified.

## Observability and active return

The old origin-dependent check could prevent confirmation after advancing into range. The fixed predicate tests 0 < end + 0.85 − observer projection < depth limit per observation, preserving the forward direction, finite visible returns, reliable fit, terminal crop on each row, positive ground beyond and continuation veto. The fitter transforms local FLU clouds by their poses once. Longitudinal scoring consumes points already in the common first-view frame. Across 217 archived observations the worst XYZ discrepancy was 1.396 µm. Three rigid frame changes per scene preserved evidence and decisions. The synthetic 18 m case confirms when visible after advancement, independently of translation and rotation. No missing return counts as ground.

The default window remains 44 views, 13 m and 300 s. The explicitly enabled exterior survey has 80 views, 35 m and 700 s. It seeks the nearer outside row, checks straight swept movements, reserves return distance, rechecks geometry and requires a return within 0.18 m longitudinally of the flank origin. Return means near the starting headland, without requiring the same lateral position or yaw. Estimates use the shared 75th-percentile far projection minus the median start. Extent errors below use projection of fitted extents on the true field axis and therefore differ from shared length error.

| Survey | Nominal m | Estimate m | Ground points / views | Views | Travel m | Survey hull min m | Outcome |
|---|---:|---:|---:|---:|---:|---:|---|
| D10 |12|11.579|10/2|9|1.834|1.692|Confirmed, survey only|
| D10b |13.5|13.013|0/0|9|1.819|1.691|Indeterminate|
| D10b stride 1 |13.5|13.391|0/0|14|4.370|1.483|Indeterminate|
| D10b adaptive |13.5|13.459|29/2|23|11.372|1.020|Confirmed and returned|
| D11 gate |18|15.247|0/0|14|4.382|1.622|Planning refused|
| D11 adaptive11 |18|17.703|15/1|37|21.446|1.061|Confirmed and returned|
| D11 repeat11 |18|17.801|35/2|39|23.155|1.041|Confirmed and returned|
| D11 shifted11 |18|17.765|32/2|39|23.630|1.063|Confirmed and returned|
| D12 B12 |18|14.836|0/0|14|4.379|1.616|Operator supplied 18 m, invalid registration|

These survey windows had zero recorded crop contacts. Coverage of the complete motion outside the first and last observation is a separate question. D10b shows why an apparently accurate dense estimate still cannot authorize a turn. In D11 gate the far extent fell 2.165 m short. In adaptive11, repeat11 and shifted11 the corresponding errors were −0.274, −0.213 and −0.215 m. Initial lateral and heading settings changed together from −0.15 m and −4° to +0.25 m and +6°. These are correlated tests on seed 2111. Terminal spread reached 1.781 m on repeat11. Confirmation of a shared end does not certify every row.

At view 14 of adaptive11 there were zero in-range views and the estimate was 14.812 m. Evidence at view 27 survived the return through view 37. The final estimate produced 87 GPS points offline. That run sent no action. In zero-based NPZ order, views 23 and 24 each supplied one terminal return for row two, 25 supplied both for row three, and 26 supplied all 15 ground points. No individual view confirmed the field. Removing any one of these four changed the result to indeterminate with both fixed and refitted geometry. In repeat11 only index 27 was critical, in shifted11 indices 23 and 27, in adaptive D10b index 16. The omission analysis holds the acquired sequence and fit-selection rule fixed. It cannot predict how a live policy would resample. Point counts within one image do not establish independent evidence. No threshold was changed to obtain these outcomes.

## Protected integral validation

On the same irregular 18 m field (seed 2111, pitch 1.08 and 1.15 m, −12°), auto11 used the adaptive scan and guarded12 used a separately acquired near-headland scan and explicit edit. Both used distance-both. These differ in several factors, so the following comparison cannot isolate a spacing effect.

| Measured simulation output | D11 auto11 | D12 guarded12 |
|---|---:|---:|
| Observed / commissioned length m |17.797 / 17.797|15.136 indeterminate / 18 manual|
| Views / travel m / survey wall s |39 / 23.170 / 206.211|14 / 4.390 / 60.126|
| Survey hull minimum m |1.041|1.621|
| Row MAE / pitch MAE mm |17.4 / 3.1|15.9 / 6.5|
| Bearing error deg |−0.272|−0.261|
| GPS points / target spacing m / goals reached |87 / 1.8 / 24 of 24|89 / 3.5 / 14 of 14|
| GPS RMS / map residual mm |30.5 / 1.545|33.4 / 1.905|
| Global / controller reference peak mm |101.4 / 114.3|280.1 / 298.4|
| Estimate to global / local RMS mm |13.6 / 17.4|13.7 / 17.1|
| Localization / executed GPS XTE RMS mm |2.88 / 27.77|3.03 / 109.49|
| Mean aisle RMSE mm |38.7|114.4|
| Aisles / minimum coverage fraction |2 of 2 / 0.9999|2 of 2 / 0.9999|
| Action s simulated / whole trial s wall |298.4 / 530.81|257.3 / 345.52|
| Disk / polygon / hull minimum mm |124.7 / 135.1 / 272.2|−17.7 / −7.5 / 129.5|
| Execution poses / recorded stem rows |59,680 / 0|51,460 / 0|

Both original mission, execution and captured YAML triplets matched internally, with corresponding 24 and 14 success messages. Both produced all four export formats. The fresh D11 near and far extent errors were −0.182 and −0.205 m. The planned far turn reached field x = 9.557 m for a nominal end at 9 m. Two views supplied 31 positive ground returns. Removing index 27 alone defeated confirmation under both ablations. The earlier unprotected truncated D11 failure remains relevant. The successful action does not erase the observability risk. D12 had zero in-range views and required the recorded confirmation. Both runs logged 68 control-rate misses and respectively seven and nine TF extrapolation messages. No real-time guarantee follows.

## Protected navigation controls

Replayed the invalid E10 A and D06 C registrations and the early D06 B GNSS interruption under e86270a. Original failures stay in the denominator of their own cohort. The paired input locks differ from the original controls only by runtime commit. These are supplementary controls, not a fully randomized replication. Correctly registered E10 C already provided a valid stall observation.

| Control | Goals | Action s | Aisle RMSE mm | Global / local peaks mm | EKF to global / local RMS mm | Localization / truth XTE RMS mm | Disk / polygon / hull mm |
|---|---:|---:|---:|---:|---:|---:|---|
| D06 A historical |16/16|203.1|109.6|229.4 / 248.2|9.1 / 13.9|2.9 / 96.2|−23.6 / −13.9 / 125.8|
| D06 B protected |22/22|217.3|46.2|120.1 / 128.6|10.0 / 14.7|2.5 / 42.1|91.2 / 93.2 / 232.9|
| D06 C protected |16/16|205.2|16.1|67.4 / 74.4|13.4 / 16.7|2.1 / 16.6|140.9 / 156.6 / 288.8|

All three listed D06 traversals visited 3/3 aisles with minimum fraction 0.9998 and zero stem rows. Angular command variation per second was 0.0639, 0.0834 and 0.0794. B and C retained the original GPS RMS of 4.4 mm, with 0.658 and 0.689 mm registration residuals. The two protected arms change both spacing and weight relative to each other. A cross-version pattern supports investigating both factors, without establishing an obstacle-aware optimum.

E10 A under guard now registered to 0.883 mm and still failed after local clearing with 0/22 and no crop contact. In `R/guarded_D02_A_goal0.json` 624 synchronized estimates had median localization distance 0.655 mm. Four samples met both position and heading tolerances. There were 28 follow-path abort markers and no nonzero upstream velocity after the estimated clear time. Two residual downstream nonzero samples remained. Time interpolation is approximate. This does not establish a missed checker update. E10 B reached 30/30 in 324.0 s with 31.3 mm aisle RMSE, versus 22/22 in 307.6 s and 68.6 mm with M1c_control. Their disk/polygon/hull gaps were 73.5/76.5/220.2 and 24.5/40.4/172.7 mm. The behavior trees differ. E10 has no valid three-way precision ranking.

## Regular-field control and accounting

D04 auto04 used the same protected candidate as auto11, including adaptive eligibility, on seed 2103, 7 m, 1.08 m regular pitch, +88° field, −1.10 m lateral spawn and +24° yaw. Near-headland evidence sufficed in 13 views and 3.458 m, with 13 ground points across two views. The observed length was 6.922 m. Row MAE was 9.0 mm, GPS RMS 9.3 mm and registration 0.746 mm. All 14 goals from 45 points and both aisles completed with minimum coverage fraction 0.9999. Mean aisle RMSE was 22.6 mm and GPS truth XTE RMS 19.6 mm. Action duration was 136.5 simulated seconds, total wall time 222.06 s. Disk, polygon and hull minima were 143.1, 160.4 and 293.0 mm. Zero stem records occurred.

The two directed protected blind integral trials completed 2/2 with 38/38 goals and 4/4 aisles. The protected assisted control completed 1/1. This is a feasibility demonstration with very small denominators. Across all 39 consolidation records there are ten stationary anchor checks, seven survey-only provisional geometries, one planning refusal and 21 navigation attempts. Of these 21, 13 returned completion, 12 also passed registration and eight failed execution or watchdog checks. One of the 13 completions was geographically invalid. Two failed attempts produced simulated contacts. Frozen replays, different revisions, recovery tests and edits prevent interpreting the aggregate as a deployment success probability. A rejected or unobserved endpoint is never counted as completed coverage.

## Regression and consistency

* Recovered logs contain 635 Python/ROS passes and browser runs of 22 and 8 passes. The later full run in regressionPinned.log recorded 662 passes, zero skips. The first 661-pass run had an optional checkout-dependent skip, now removed by using the repository assessor. A subsequent offline-only teardown fixture exposed early caching of shifted11. After the fix at 4d79bf2 all 45 Phase 3D tests passed, including this new case. These suites overlap.
* All ten stationary checks recorded one GNSS/IMU view and zero survey travel without a mover invocation. These establish cold-start behavior only. Neither those checks nor the synthetic gate fixtures establish continuous sensor health in the field.
* The final ledger uses the finalized attempt records and action timestamps. Earlier frozen-window classifications and the provisional shifted11 cache remain archived. Inspect raw logs when the executor reports an operator cancellation caused by the harness. No simulation needs to be rerun to recover the metrics.

## Baseline selection, transfer limits and readiness

Keep the original fixed sweep, gated fixed sweep and adaptive flank policy distinguishable. Use the protected deterministic survey with stride 3, 15 m maximum depth, explicit adaptive budgets and mandatory return for the next simulation comparison. Use 1.8 m goal spacing and traversal weight 2 with distance-both only on the tested empty maps. Keep the 3.5 m reference and zero-weight diagnostic. This is a versioned experimental choice. Defaults for the physical fleet remain unchanged. The E03 accuracy and clearance gains and the protected D04/D11 trials support it, while time, angular variation and occasional stalls argue against a universal recommendation.

| Corrected or contained now | Remaining experimental limit or prerequisite |
|---|---|
| Relative range and common cloud frames, archived frame checks, endpoint abstention | Simulated registered depth is a simplified ZED 2i proxy. A 15 m clip does not imply usable 15 m returns. Stereo texture, illumination, invalid pixels, calibration, occlusion and canopy motion need measured characterization. |
| Cold-start anchor wait, cancellation, stale-fix inhibition and ENU preflight | Simulated GNSS and IMU are quasi-ideal. Multipath, RTK transitions, mount bias, clock drift and a rotated initial datum need independent tests. The guard contains inconsistent targets without diagnosing the startup cause. |
| Finite-radius replay, separate contact records, distinct envelopes | Static generated maize with gaps and simplified rigid stem collisions cannot represent leaf interactions, damage, deformability, uneven ground or wheel slip. Measure payload and perimeter on an authorized unit before transfer. |
| Instrumented global and local references, bounded watchdog and stock BT variants | All 42 extracted costmap streams reported zero occupied and unknown cells. Inflation alone cannot perceive plants. The inactive voxel configuration in `experiments/phase3d/voxel_arm.py` is unvalidated. Require observed sensor topics, transforms, freshness, clearing, obstacle-stop tests, command arbitration and independently verified stop behavior before populated-map or physical use. |
| Hash-locked inputs, action clocks and finalization guard | Recorded wall time, callback ordering, TF warnings and progress stalls are runtime dependent. Fixed seed does not imply identical simulated time series. Sampled clearance and command variation cannot certify safety. |

For a future review see [inhibited commissioning requirements](experiments/phase3d/JABALI.md). That historical procedure pins an earlier revision. Requalify the protected executor and deployed dependencies before any hardware decision. The baseline is ready for offline comparison and independently reviewed simulation design. It remains unsuitable for unattended real operation. The [technical handoff](PHASE4_TECHNICAL_HANDOFF.md) separates reusable acquisition, planning and evaluation interfaces from proposed uncertainty, risk, view selection and stopping modules. No Phase 4 method or 1,050-run campaign has been started.
