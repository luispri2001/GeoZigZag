# GZZ-P28 | Practical pose and rapid transverse survey

Input: four GZZ-P27 captures. Base a7d398e. Use unchanged Phase 2.7
paired timestamps (baseline TF processed and sidecar covered), immutable
camera data, height band, observation fit and planner gates. All candidate
poses use only local wheel speed, IMU and static extrinsics. Baseline yaw
and position initialize the local gauge once. No geographic input.
Evaluate (1) midpoint twist integration with mount-corrected relative IMU
heading, (2) a planar 30 Hz EKF with forward speed and IMU yaw rate,
(3) the same EKF with relative heading. Filter variances are frozen engineering
assumptions for this noiseless simulation; comparison with Wildboar is topology
only, as neither ZED twist nor the deployed 15-state node is replayed.
No travel multiplier. Drop stale samples. Process sensor packets only once
received, and select poses at or before exposure and image receipt.
Keep sensor estimates and fitting separate from world pose and crop truth.
Report matched-frame errors, no fitted trajectory alignment. Frozen feasibility
screen for moving to unseen scenes: candidate XY RMSE <=0.25 m,
yaw RMSE <=5 deg, three correct walls for each development capture, and
inferred mission centreline clearance >=0.30 m. If at least one qualifies,
freeze it and run two unseen profiles, one wider and one asymmetric, for
oblique plus 2 m transverse and full. Do not select or tune using held-out
results. Condition the planner on externally supplied field bounds and
score against actual crop boxes and headland polygons. No adaptive actuation.
Use an isolated local domain, no physical access.
