# GZP2-P21-MINIMUM-SENSORS-20261212

Freeze the three original Phase 2.1 full-data outputs and the production pipeline/configuration at develop 60fe6e66c4b2e8ed0001b885b7d8c9f9668b6fb1. Use only Straight, Roundtrip 1 and Roundtrip 2. Use immutable source DB3 files. No playback into ROS, physical execution, threshold changes or acceptance claims based on independent field truth.

Stage 1 audits topic payloads and changes only the named input family: drop RGB images (stock compatibility probe and direct depth adapter), drop GNSS, drop each odometry source, and retain ZED only as a pose candidate. For primary EKF removal also remove its world pose TF edges and use ZED as the primary adapter entry point while retaining wheel unless explicitly dropped. Separate recorded-producer dependencies from replay dependencies. A final intersection profile may combine ZED-only, direct depth and GNSS if independent results support it.

Stage 2 audits whether accepted RTK positions and independently framed orientation are sufficient to build camera poses without recorded odometry. Assess timestamp continuity, heading validity, IMU orientation/extrinsics, antenna lever arm and missing vertical/pose information. Permit a direct-pose reconstruction only when the required quantities can be justified without using reference odometry to supply them. Inspect whether a calibrated RGB-only ground-plane method has a trustworthy observed row/ground contact and metric geometry. Abstain from an unsupported surrogate and quantify the underlying observability limitations.

Compare automatic decision, physical source, axial orientation (3 degrees), spacing (0.10 m), anchor (0.25 m), wall/lane count, route Hausdorff distance (0.50 m), longitudinal endpoints (0.50 m) and clearance loss (0.05 m), following Phase 2.1 screening. Compare absolute metrics only in a common frame. A post-hoc rigid comparison, if used, must be labelled and never supplies pose to the reconstruction. Record missing outputs and stage errors explicitly. Existing planner and confidence gates remain unchanged. The three development recordings contain no negative control or independent physical truth and cannot establish fail-closed behavior on new fields.

Record original DB3 and metadata SHA-256, exact commands and configs, topic counts and CDR size, replay wall/process-family CPU/peak RSS. Compare timing with the existing reference as descriptive because replay conditions differ. Preserve failure cases and realized experimental adapter hashes.

## Stage 1 combination decision

The independent no-wheel variant reproduced all three geographic plans. ZED alone failed to establish usable height-band geometry, so the intersection trial removes RGB and wheel odometry while retaining EKF, ZED and GNSS (`depth-no-wheel`). It is a screening candidate for the effect of removing those two inputs together. The same criteria apply.
