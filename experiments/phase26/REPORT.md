# GZP2-P26-20261215 | Decision review

**Keep collection advisory.** PR #7 through 73998f2 uses three overlapping
eligible prefixes. Of 27 development recording × size combinations it signalled
11 stops, all at the 2 m checkpoint. Nine of those 11 exceeded its 0.20 m
transfer screen when compared retrospectively to the terminal causal model.
Straight contributed 2/3 disagreements, Roundtrip 1 contributed 7/8 and
Roundtrip 2 never stopped. These correlated fixture counts are neither an
accuracy rate nor independent trials. No ground truth for these recordings.

The alternative checked the most recent two completed disjoint blocks at each
checkpoint, requiring separated observation centroids, no shared 25 cm pose
cells, and agreement both between blocks and with the current cumulative model.
A block closes at a checkpoint once first and last supporting poses differ by
at least 0.5 m. This checks viewpoint separation, not independent sensor errors.
All 45 cases (including 18 simulated fixtures) continued even before the
external constraint check. Later blocks often lost the third wall. This is a
negative result. The rule cannot establish a useful minimum or stop precision.
Avoiding every early stop also forfeits the good cases. At the rotated 2 m
checkpoint even the largest fixture agrees with the terminal fit, so further
collection may be wasteful for the pattern alone. It cannot be labelled
unnecessary for complete coverage. No calibrated confidence or automatic stop.

## Independent simulated geometry

The two straight passes reached 3.04 and 3.05 m by encoder odometry. Initial
stationary time differed. Recorded camera rates were 7.12 and 10.33 Hz vs 30 Hz
configured. 236/237 and 342/343 frames resolved TF in the full reader.
A rotated scenario was reserved before evaluation. The chosen rule was not
tuned on its outputs. The truth file was inspected after frame extraction
but before final scoring code, so this is not a blind external validation.
Rotation cancels in spawn-relative odom. The second world also changed spacing
locally and removed a central section. Its gap may be beyond the useful range.
The archived scalar free corridor is nominal. Minimum free width is 0.91 m
in the second world, corrected in the generator. Scoring uses individual walls.

| World / method | Angle error ° | Nominal spacing error m | First lane error at field centre m | Min crop distance m | Axis fraction within 20 cm |
|---|---:|---:|---:|---:|---:|
| Nominal full reader | -3.00 | -0.013 | -0.356 | 0.034 | 21.4% |
| Rotated full reader | +0.10 | -0.021 | -0.005 | 0.413 | 62.7% |
| Nominal causal 2 m | -2.80 | -0.024 | -0.332 | 0.178 | 25.6% |
| Rotated causal 2 m | +0.30 | -0.023 | +0.012 | 0.426 | 43.8% |

Both worlds triggered the original signal at 2 m for all nine synthetic sizes.
The actual scene is 6 × 16 m, distinct from those sensitivity fixtures. The 2 m
and full nominal routes failed the independent 0.30 m clearance check despite
internal planning success. Field-local registration uses known zero local yaw
and spawn translation without alignment fitting. Clearance is polyline distance
to finite wall boxes, not swept-body clearance. Coverage proxy samples 201 points
on each true lane and measures distance to planned row segments. It is not area
coverage. Full-reader worst gaps were 3.43 and 3.92 m. Inferred longitudinal
extents remained incomplete. Fixed 1 and 3 m results, earlier abstentions and
full causal fits are in scores.json. No complete-field success is established.

## Sensor and integration checks

The original Straight and Roundtrip bags were inspected read-only. Exact
four-stream intersections were 563/583/632. One boundary timestamp lay outside
body TF on each roundtrip. RTK fixed epochs were 280/285/290. Availability
cannot validate geographic accuracy. Phase 2.5 original ENU results are kept
separately in phase25-original.json. They use different pose sources and axes
from Phase 2.3. Never subtract those headings directly.

The native JPEG Q90 bag used 301207552 vs 516734976 SQLite bytes (-41.7%).
All 237 stamps, headers and dimensions matched. Non-RGB messages were identical,
including depth. The height-band full reader gave identical robust geometry
and mission, 576 observations, 36 waypoints. Boundary sample pairs differed in
555 observations. No HSV claim. Single workstation reader times were 18.97 s
raw, 18.44 s JPEG and 19.46 s rotated, peaks 173256/174732/178776 KiB.
Runs overlapped. Do not rank speed from them. Per-stage fits and replay estimates
are in the traces. Terminal deltas are post hoc only. GNSS indicators and input
hashes in the trace describe the complete bag. Simulation used local TF only.

188 tests passed with ROS paths and localhost available. An initial run lost
ROS paths and sandbox sockets. Plugin autoload also encountered a napari cache
failure. Chrome local HTTP fixture verified the trace selector after a file URL
redirect failed. Both simulator shutdowns returned -6 after separate bag closure.
SQLite integrity, replay and bounded runner completion passed. No hardware access.

## Evidence priorities

1. RQ1 supports provisional routes and exposes false clearance acceptance.
   Measure independently surveyed boundaries, crop ends and route registration.
2. RQ2 supports native JPEG readback on one fixture. Verify publisher quality,
   Jetson processing, calibration timing and latency before changing acquisition.
3. RQ3 supports size-dependent disagreement. Test complementary lateral
   observations with matched wall identities and independent pose checks before
   proposing a revised gate. Preserve the current robust gates and shadow mode.
4. The UI reviews offline traces. Live deployment, automatic sensor repair,
   latency-bounded streaming and planner integration of measured constraints
   remain pending. Simulator shutdown and cadence need work before scaling.
