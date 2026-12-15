# Viewpoint diversity | December 15, 2026

## Diagnosis of the original nominal capture

The original model's signed first-lane error was −0.163 m at the observed
station, x = −3.689 m in field coordinates. The −3° yaw adds −0.193 m when
extrapolated to the centre, for −0.356 m total. In a post-hoc check, assigning
points to the nearest true row within 0.25 m gave row slopes of −3.50°, −3.74°
and −2.72°, and median lateral biases of −0.152, −0.163 and −0.130 m. Thus the
bias is present before final grouping and a lane swap cannot explain it alone.
The extracted points combine depth, camera extrinsics and localization, so
this check cannot allocate the bias among those sources. The odometry moved
+3.043 m along the nominal x axis while the simulated GPS reported −3.171 m
east. Direct ENU registration from this topic is invalid in this capture.
Spawn-local comparison avoids that GPS input. The rerun on the same nominal
path changed the angle to −0.60° and centre error to −0.087 m. Initialization
and capture timing may contribute. A trusted independent base and camera pose
stream would be required to isolate localization from projection. Viewpoint
diversity improves observability and cannot repair a frame error on its own.

## Heading cross-check

The transverse IMU heading changed by +90.26° nominal and +89.93° rotated.
Encoder yaw changed by +145.96° and +149.45°, respectively. Complementary runs
also had net yaw differences of −23.86° and −28.80°. These estimates share a
simulator but come from different streams. The result is consistent with a
turn-specific encoder localization error. It does not isolate a particular
wheel model, identify the instantaneous yaw error during the L motion or
explain the original straight-run bias. Blue curves are encoder tracks with
spawn registration. They are not independent world trajectories. The
strategy comparisons therefore describe the camera and current pose stack
jointly. Validating the effect of viewpoint alone requires independent
per-frame pose or a validated transform source for turning maneuvers.

## Budgeted evidence

The 2 m checkpoint uses encoder travel and causal TF for geometry. Fixed-time
and fixed-frame windows start at 0.03 m travel and exclude initial stationary
observations. They therefore test a different admission policy. Frame budgets
count paired images including pose rejections. Compare the explicit recorded
counts, time and distance, not just the requested budget.

| Scene / strategy | 2 m pairs / elapsed s | Matched rows | First lane phase m | Minimum crop distance m |
|---|---:|---:|---:|---:|
| Nominal longitudinal | 83 / 8.97 | 3 | −0.079 | 0.402 |
| Nominal transverse | 133 / 17.30 | 3 | −0.074 | 0.406 |
| Nominal L | 226 / 25.06 | 3 of 5 | unavailable | no mission |
| Nominal complementary | 164 / 20.30 | 3 | −0.057 | 0.420 |
| Rotated longitudinal | 127 / 8.95 | abstained | unavailable | no mission |
| Rotated transverse | 166 / 16.38 | 3 | −0.039 | 0.419 |
| Rotated L | 288 / 25.25 | 2 of 3 | −0.188 | 0.151 |
| Rotated complementary | 213 / 19.69 | 0 of 3 | unavailable | 0.000 |

Phase is relative to the independently matched lane. Correspondence uses a
one-to-one assignment with half a minimum gap as the cutoff. The report retains
unmatched walls and the offset to the upper lane separately. The rotated L
associated its first lane with the lower lane, with −1.188 m relative to the
upper lane at the 2 m station. The complementary estimate was about 20.3°
off-axis in the rotated scene even though it passed the internal geometry gate.

Transverse found three rows and two gaps at both 2 m and full budgets in both
worlds, approximately 1.48 matched rows per metre at 2 m, 0.17–0.18 rows/s,
and 1.81–2.26 rows/100 pairs. Nominal longitudinal was cheaper at 2 m (0.33
rows/s and 3.61 rows/100 pairs). Rotation costs time, so that comparison
includes heading changes. The rotated longitudinal run retained just 38/165
pairs under the causal TF rule, with no processed pose in the moving 10 s
window. That recording cannot establish a geometry ranking for longitudinal
acquisition. Transverse 80-frame and 10 s moving windows abstained in both
worlds, despite retaining valid pairs. Keeping the initial view matters for
this experiment. Nearly all paths covered only part of the target row axes.
For the transverse candidates about 44% of the sampled target axes were within
0.20 m and minimum centreline clearance exceeded 0.30 m in both worlds.

The cumulative prototype proposed stops for 54/72 scene × strategy × size
cases, including all nine rotated L and rotated complementary cases. The
disjoint-block rule admitted none to external constraint review. No stopping
threshold changed. Guidance now distinguishes orientation support, gap
corroboration, anchor association, spatial diversity and external constraints.
It remains a heuristic. In particular it cannot identify every coherent false
row family from internal observations.

## Runtime and operations

Eight successful captures, five incomplete commissioning attempts preserved.
The latter include integer versus double ROS parameter parsing and incomplete
DDS discovery. The eight successful Gazebo server shutdowns completed cleanly
after preserving Xvfb until launch exited. Observed RGB rates were 8.79–11.54 Hz
against 30 Hz configured. Captures used 287–894 MB SQLite each. The combined
fit command logged 15.55 s and 174972 KiB peak RSS with cached frames for previously processed cases and extraction on demand.
Per-window recorded fit and projected preprocessing times are in the scores.
This is a mixed workload and does not rank platforms.

## Next field acquisition to validate

From a clear headland, retain an initial oblique view spanning multiple gaps,
then survey transversely while maintaining views into the rows. Inspect wall
identities and support before considering a short along-row pass. Add that
pass if the longitudinal span or endpoints are poorly observed. Confirm
field boundaries, viable turning space and endpoint locations independently.
Compare against measured field geometry and check the whole route before
movement. Prioritize a recording and TF readiness check before testing budgets.
No transferable stop length, geographic accuracy or physical clearance is
established. Additional unseen scenarios were deferred because the first
comparison already exposed association failures and missing causal TF.
