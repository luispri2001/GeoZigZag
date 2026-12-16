# Phase 2.7 | Localization and perception error isolation

## Paired replay

The Phase 2.6 captures have no independent pose stream. Four new isolated
Gazebo captures include a shared initial oblique observation followed by the
nominal longitudinal and transverse profiles or the rotated L and complementary
profiles. They are new repetitions, not byte-identical to Phase 2.6. For each
comparison, the same RGB, Float32 depth, exact calibration, frame-index seed,
and attitude and geometry gates were used. The existing baseline is the
Phase 2.6 causal TF path. It does not use simulated GNSS. The oracle replaces
projection and travel poses only after baseline admission. A third arm uses
oracle pose with TF base height to isolate the height convention. No model
received field geometry.

| Track | Matched RGB-D / available | Signed angle TF → oracle | First-lane transverse error at centre TF → oracle | Inferred route clearance TF → oracle |
|---|---:|---:|---:|---:|
| Longitudinal | 202 / 228 | −0.2° → 0.0° | −0.049 → −0.025 m | 0.428 → 0.401 m |
| Transverse | 345 / 346 | +0.2° → −0.1° | −0.023 → −0.033 m | 0.434 → 0.402 m |
| L | 459 / 467 | −3.2° → −0.1° | −0.166 → −0.024 m | 0.000 → 0.402 m |
| Two perspectives | 402 / 551 | +2.1° → −0.1° | +0.157 → −0.033 m | 0.329 → 0.402 m |

The L estimate dropped its unmatched fourth wall. Its spacing error improved
from −0.106 m to −0.025 m. The two-perspective capture already matched three
walls with TF. Its projected first-lane centre error at the farthest crop
end fell from 0.340 m to 0.041 m using the independent pose. L fell from
0.446 m to 0.032 m. The oracle spacing bias of about −0.025 m persists on
all tracks, consistent with fitting visible wall faces of 0.05 m thick
simulated walls. This explanation was not isolated through a thickness ablation.
All three pose arms estimated short endpoints. The worst matched endpoint
error on the longitudinal oracle output was 7.49 m. See CSV for all cases.

Changing pose with height held at TF's datum reproduced the angle, wall
count and route clearance improvements within rounding. The major L and
complementary errors in this replay are attributable to pose, while missing
extent and view-dependent support persisted. The earlier rotated complementary
run was off-axis by 20.3° and no wall matched. The new data have an initial
oblique view and different frame admission. The paired result cannot
retrospectively assign the entire Phase 2.6 failure to localization.

Removing the shared stationary prefix up to the first 0.10 m of physics
translation made transverse and two perspectives abstain for both poses.
The L oracle and longitudinal both remained ready. This ablation removes
all pre-translation images, including the oblique station and nearby turns.
It does not identify the benefit of the oblique angle alone.

## Timing, frames and geodesy

No backward steps were observed in the simulated clock. Header timestamps
and the 200 Hz world sidecar share the simulation clock. Pose lookup selected
the previous sample with at most 4 ms observed age. Sidecar timestamps
covered every paired exposure. Additional frames with failed causal TF were
counted separately and were excluded from reconstruction in both arms.
The camera mount agreed with the ROS static chain to within 0.4 micrometres
and 0.00002°. TF's base z was about 0.2075 m below the Gazebo world-base
height because of the different vertical origin. The height-matched arm
shows that this constant difference does not explain the main errors.

Maximum TF yaw disagreement with physics was 15.55° (longitudinal with the
oblique turns), 56.06° (transverse), 55.63° (L) and 63.42° (complementary).
After subtraction of the fixed +90° mounting offset the relative simulated
IMU yaw agreed with physics within 0.13° in all captures. This isolates a
turn-specific error in the recorded encoder-derived TF chain. The test does
not isolate the motor/wheel physics or encoder integration internals.

The installed Gazebo 11.10.2 `SphericalFromLocal` probe at heading zero
maps +X to decreasing longitude and +Y to decreasing latitude. From the
timestamp-matched camera-run bags, relative Gazebo antenna motion was
(+3.205, +0.014) m longitudinal and (+0.062, +3.217) m transverse in world
axes. GNSS returned the opposite signs in projected east/north. Accounting
for the recorded static antenna lever arm, flipping both axes about the
declared datum brought residual horizontal RMS to 0.89–0.98 mm in all
four bags. The installed library probe establishes the convention independently
of robot odometry. This is a simulator-specific diagnostic, not a production
geographic correction.

## Planner conditioning

With an oracle pose and inferred limits, 52–67% of known lane-axis samples
were within 0.20 m of generated row segments. Supplying the independently
defined simulated boundary after fitting raised this proxy to 100% in all
four oracle cases, with centreline clearance 0.423–0.450 m. Extending
estimated wall axes to the supplied longitudinal end planes changed neither
proxy nor clearance at the reported precision. Boundaries alone did not
cure biased TF geometry. On the L and complementary paths the boundary-only
route left respectively 0.009 and 0.115 m clearance with TF.

The physically available headlands were two 3 m longitudinal strips. The
boundary-plus-ends routes had zero detected turn length outside those strips
when using the existing planner inset. A separate control passed 3 m directly
as the uniform planner inset, with and without supplied ends. Every control
abstained because the remaining working area was disconnected/empty. The
planner parameter is not a representation of an anisotropic headland polygon.
These simulations test centreline-to-wall distance and sampled axis tracking,
not area coverage, swept footprint or physical mission approval.

## Reproducibility

Four captures finalized and shut down cleanly. The sidecar was external to ROS.
Original recordings and research decisions are preserved. See README for the
commands, scores.csv for every planner counterfactual, per-frame pose_audit.json
for synchronization and mount evidence, and the compiled probe log for the
geographic convention. See oblique.json for the negative sensitivity cases.
The review found no crop truth leakage and led to explicit separation of
synthetic planner inputs from evidence of observed geometry.
