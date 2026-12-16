# Phase 2.8 | Practical localization and unseen surveys

## Encoder yaw and sensor conventions

Physics and wheel odometry timestamps were compared on the four Phase 2.7
recordings. For turning intervals of 0.1 s, encoder yaw increments were
1.610–1.639 times physics yaw. The configured Gazebo wheel separation was
0.227 m and expanded tire geometry yielded 0.2292 m across the tire centres.
Attributing the entire discrepancy to a single track parameter would imply
0.365–0.372 m. These values are diagnostic only. The size of the discrepancy,
compared with the 2 mm static width difference, is consistent with the ideal
differential encoder model failing to capture four-wheel skid-turn contact.
The experiment does not identify a unique friction, slip or wheel model.
The expanded URDF, per-run residuals and provenance are archived.

IMU attitude is transformed using the recorded base-to-IMU mount
(+90.0002° yaw), and angular velocity is rotated into base axes. The
first wheel pose fixes the local gauge. Camera projection uses the recorded
fixed base-to-optical transform, including the 0.180018 m forward offset
and the TF height datum. No future measurements are used. Estimates use
the wheel receipt order, discard duplicate or reversed wheel headers and
require a recent IMU sample. At projection the estimator also requires the
pose sample receipt to precede the image pair receipt. EKF positions are
held at the previous available sample. Measured EKF output cadence was
29.99–30.00 Hz with 40 ms maximum spacing. Actual updates depend on wheel
arrival. The rate-only EKF also needs valid IMU orientation to initialize the
relative frame and because the archived reader validates each orientation. In the development
replay all 1,408 matched exposure timestamps were supported by all three
methods. No world alignment was fitted.

The simulated GNSS convention reproduced in Phase 2.7 is quarantined from
this experiment. Neither the localizer, projector nor planner uses a
geographic correction. Geographic registration of a real mission remains
a separate validation problem.

## Identical-frame development comparison

Values are XY/yaw RMSE in metres and degrees against independently recorded
physics poses at image exposure. The oracle is the common zero-error
reference for this trajectory comparison.

| Track | Encoder TF | Wheel + relative IMU | EKF speed + gyro | EKF + relative heading |
|---|---:|---:|---:|---:|
| Longitudinal | 0.076 / 7.172 | 0.072 / 0.323 | 0.076 / 0.223 | 0.076 / 0.338 |
| Transverse | 1.740 / 44.047 | 0.118 / 0.358 | 0.123 / 0.341 | 0.120 / 0.414 |
| L | 0.726 / 23.656 | 0.117 / 0.104 | 0.119 / 0.292 | 0.119 / 0.226 |
| Two perspectives | 1.175 / 38.896 | 0.073 / 0.089 | 0.075 / 0.313 | 0.075 / 0.210 |

All three methods passed the prespecified development screen. The simpler
relative-attitude method had the lowest XY RMSE in each case and was frozen
for held-out trials. Unlike a full Wildboar EKF replay, the planar EKF uses
wheel forward velocity only as a translation observation and lacks ZED
twist, bias estimation and the 15-state ROS runtime. The archived reference
uses wheel pose in differential mode, ZED twist and IMU angular z.
Installed ROS Humble robot_localization version 3.5.4 was identified but
its executable was not part of this comparison. Noise covariances are
assumptions, with no simulation gain fitted from physics truth. The results
do not establish superiority on a real IMU subjected to magnetic or
vibration disturbance.

With the simple method all four fits associated three walls correctly.
Direction was within 0.4°, spacing error 0.025–0.028 m and lane anchor error
at field centre 0.023–0.069 m. In the L, the extra TF wall vanished and
minimum inferred-route clearance improved from 0 to 0.425 m (oracle 0.402 m).
The complementary-route clearance changed from 0.329 to 0.432 m (oracle
0.402 m). Inferred axis coverage across tracks was 51.7–66.7% (oracle
52.2–67.2%). Clearance here is line-to-wall distance, not vehicle footprint
or authorization. Compensating yaw did not eliminate 0.16–0.23 m endpoint
translation error or the short crop endpoint evidence.

## Frozen tests on new fields

Two new worlds used one oblique station and a short transverse traverse.
Seed 42 was a wider 8 × 18 m field with 4 regular rows. Seed 53 was a rotated
7.5 × 17 m field with 4 rows, an offset and a missing middle-row section.
The offline 2 m checkpoint was selected retrospectively by timestamp from
causal integrated travel. No live stopping was tested.
The accepted observations covered 2.002 and 1.975 m between their first and
last eligible exposures, respectively. The full runs covered about 3.05 m.

| Outcome | Wide world | Asymmetric world |
|---|---:|---:|
| XY / yaw RMSE vs physics | 0.087 m / 0.163° | 0.092 m / 0.087° |
| Processed pairs at 2 m / full | 289 / 342 | 339 / 395 |
| 2 m row reconstruction | abstains | four matched rows |
| Full row reconstruction | abstains | four matched rows |
| 2 m signed angle / spacing / anchor error | unavailable | 0° / −0.016 m / −0.030 m |
| 2 m inferred coverage / clearance | no mission | 62.2% / 0.000 m |
| 2 m supplied-boundary coverage / clearance | no mission | 100% / 0.415 m |

In the wide world, common observed span was 0.512 m at both checkpoints,
below the unchanged 0.80 m gate. Pose quality by itself did not yield enough
support. In the asymmetric world, the 2 m and full candidate scores were
identical at the shown precision. Without the independently supplied field
boundary, the internally accepted route contacted simulated crops. With
that boundary, sampled true lane axes lay within 0.20 m of a row segment and
the turns remained within the independently evaluated longitudinal headland
polygons. Supplying endpoint planes did not change those proxy values.
Replacing polygon extents with a uniform inset using the measured
longitudinal width of the headland made the working region infeasible.

One held-out capture per world limits repeatability. A short oblique-plus-
transverse survey is a reasonable trial if wheel and attitude inputs are
validated and the boundary is known. A view with more along-row support is
required when the estimate abstains. No universal survey distance, safe
physical route, RTK accuracy or automatic stopping rule was established.

## Verification and provenance

The existing Phase 2.7 recordings were reused for paired testing.
Two new bags were recorded in localhost-only Gazebo and closed cleanly.
See trajectory.json, geometry.csv and holdout-results/scores.json for the
source comparisons, geometry and policies. Details on sample ages,
measurements, errors, shutdown and compute costs are archived. The regression
log includes the existing suite plus the new causal and EKF checks.
Independent code review confirmed the isolation of simulator truth, receipt
ordering and static extrinsic composition. The reviewer requested explicit
qualification of cadence, EKF comparability and the offline distance cutoff.
Reproduction instructions accompany the PR.
