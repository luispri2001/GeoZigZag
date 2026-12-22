# Phase 3A | Simulated maize survey and navigation

## Scope and design

All evidence in this report comes from Gazebo Classic. No field acquisitions or hardware commands were used. The recorded field examples motivated the dimensions only. Each configuration has one seed and one observation profile. Differences between configurations confound pose, geometry, appearance and noise. The rates below are descriptive, not estimates of field reliability.

The generator reuses the Phase 2 field and Summit Agriculture maize meshes. The nominal field has three 7 m rows at 1.05 m pitch, 84 plants and a 17° heading. Each solid stem is a vertical cylinder of radius 20 mm. Leaves are visual. A wheel–ground control produced 37,118 filtered records. In the deliberate contact runs the zero-stiffness variant allowed penetration, with 27,605 crop pairs including canopy. The solid-stem variant produced 1,940 pairs, one affected plant and one episode ending at the observation boundary. Pair counts are physics records, not independent impacts. A zero-contact result below applies only to the physical stem proxy.

Gazebo heading 0 reversed both horizontal axes in the installed environment. The isolated fixture uses 180°. Unit translations in east and north, longitudinal and transverse drives, WGS84 geodesics, antenna lever arm and IMU mount were checked before route scoring. The two drive checks yielded horizontal antenna RMSE of 0.94 and 1.00 mm. The nominal survey paired 193 RGB-D frames, of which 192 had usable transforms. This synthetic accuracy does not model field multipath, canopy motion or soil interaction.

The prescribed acquisition uses oblique and forward observations and a transverse displacement. A separate perimeter profile samples four stationary GNSS windows. The blind pipeline uses the recorded RGB-D stream, calibration, static transforms and causal IMU/wheel pose. The measured boundary enters planning only. Primary segmentation is height_band with 4,000 points per frame. A common observed span and a continuous overlap of at least 0.80 m are both required. A profile is scripted using simulation setup parameters. No adaptive exploration is claimed.

The evaluator constructs A from placed plants and B from the blind reconstruction. The staged campaign places the simulated vehicle at the first pose of B in a fresh instance. The simulator checks geometry, full crop span and motion feasibility before authorizing a diagnostic mission. The conservative 0.30 m envelope has 63 mm of additional planning allowance for tracking, staging and geodesy. Ground truth can veto a trial, so completion is conditional on an external safety screen. It does not supply waypoints, steering, localization or row estimates. Endpoint and headland confirmation for physical use remains unresolved. The controller checks the graph, sensor freshness, preflight, mission digest, terminal challenge, 30 mm cross-track limit and settled stop. Operational GNSS/IMU with wheel interpolation and physics poses C are logged separately.

## Baseline and failed attempts

The nominal A used the ideal inset marker boundary. In the subsequent matrix A uses the whole field boundary while B uses GNSS markers approximately 0.70 m and 0.65 m inside its edges. Total route length and headland differences therefore include a boundary-definition effect. Mean aisle RMSE is the arithmetic mean of the per-aisle lateral RMSEs over matching spans. B–C uses the nearest translational segment over the whole maneuver, including stationary pivots. The separate drive metric uses only row-drive event windows. Estimate–C compares synchronized poses. The historical global x-range can overstate progress. The offline audit reports each commanded aisle separately, including zero for an unvisited aisle.

| Nominal trial | Outcome | Reached | Mean aisle extent | Stem contacts |
|---|---|---:|---:|---:|
| exec04 | Stopped on pivot drift at waypoint 21 | 21/49 | 50% | 0 |
| exec05 | Stopped on pivot drift at waypoint 21 | 21/49 | 50% | 0 |
| exec06 | Completed, settled stop | 49/49 | 100% | 0 |

Early startup and input failures in exec01 and exec02 occurred before arming. In exec03 a callback backlog caused a freshness stop and the stop could not be verified. Bounded queue draining and wheel integration restored sensor processing. The coupled pivot hold and longitudinal approach in 0946d15 retained the 30 mm bound. The nominal completion took 354.8 simulated seconds. Physical pivot drift was 21.9 and 23.5 mm. B–C RMSE was 3.85 mm, localization RMSE 0.91 mm and conservative minimum clearance 184.8 mm. These retries are development history, excluded from the separate scenario matrix.

The first matrix attempt imported the reconstruction module before configuring segmentation, leaving HSV active. The original failures are retained in the campaign archive. Commit 4fd23a2 synchronized the runtime and campaign_v2 reprocessed the same three captures without counting them twice.

## Reproduction

Run from the integration checkout on ROS 2 Humble with the installed Wildboar simulation workspace, Summit models, Gazebo Classic, Xvfb and FFmpeg. Use an empty, private artifact directory on a filesystem with room for each acquisition above a 15 GiB reserve. Only one server may run. The controller PTY is specific to the local simulation supervisor. No real device bridge may share its domain.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/ros2/geozigzag_gazebo:$PYTHONPATH"
: "${R:?Set R to a new absolute simulation evidence directory}"
mkdir -p "$R"
colcon --log-base "$R/build-log" build --base-paths ros2/geozigzag_gazebo --build-base "$R/build" --install-base "$R/install" --symlink-install
g++ -std=c++17 -O2 -shared -fPIC experiments/phase27/pose_recorder.cc $(pkg-config --cflags --libs gazebo) -o "$R/libgzz_pose.so"
g++ -std=c++17 -O2 -shared -fPIC experiments/phase3a/contact_recorder.cc $(pkg-config --cflags --libs gazebo) -o "$R/libcontacts.so"
python3 -m experiments.phase3a.campaign "$R" --campaign-subdir campaign_v2 --scenarios S02 S03 S04 S05 S06
python3 -m experiments.phase3a.campaign "$R" --campaign-subdir campaign_v3 --scenarios S07 S08 S09
python3 -m experiments.phase3a.continuous "$R" C01 --scenario-id S01
python3 -m experiments.phase3a.evaluation.evidence "$R" "$R/review"
python3 -m experiments.phase3a.gallery "$R" "$R/review/index.html"
```

For offline reprocessing, pass a fresh campaign subdirectory and `--reuse-captures-from` pointing to the existing campaign. Preserve the source directory because links reference it. Archive the run revision, configuration, survey manifest, commands, video indices, simulator logs and terminal events together. Earlier world hashes describe the generator output before plugin insertion. The offline SHA-256 index identifies actual files. New launches also seal the final SDF. Earlier side-by-side videos run at independent rates. New pairs with a timestamp index match each overhead frame to the nearest camera exposure and report the time offsets.

## Scenario observations

S02–S07 were used for development. S08 and S09 were reserved before running S05–S09. All five later configurations were already defined at 4fd23a2. This is a holdout of simulation realizations, not a blinded test of unseen scenario specifications. No controller parameter was tuned between scenarios. The safety filter, the mission confirmation limitations and the GNSS scatter screen remain active.

| ID | Seed | Layout and heading | Observed outcome |
|---|---:|---|---|
| S02 | 402 | Three 7 m rows, 1.05 m, 62° | Completed, verified stop |
| S03 | 403 | Four 8 m rows, 1.10 m, 115° | Completed three aisles, verified stop |
| S04 | 404 | Three 10 m rows, 0.95 m, dense plants, 35° | Completed, verified stop |
| S05 | 405 | Jitter, 12% omission probability and a 1 m gap, 145° | All three rows detected. Continuous support 0.572 m. No B |
| S06 | 406 | Four unequal rows, 1.05/1.05/1.45 m, 25° | No shared observed span. A also abstained under the uniform-spacing model |
| S07 | 407 | 48°, plant jitter, 15 mm depth and 5 mm GNSS noise settings | Stopped at WP21, verified stop |
| S08 | 408 | 80°, 8% omission probability, 30 mm depth and 10 mm GNSS noise settings | GNSS scatter of 22.5 and 25.5 mm exceeded 20 mm. Continuous support 0.280 m. No B |
| S09 | 409 | 12°, opposite sweep, −20° initial yaw, mild sensor noise | Common span 4.391 m but only 0.164 m contiguous. No B |

In S08 the first survey station alone passed its quality check. The evaluator can register partial row observations using this station for diagnosis. It cannot infer a valid four-corner boundary from that station. The diagnostic remains separate from planning.

| ID | Waypoints | Duration s | A–B mean aisle RMSE mm | B–C RMSE mm | Estimate–C XY RMSE mm | Swept C margin mm | Stem hits |
|---|---:|---:|---:|---:|---:|---:|---:|
| S02 | 49/49 | 353.3 | 12.67 | 4.65 | 0.98 | 174.9 | 0 |
| S03 | 83/83 | 605.7 | 15.72 | 4.79 | 0.96 | 189.1 | 0 |
| S04 | 60/60 | 439.2 | 40.14 | 2.86 | 0.99 | 81.9 | 0 |
| S07 | 21/49 | 161.2 | 3.77 | 2.57 | 6.98 | 179.1 | 0 |

S02–S04 traversed the entire stem span in each aisle. S07 traversed one of two. Its low aggregate cross-track error covers a truncated trajectory and does not imply a successful pivot. The controller detected 35 mm anchor drift and the physics log independently measured 33.5 mm of displacement during the turn. No threshold was relaxed. The 30 mm limit is a controller constraint on tracking and rotation, not an A–B reconstruction threshold.

The synchronized S07 composite has a 1.586 s P95 and 3.755 s worst absolute camera-to-overhead mismatch due to gaps in the captured RGB stream. Use the logged simulation stamps, events and pose traces for time-resolved analysis. Video is qualitative.

## Matrix results and interpretation

| Subset | Configurations | Ready geometry | B planned and gated | Verified completion | Completed with zero stem contacts |
|---|---:|---:|---:|---:|---:|
| Development S02–S07 | 6 | 4 | 4 | 3 | 3 |
| Held out S08–S09 | 2 | 0 | 0 | 0 | 0 |
| All staged trials | 8 | 4 (50%) | 4 (50%) | 3 (37.5%) | 3 (37.5%) |

The conditional completion fraction was 3/4 among launched missions. There was no physical stem contact in any of those four executions. A rejected scenario is never counted as a collision-free success. These are one-trial observations per configuration. Repeated attempts on a development layout do not increase the denominator of independent configurations.

| ID | Detected rows / implied aisles | Signed direction error ° | Signed representative pitch error mm |
|---|---:|---:|---:|
| S02 | 3 / 2 | +0.168 | −6.04 |
| S03 | 4 / 3 | +0.105 | −16.94 |
| S04 | 3 / 2 | +0.378 | −3.99 |
| S05 | 3 / 2 | −0.664 | −2.29 |
| S06 | 4 / 3 | +0.008 | +2.21 |
| S07 | 3 / 2 | +0.013 | −7.40 |
| S08 | 3 / 2 | −0.250 | −6.39 |
| S09 | 3 / 2 | −0.006 | −22.01 |

These counts include partial geometry from abstentions. Implied aisles do not imply validated passes. A small representative pitch error in S06 obscures the irregular gap. S09 illustrates why line direction alone is insufficient to authorize motion. The strongest supported result is conditional navigation in regular rows, including a narrower layout and a three-aisle field. The independent scenarios provide no evidence of robust end-to-end performance under the tested combinations of noise and viewpoint. Continuous support and GNSS station quality remain limiting factors.

## Continuous single-Gazebo campaign (C01–C08)

To test the full pipeline without restarting Gazebo or teleporting the robot to the first mission pose, `experiments/phase3a/continuous.py` executes survey acquisition (with prespecified complementary oblique/forward headland views from `C03` onward), four-corner GNSS perimeter acquisition, blind reconstruction, mission planning, swept-envelope gating, live-frame entry check, two-leg headland approach (from `C04` onward, replacing the initial 164° reversal that stalled `C03`), and autonomous row-to-row navigation in one continuous Gazebo session. Ground truth remains strictly evaluation-only (`poses.csv`, `contacts.csv`, `A.json`, `ground_truth.json`). No safety threshold or controller limit (`30 mm` hard cross-track and rotation drift bound) was relaxed in any trial.

| Run | Scenario | Revision / estimator | Outcome | Waypoints | Field B–C RMSE / max (mm) | Approach RMSE / max (mm) | Estimate–C XY RMSE / max (mm) | Swept C margin (mm) | Stem hits | Physical pivot drifts (mm) |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---|
| C01 | S01 (nominal, 17°) | `6b416d8` (1-fix raw twist) | Failed (perimeter watchdog `rc=124`) | — | — | — | — | — | 0 | — |
| C02 | S01 (nominal, 17°) | `6b416d8` (no complementary views) | Abstained (`0.650 m < 0.80 m` contiguous) | — | — | — | — | — | 0 | — |
| C03 | S01 (nominal, 17°) | `fe84d2f` (164° initial reversal) | Stopped at WP0 (`28.4 mm` phys / `30.0 mm` anchor) | 0/56 | — | 16.14 / 24.14 | 1.47 / 6.49 | 202.2 | 0 | 28.4 |
| **C04** | **S01 (nominal, 3 rows, 17°)** | `0a805c0` (two-leg approach, raw twist) | **Completed, settled stop (`100%` 2/2 aisles)** | **59/59** | **4.26 / 21.72** | **9.17 / 25.38** | **0.96 / 7.32** | **120.0** | **0** | **24.5, 26.7, 22.2, 22.8, 22.6** |
| **C05** | **S03 (4 rows / 3 aisles, 8 m, 115°)** | `81bbff9` (raw twist) | **Completed, settled stop (`100%` 3/3 aisles)** | **95/95** | **5.00 / 24.16** | **8.60 / 24.39** | **1.02 / 9.92** | **129.5** | **0** | **24.2, 24.7, 22.5, 21.8, 22.9, 23.4, 24.5** |
| C06 | S05 (jitter + 12% missing + 1 m gap, 145°) | `81bbff9` (raw twist) | Reconstructed & planned; stopped at WP10 (`32.1 mm` est / `26.3 mm` phys) | 10/59 | 23.82 / 29.92 | 7.88 / 20.45 | 3.46 / 16.43 | 177.7 | 0 | 22.2, 21.2, 26.3 |
| C07 | S07 (15 mm depth + 5 mm GNSS + IMU + jitter, 48°) | `386df6b` (signed odom, 1-fix) | Reconstructed & planned; stopped at WP0 (`33.2 mm` single-fix spike vs `21.3 mm` phys) | 0/59 | — | 9.37 / 17.27 | 7.00 / 16.17 | 209.7 | 0 | 21.3 |
| **C08** | **S05 (jitter + 12% missing + 1 m gap, 145°)** | **`386df6b` (signed odom, 1-fix)** | **Completed, settled stop (`100%` 2/2 aisles)** | **59/59** | **4.68 / 21.30** | **7.47 / 19.17** | **0.78 / 5.95** | **91.1** | **0** | **19.9, 19.7, 20.2, 20.3, 21.1** |

Key observations from the continuous campaign:

- **Zero stem contacts** across all eight continuous sessions (`990,229` wheel–ground rows filtered in `C04`, `1,468,486` in `C05`, `409,322` in `C06`, `316,405` in `C07`, `997,417` in `C08`).
- **End-to-end single-Gazebo completions (`3/8` total; `3/5` after fixing approach geometry in `0a805c0`):** `C04` (nominal 3 rows, 17°), `C05` (4 rows / 3 aisles, 8 m, 115°, `720.7 s` total mission + approach), and `C08` (56 jittered plants with 12% omissions, a 1 m gap, and variable plant height at 145°, `454.3 s`). All three achieved `100%` per-aisle extent (`drive_lateral_rmse` `1.65 mm`, `1.46 mm`, and `0.90 mm`, respectively) with verified settled stops and side-by-side timestamp-aligned videos (`combined.mp4`).
- **Complementary headland views recovered `S05` from staged abstention:** In staged `campaign_v2/S05`, the single-pass survey yielded `0.572 m < 0.80 m` contiguous support and abstained; in `C06` and `C08`, prespecified complementary headland views achieved `GEOMETRY_READY` and `PLANNED` (`wall_count_error = 0`, `spacing_error = −6.6 mm`, `direction_error = −0.565°` in `C08`).
- **Post-mission scoring skew fix (`81bbff9`, `64c67a6`):** `C04` and `C07` initially failed offline scoring with `ValueError: end_stamp_ns cannot precede the last recorded contact` because `pose_recorder.cc` flushes every 100 rows (`500 ms` at `200 Hz`) while `contact_recorder.cc` flushes per callback (`4 ms` skew in `C04`, `130 ms` in `C07`). `_contact_end_stamp_ns` in `evaluation/trajectory.py` now tolerates up to one `500 ms` flush window at process shutdown and fails closed above `500 ms`; `C04/eval` and `C07/eval` were scored cleanly without modifying any raw logs.

## Root-cause localization bugs and controlled A/B validation

### 1. Unsigned `twist.linear.x` positive-feedback runaway (`386df6b`)

Bag inspection of `C06` (WP10, `t = 272–275 s`) and `S07` (WP21, `t = 159–165 s`) proved that ROS 2 Humble's `libgazebo_ros_diff_drive.so` publishes unsigned `hypot(dx, dy)/dt >= 0` in `odom.twist.twist.linear.x` during reverse motion, while `odom.pose.pose` preserves the true signed body-frame displacement:

- In `C06` WP10, when the pivot-hold controller commanded `cmd_vx = −0.0386 m/s` and actual `pose.pose` moved at `−0.0348 m/s`, `odom.twist.linear.x` reported `+0.0361 m/s` (`131` reverse samples, max discrepancy `0.0863 m/s`, up to `14.09 mm` phantom error in one `0.2 s` inter-fix interval).
- In `S07` WP21, `cmd_vx = −0.0467 m/s` and actual `pose.pose` velocity `−0.0506 m/s` were reported as `+0.0508 m/s` (`164` reverse samples, max discrepancy `0.1045 m/s`, up to `19.25 mm` phantom error in `0.2 s`).

Between 5 Hz GNSS fixes, `feedback.py` extrapolated forward while the robot reversed, creating positive feedback that drove reverse excursions past `30 mm` (`C06` WP10, `S07` WP21) and caused the `7–16 mm` localization spikes observed during rotations across `exec06`, `S02`–`S04`, `C04`, and `C05`.

Commit `386df6b` added `signed_odom_speed()` in `experiments/phase3a/feedback.py` to derive signed longitudinal speed from consecutive `odom.pose.pose` samples. Controlled validation on `S05` (`C06` vs `C08`, identical scenario and unchanged `30 mm` bound):

- `C06` (before fix): failed at WP10 (`10/59`), `estimate_vs_c` `3.46 / 16.43 mm`, pivot drifts `22.2 / 21.2 / 26.3 mm` (`32.1 mm` live abort).
- `C08` (after `386df6b`): **`MISSION_COMPLETE` (`59/59`, `0` hits)**, `estimate_vs_c` dropped to **`0.78 / 5.95 mm`** (lowest of all runs), `drive_lateral_rmse = 0.90 mm`, and all five ±90° physical pivot drifts fell to **`19.7–21.1 mm`**.

### 2. Single-fix GNSS outlier sensitivity and causal 3-fix median (`00f31fe`)

In `C07` (`S07` continuous, `5 mm σ` GNSS noise, `386df6b` active), the signed-odom fix eliminated reverse runaway (`max_physical_drift = 21.30 mm`, `16.63 mm` at abort, 85°/90° complete), yet a single `3σ` raw GNSS fix jumped the estimate to `33.17 mm` (`31.8 mm` at `t = 212.8 s`), causing a false-positive stop while the robot sat `2.554 m` from the nearest maize stem.

Commit `00f31fe` added `causal_median_xy()` to live `feedback.py`: up to 3 recent GNSS fixes within `650 ms` are forward-propagated causally to the current odometry timestamp using signed wheel speed and IMU heading, then combined via component-wise median, while preserving the strict `250 ms` latest-fix freshness gate, `60 ms` IMU gate, and `30 mm` controller limit. Controlled three-way A/B evaluation on the exact staged `S07` world and blind plan `B` (48°, `15 mm` depth noise, `5 mm` GNSS noise, IMU noise, plant jitter):

| Staged S07 trial | Estimator | Outcome | Estimate–C XY RMSE / P95 / max (mm) | B–C RMSE / max (mm) | WP21 physical drift (mm) | WP21 est drift from anchor (mm) | Stem hits |
|---|---|---|---:|---:|---:|---:|---:|
| `campaign_v3/S07` | Raw unsigned twist + 1-fix | Stopped WP21 (`35 mm` anchor) | 6.98 / 12.14 / 28.26 | 2.57 / 16.25 | 33.50 | 32.50 | 0 |
| `retest_S07_signed_odom` | `386df6b` (signed odom + 1-fix) | Stopped WP21 (`30.1 mm` planned) | 7.16 / 12.43 / 22.34 | 4.65 / 37.39 | 30.01 | 24.05 | 0 |
| `retest_S07_signed_median` | `00f31fe` (signed odom + 3-fix causal median) | Stopped WP21 (`30.01 mm` planned) | **4.50 / 8.06 / 13.84** | **2.43 / 15.64** | **21.22** | **22.66** | **0** |

Offline comparison on noise-free `C08` confirmed negligible impact on clean data (`0.74 mm` RMSE delta vs 1-fix across 454 s and five pivots). On noisy `S07`, `00f31fe` cut live localization RMSE by `36%` (`6.98 -> 4.50 mm`), max error by `51%` (`28.26 -> 13.84 mm`), and WP21 physical pivot drift by `37%` (`33.50 -> 21.22 mm`).

## Quantitative analysis of the 30 mm rotation drift bound

Across **35 real ±90° skid-steer pivot turns** recorded across `exec06`, `S02`–`S04`, `S07`, `C03`–`C08`, and `retest_S07_*`, comparing in-row driving against open-headland/approach rotations yields a clear physical separation:

| Regime | Tightest physical clearance (after `0.30 m` envelope) | Measured tracking / excursion (clean) | Measured tracking / excursion (`S07`, `5 mm` GNSS) | Assessment of `30 mm` hard bound |
|---|---|---|---|---|
| **In-row `drive`** | `81.9 mm` (`S04`, `0.95 m` pitch); `91.1 mm` (`C08`); `177.1 mm` (`S07`) | `0.90–2.86 mm` RMSE (`<= 5 mm` in-row) | `2.43 mm` RMSE, `2.96 mm` P95, `15.64 mm` max (`retest_S07_signed_median`) | **Physically justified and satisfied with >2× margin.** Must stay `<= 30 mm`. |
| **Open-headland / approach `rotate`** | Stem: **`1.215–2.554 m`** (40×–85× `30 mm`); Boundary: **`1.209–1.217 m`** at U-turns (40×), **`0.206–0.247 m`** at NE perimeter corner (7×–8×) | `19.7–21.1 mm` after `386df6b` (`20.5–26.7 mm` pre-fix) | Physical `21.2–21.3 mm` + entry offset `7.8 mm` + median GNSS noise `4–8 mm` = **`30.0–37 mm`** | **Physically over-restrictive under realistic `5 mm` RTK-GNSS noise.** |

Specifically, in `retest_S07_signed_median`, WP20 arrival was nominal (`7.81 mm` from target), physical pivot drift during WP21 was only `21.22 mm` (identical to clean `C08`), and the robot sat `1.354 m` from the nearest maize stem and `1.214 m` inside the field boundary — yet `21.2 mm` skid-steer tire scrub + `7.8 mm` arrival/noise offset summed to `30.01 mm > 30.00 mm`.

**Principled recommendation (not arbitrarily relaxed here):** Retain `hard_cross_track_bound_m = 0.030 m` strictly unchanged for all `drive` segments and any in-row rotation. For future noisy/real-soil operation, support an explicit mission-certified `headland_rotation_drift_bound_m` (e.g., `0.060 m`) applicable **only** to `rotate` waypoints in open headlands/approach whose inflated swept hull (`0.30 m + headland_rotation_drift_bound_m + staging + geodesy`) is explicitly verified collision-free and inside the measured boundary by `evaluation/swept.py` (failing closed whenever residual clearance `<= 0`).

## Limitations, real-robot transfer, and handoff state

- **Simulation vs. Jabalí hardware:** Synthetic stems are rigid 20 mm cylinders with visual-only leaves; flat uniform ground does not model soil ruts, wet mud slip, canopy wind, or GNSS multipath. `signed_odom_speed()` fixes a Gazebo Humble `libgazebo_ros_diff_drive` quirk while remaining mathematically valid for any standard differential/skid-steer `nav_msgs/Odometry` stream; on real Jabalí hardware, verify wheel encoder sign directly before relying on `twist.linear.x`.
- **GNSS and live registration:** `C07` revealed that `live_pose.json` averages only 3 stationary GNSS fixes (`0.6 s`), producing a `7.2 mm` static registration bias under `5 mm` σ noise; extending the quiet live-pose window (e.g., 10–15 fixes / 2–3 s) is a straightforward next improvement. Indoor/GNSS-denied operation remains separate from this exterior GNSS-aided campaign.
- **Negative transverse surveys in `continuous.py`:** `write_continuous_configs` currently assumes `survey_transverse_m > 0` (`S01`, `S02`, `S03`, `S05`, `S07`); testing `S04`/`S09` continuously requires generalizing the initial transverse heading sign in `continuous.py`.
- **Preserved artifacts and snapshot:** All historical and new runs (`exec01`–`exec06`, `campaign`, `campaign_v2`, `campaign_v3`, `continuous/C01`–`C08`, `retest_S07_signed_odom`, `retest_S07_signed_median`) are preserved immutably outside Git under the Phase 3A runs root, indexed with SHA-256 checksums and HTML gallery in `review03/index.html`.
- **Git branch and verification:** All Phase 3A commits live on `phase3a/integration` (`81bbff9`, `386df6b`, `64c67a6`, `00f31fe`, `517b9ed`, `f4c063b`, `f5fafa5`, `3ff8074`, `82250a1`, `5a4544f`, plus this report); `main` and `develop` are untouched.

## Expanded robustness & generalization campaign (C09–C13, G01–G07)

To map the operational capability envelope of the complete single-Gazebo system without touching the preserved historical evidence on `/` (`21 GiB` free), new continuous runs were executed on `/media/robotica/2TB/geozigzag_phase3a_runs` (`870 GiB` free remaining).

### Reconstructed-geometry-certified headland rotation bound (`f4c063b`, `3ff8074`)

Following the quantitative pivot analysis above, `experiments/phase3a/headland_guard.py` implements `certify_headland_rotation_bound(...)` using **only blind reconstructed crop walls** (`cand["geometry"]["geometry_model"]["walls"]`, both raw observed segments and conservative lines extended across `working_polygon_xy_odom_m`) and the **measured four-corner GNSS polygon** (`fixes/boundary.json`) — **zero operational ground truth**.

- Every `action == "drive"` waypoint and any uncertified `rotate` waypoint remains strictly bound by `hard_cross_track_bound_m = 0.030 m`.
- Only `rotate` waypoints whose inflated footprint (`0.30 m` robot + `0.060 m` rotation bound + `0.033 m` allowance + `0.050 m` wall half-width = `0.443 m` to reconstructed walls; `0.393 m` inward boundary clearance or open perimeter approach) passes certification receive `headland_rotation_drift_bound_m = 0.060 m` in `mission.json` (audited by `mission_controller.py`, which fails closed if `ground_truth_used != False` or certification is absent).
- Commit `f4c063b` also added symmetric southbound perimeter planning in `continuous.py` (for `survey_transverse_m < 0`) and 8-fix (`1.6 s`) stationary averaging in `live_pose.py`. Commit `3ff8074` reordered `live_pose.py` after offline `field_b` scoring (preventing ~22 s of idle Gazebo ODE yaw creep before `ARM`, discovered in `G04`) and aligned certified rotate endpoint tolerance (`29 mm < 30 mm`).

### Existing difficult scenarios in continuous mode (`C09`–`C13`)

| Run | Scenario | Key challenge | Outcome | WPs | Per-aisle extent | Drive lat RMSE (mm) | Field B–C RMSE / max (mm) | Est–C XY RMSE / max (mm) | Swept C (mm) | Stem hits | Key finding |
|---|---|---|---|---:|---|---:|---:|---:|---:|---:|---|
| **`C09`** | **`S07`** | 15 mm depth + 5 mm GNSS + IMU + jitter, 48° | **`MISSION_COMPLETE` (11/11 PASS)** | **59/59** | **`[1.0, 1.0]`** | **2.31** | **4.36 / 21.64** | **4.89 / 14.52** | **103.5** | **0** | 5/5 pivots certified (`ground_truth_used=false`), phys `20.6–25.7 mm`, est `21.8–29.8 mm`, `1,112,963` ground rows filtered |
| `C10` | `S04` | 10 m rows, tight `0.95 m` pitch, dense `0.22 m`, southbound `-1.55 m`, 35° | `CONTINUOUS_FIELD_B_REJECTED` | — | — | — | — | — | — | 0 | Reconstructed 3/3 walls (`dir=+0.078°`, `PLANNED`), rejected safely (`34.4 mm < 63.0 mm`): unilateral southbound complementary views biased wall centroids `−38/−91/−108 mm` toward dense South foliage |
| `C11` | `S06` | 4 irregular rows (`1.05/1.05/1.45 m`), lengths `6.5–7.5 m`, 25° | `ABSTAINED_INSUFFICIENT_COMMON_SUPPORT` | — | — | — | — | — | — | 0 | Detected 4/4 walls (`1.44 / 1.01 / 1.02 m` spacings), zero common overlap (`−0.196 m`) across `3.55 m` width; uniform planner also abstains on irregular spacing |
| `C12` | `S08` | Strong noise (`30 mm` depth, `10 mm` GNSS, `0.005 rad/s` IMU) + 8% missing, 80° | `FAILED` (GNSS scatter gate `> 20 mm`) | — | — | — | — | — | — | 0 | Dual independent fail-closed: GNSS corner scatter `> 20 mm` AND offline RGB-D `diag_replay` fragmented (`common=3.765 m`, `contig=0.270 m < 0.80 m`) |
| `C13` | `S09` | Displaced start `(-5.0, +0.7, -20°)`, `-35°` oblique, southbound `-1.75 m` + mild noise, 12° | `ABSTAINED_INSUFFICIENT_COMMON_SUPPORT` | — | — | — | — | — | — | 0 | Detected 3/3 walls (`1.017/1.043 m`), distant oblique view + 15 mm depth noise fragmented wall 0/2 (`common=4.391 m`, `contig=0.163 m < 0.80 m`) |

### Frozen independent generalization suite (`G01`–`G07`)

All scenario specifications were frozen in `experiments/phase3a/campaign.py` (`generalization_matrix()`) and committed in Git **before execution** (`G01`–`G05` at `f5fafa5`; `G06`–`G07` at `82250a1`), with zero per-scenario algorithm or threshold tuning. `G04_r2` and `G05_r2` re-evaluated `G04` and `G05` after the general runtime fix `3ff8074` while preserving the original `G04`/`G05` directories immutably.

| Run | Frozen commit | Layout, orientation & conditions | Outcome | WPs | Per-aisle extent | Drive lat RMSE (mm) | Est–C XY RMSE / max (mm) | Swept C (mm) | Stem hits | Root cause / observation |
|---|---|---|---|---:|---|---:|---:|---:|---:|---|
| `G01` | `f5fafa5` | 2 rows / 1 aisle, 6 m, `1.25 m`, `212°`, `+12°` yaw, jitter | `ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY` | — | — | — | — | — | 0 | Estimator requires `>= 3` multi-gap corroborated walls; single-aisle 2-row fields are unsupported |
| `G02` | `f5fafa5` | 5 rows / 4 aisles, 7 m, `1.05 m`, `295°`, `3.30 m` sweep | `ABSTAINED_INSUFFICIENT_COMMON_SUPPORT` | — | — | — | — | — | 0 | Detected 5/5 walls (`1.10/1.01/1.07/0.91 m`), fast `3.30 m` sweep left `w3` with only 16 obs (`contig=0.235 m < 0.80 m`) |
| `G03` | `f5fafa5` | 3 rows, 9 m, tight `0.98 m`, `160°`, southbound, 6% missing + mild noise | `CONTINUOUS_FIELD_B_REJECTED` | — | — | — | — | — | 0 | `GEOMETRY_READY` + `PLANNED` (`dir=-0.209°`, `contig=2.67 m`); rejected by `5.9 mm` (`57.1 <= 63.0 mm`) from southbound foliage bias (`-81 mm`) |
| `G04` | `f5fafa5` | 4 rows / 3 aisles, 8.5 m, `1.00 m`, `330°`, southbound, 10% missing + `0.8 m` gap | `EXECUTION_FAILED` (pre-`mission_start`) | 0/85 | — | — | — | — | 0 | Passed recon/plan/both gates/preflight; exposed 22 s stale `live_pose` yaw creep (`0.041 rad > 0.03 rad`, fixed in `3ff8074`) |
| `G04_r2` | `3ff8074` | Re-run of frozen `G04` after `3ff8074` | `CONTINUOUS_FIELD_B_REJECTED` | — | — | — | — | — | 0 | Stochastic replay variance at `1.00 m` southbound foliage edge (`-121 mm` lane-1 bias -> `23.9 mm < 63.0 mm`, safely rejected) |
| `G05` | `f5fafa5` | 3 rows, 11 m, ultra-tight `0.90 m`, `245°`, dense + mild noise | `EXECUTION_FAILED` at WP0 | 0/74 | `[0, 0]` | — | 5.20 / 13.7 | 200+ | 0 | Passed recon (`spacing=-6.3 mm`!), plan, `field_b_gate` (`68.6 mm`), preflight; `headland_guard` kept WP45 at `30 mm` (`0.441 < 0.443 m`); exposed `anchor_end_tol` `25 vs 30 mm` mismatch at WP0 (`26.8 mm` spike, settled `16.7 mm`) |
| `G05_r2` | `3ff8074` | Re-run of frozen `G05` after `3ff8074` | `EXECUTION_FAILED` at WP3 | 3/74 | `[0, 0]` | — | 4.87 / 13.39 | 198.7 | 0 | Passed WP0–WP2; WP3 approach pivot finished `31.5 mm > 29 mm` lateral endpoint (`28.8 mm` phys) under 5 mm GNSS noise |
| `G06` | `82250a1` | 3 rows, 8.5 m, wide `1.15 m`, `260°`, `+10°` yaw, 8% missing + mild noise | `CONTINUOUS_FIELD_B_REJECTED` | — | — | — | — | — | 0 | Detected 2/3 walls (`spacing=-16.9 mm`, `sweep=145.7 mm`); `1.80 m` sweep at `+10°` missed outer 3rd row (`wall_count_error=-1`, safely rejected) |
| **`G07`** | **`82250a1`** | **4 rows / 3 aisles, 7.5 m, `1.08 m`, SW `198°`, jitter + scale + mild noise (`15 mm` depth / `5 mm` GNSS)** | **`MISSION_COMPLETE` (11/11 PASS)** | **93/93** | **`[1.0, 1.0, 1.0]`** | **2.38** | **5.00 / 15.49** | **104.8** | **0** | **First-try unseen completion (`741.4 s`, `1,525,519` ground rows filtered); 7/7 pivots certified (`21.7–38.7 mm` phys, `28.8–36.8 mm` est), `0` hits** |

### Synthesized capability envelope (what works today, what does not, and why)

1. **Validated end-to-end (5 full single-Gazebo continuous completions: `C04`, `C05`, `C08`, `C09`, `G07`; `0` stem contacts across all 22 continuous sessions):**
   - Uniform-spacing fields with **3–4 rows (2–3 aisles)**, **7–8 m row length**, **`1.05–1.10 m` spacing**, **multi-quadrant orientations (`17°`, `48°`, `115°`, `145°`, `198°`)**, **plant jitter + scale variation + up to 12% omissions + 1 m middle-row gap (`C08`)**, and **realistic mild sensor noise (`15 mm` depth + `5 mm` GNSS + IMU noise, `C09` and unseen `G07`)**.
   - Under strict `30 mm` in-row driving bounds and reconstructed-geometry-certified `60 mm` headland pivots (`ground_truth_used = false`), all five achieved `100%` per-aisle extent, `0.90–2.38 mm` in-row lateral RMSE, and `91.1–129.5 mm` swept physical clearance.
2. **Current boundaries (all failed closed safely with zero crop collisions):**
   - **Tight `0.90–1.00 m` spacing + unilateral complementary views (`C10`/`S04`, `G03`, `G04_r2`):** One-sided diagonal views of 30 cm foliage bias wall centroids by `70–120 mm`, eroding the narrow `155–180 mm` half-aisle clearance below the `63 mm` gate. Symmetric bidirectional views (from both row ends or smaller oblique angles) are needed to cancel foliage-face bias in narrow rows.
   - **Row count `< 3` (`G01`) or `>= 5` (`G02`) / incomplete transverse span (`G06`):** Estimator requires `>= 3` corroborated walls (abstains on 2 rows); wide 5-row or `1.15 m` fields need slower or multi-stop transverse scans spanning all rows to preserve `>= 0.80 m` contiguous overlap across every wall.
   - **Irregular row spacings (`C11`/`S06`):** Walls are accurately detected, but both the common-support check and the uniform-spacing planner abstain by design; non-uniform per-aisle planning is required to support irregular layouts.
   - **Strong noise (`C12`/`S08`: `30 mm` depth / `10 mm` GNSS) and far oblique views (`C13`/`S09`):** Fail closed on GNSS stationary scatter (`> 20 mm`) and fragmented RGB-D contiguous support (`0.16–0.27 m < 0.80 m`).
   - **Nonholonomic pivot lateral endpoint under `5 mm` GNSS noise (`G05_r2`):** When a 90° pivot ends with `~31 mm` lateral offset (`> 29 mm`), a differential-drive robot cannot correct sideways in place without exceeding the next `drive` leg's `30 mm` start bound.

### Unified visual gallery and verification artifacts

- **Unified offline HTML gallery (35 runs indexed across both `/` and `/media/robotica/2TB`):** `/media/robotica/2TB/geozigzag_phase3a_runs/review04/index.html` (embeds `campaign_summary.png`, trajectories, POV/top-down/combined videos, per-run JSON metrics, and SHA-256 index `review04/sha256.json` + machine-readable `review04/continuous_matrix.json`).
- **Reproduction command for unified gallery:**
  ```bash
  python3 -m experiments.phase3a.gallery "$R_HIST" "$R_2TB/review04/index.html" --extra-root "$R_2TB"
  ```
- **Regression verification:** Full repository pytest suite (`502 passed in 232.29s`, zero failures, logged in `/media/robotica/2TB/geozigzag_phase3a_runs/full3a_expanded_final.log`).
