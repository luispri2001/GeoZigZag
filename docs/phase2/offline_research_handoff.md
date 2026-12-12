# GeoZigZag offline research handoff

The offline research stage is closed for operator review. The recommended
configuration is the existing robust, evidence-based reconstruction pipeline,
with the wheel odometry topic omitted from the **recording**. Keep primary EKF
and ZED odometry candidates and the camera, TF, IMU and RTK inputs. This is a
recording and replay recommendation. Physical producer inputs, including
wheel sensing used by the EKF, remain necessary unless separately validated.

## Recommended inputs

The table gives the recorded names for Wildboar 2. Preserve actual header and
receive timestamps, paired frame identities, calibration epochs and topic
names expected by the reader.

| Role | Record or preserve |
|---|---|
| Paired imagery | `/wildboar2/zed/rgb/color/rect/image` and `/wildboar2/zed/depth/depth_registered` |
| Exact-stamp calibration | `/wildboar2/zed/rgb/color/rect/camera_info` and `/wildboar2/zed/depth/camera_info` |
| Continuous pose and alternate candidate | `/wildboar2/odom` and `/wildboar2/zed/odom` |
| Pose and sensor transforms | `/tf` including `odom -> base_footprint` and required camera edges; `/tf_static` for the base, optical, IMU and antenna chains |
| Independent attitude evidence | `/wildboar2/imu` |
| Geographic reference and RTK quality | `/wildboar2/fix`, `/wildboar2/navpvt`, and the existing receiver telemetry when available: `fix_velocity`, `navheading`, `navrelposned`, `navstatus`, `navstate`, `navsvin`, `rxmrtcm`, `navclock`, `monhw`, `aidalm` and `aideph`, all under `/wildboar2/` |
| Replay omission | `/wildboar2/wheel/odometry` can be omitted from this profile while retaining its upstream use where configured |

The acquisition candidate is **JPEG Q90 RGB with original Float32 depth, at
the original cadence and resolution**. The codec study measured approximately
48.2% less SQLite storage across the three development recordings while
preserving geometry and missions. This does not establish Jetson codec cost,
real-time transport compatibility, HSV equivalence or validation of a combined
live recording profile. Keep the current compatible recording workflow until
paired Jetson recording, readback and replay validation is available.

## Basis for the selection

| Phase 2.5 configuration | Offline evidence on Straight and both Roundtrips |
|---|---|
| Existing robust pipeline without recorded wheel odometry | Identical reference geometry and mission JSONs. Fastest measured equivalent configuration, 143.78 s across the three recordings versus 196.17 s for full data. |
| Remove recorded primary odometry, retain pose TF | The stock reader refused the missing topic. A pose-only bridge reproduced the three reference missions within 0.1 micrometres, but still depends on the external pose producer and took 145.69 s. |
| Grounded camera odometry with registered depth, RTK and IMU | Geometry recovered, but two clearance abstentions and one mission 6.06 m from the reference. Its faster replay does not deliver equivalent results. |
| RTK plus IMU without recorded odometry | No independently validated heading and dense pose on these recordings. The held-out inertial yaw check failed and the study issued no replacement poses. |

Timings are descriptive workstation results. They establish neither savings on
the target robot nor that the measured timing difference between comparable
variants is statistically repeatable. Recorded topics do not identify their
publishers; the study does not authorize removal of EKF, RTAB-Map, ZED tracking
or physical inputs. The ground-normalized method and synthetic TF bridge are
research code only.

No repeatable fixed minimum acquisition was established. Geographic accuracy
remains unvalidated against independently surveyed ground truth. Phase 2.4
coverage passes refer to synthetic fixtures, while Phase 2.5 agreement refers
to existing recorded reference outputs. Failed configurations, trajectory
diagnostics and their reproduction material remain in the scientific archive.

- [Phase 2.5 measured Git tag](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase25/lightweight-localization)
- [Phase 2.5 instructions](../../experiments/phase25_lightweight_localization/README.md)
- [Phase 2.5 evidence index](https://docs.google.com/document/d/1WISbjYzFQbz2ottIuM7vmiUSSDT6x3NU/edit)
- [Consolidated prior scientific evidence](https://docs.google.com/document/d/1zWjPzo3XJlb-6oAviuLj85HPBcP61Ra1/edit)
