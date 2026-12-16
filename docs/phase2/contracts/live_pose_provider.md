# Live Guided Acquisition — Pose-Source-Independent Interface Contract (v1.0)

This contract decouples GeoZigZag's incremental RGB-D perception and geometry guidance engine from any specific localization algorithm or ROS topic layout. It coordinates live Studio acquisition with Astra's Phase 2.8 causal localization work (`experiments/phase28/localize.py`) without modifying `experiments/phase28/*` or hard-coding runtime dependencies on research scripts.

## 1. Core Data Structures (`geozigzag/live_pose_interface.py`)

### `LivePoseSample`
Canonical base-frame pose sample (`base_link` or normalized to `base_link`) at header timestamp `stamp_ns`:

| Field | Type | Description |
| :--- | :--- | :--- |
| `stamp_ns` | `int` | Header timestamp of the sensor/filter sample (nanoseconds). |
| `receive_ns` | `int` | Monotonic or ROS receipt timestamp when observed (nanoseconds). Used to enforce causal availability. |
| `x_m`, `y_m`, `z_m` | `float` | Metric position in local `odom` frame (`m`). |
| `yaw_rad` | `float` | Heading in `odom` frame (`rad`). |
| `qx`, `qy`, `qz`, `qw` | `float` | Unit quaternion representing `R_odom_base` (`3D` attitude). |
| `source_id` | `str` | Provenance identifier (e.g., `tf_odom_base`, `odom_topic`, `zed_odom`, `wheel_odom`, `phase28_wheel_imu`, `phase28_ekf_heading`). |
| `quality_ok` | `bool` | Whether covariance/continuity checks consider the sample usable. |

### `PoseQualitySnapshot`
Bounded localization health telemetry consumed by `LiveDiagnosticsTracker`:
- `source_id`, `available` (`bool`), `sample_count` (`int`), `rate_hz` (`float`), `last_stamp_ns`, `last_receive_ns`, `last_age_s` (wall age since last received sample), `jump_count` (single-step displacement > threshold), `dropped_invalid_count`, `reason`.

### `PoseProvider` Protocol
Any live localization backend implements:
```python
class PoseProvider(Protocol):
    source_id: str
    def lookup_optical_transform(
        self,
        exposure_ns: int,
        receive_cutoff_ns: int,
        optical_frame: str,
        *,
        max_age_ns: int = 150_000_000,
    ) -> tuple[TransformProxy, LivePoseSample] | tuple[None, str]: ...
    def snapshot_poses(self, limit: int = 1000) -> list[dict[str, float]]: ...
    def quality(self, now_monotonic_s: float) -> PoseQualitySnapshot: ...
    def recent_jump_count(self) -> int: ...
    def total_travel_m(self) -> float: ...
```

## 2. Causality & Extrinsic Composition Rules

1. **No future poses:** A pose sample is eligible for an RGB-D pair only if `sample.receive_ns <= receive_cutoff_ns`, `sample.stamp_ns <= exposure_ns`, and `0 <= (exposure_ns - sample.stamp_ns) <= max_age_ns`.
2. **No post-hoc smoothing or trajectory rewriting:** Incremental perception keeps projected observations fixed once emitted unless the user selects a new session/source.
3. **Bounded memory:** Every provider holds at most `maxlen=600` pose samples in a ring buffer (`deque`).
4. **Static extrinsic normalization (`StaticExtrinsicCache`):**
   - Resolves rigid SE(3) chains across `/tf_static` (and dynamic `/tf` overrides in `TF_DYNAMIC_PREFERRED_EDGES` for `zed_camera_center -> zed_{left,right}_camera_frame` when dynamic transforms are active).
   - Composes `T_odom_optical = T_odom_base * T_base_optical` uniformly across all pose sources (`tf`, `odom`, `zed_odom`, `wheel_odom`, `planar_stream`, and Phase 2.8 candidates).
   - Resolves `z_datum_m` (`base_footprint -> base_link` height) so planar `(x, y, yaw)` providers place the optical center at the exact recorded camera height (`p = Rz(yaw) @ t_base_to_optical + [x, y, z_datum_m]`), matching `experiments/phase28/replay.py`.

## 3. Coordinating with Phase 2.8 (`PlanarPoseStreamProvider`)

Astra's Phase 2.8 localizer emits causal planar `(stamp_ns, receive_ns, x_m, y_m, yaw_rad)` states (`Sample` in `experiments/phase28/localize.py`). Integration uses two non-invasive adapters in `geozigzag/live_pose_interface.py`:
- **`PlanarPoseStreamProvider`:** Generic provider accepting any external `push_planar_pose(stamp_ns, receive_ns, x_m, y_m, yaw_rad)` feed (from a Phase 2.8 node, replay bridge, or synthetic fixture).
- **`Phase28WheelImuBridge`:** Optional runtime adapter that lazily imports `PlanarEKF` and `CONFIG` from `experiments.phase28.localize`, transforms incoming wheel forward velocity + IMU attitude/gyro rate via `StaticExtrinsicCache.base_to_imu`, and forwards causal estimates (`wheel_imu` or `ekf_heading`) into `PlanarPoseStreamProvider`. If `experiments/phase28` is absent (e.g. a Studio-only deployment), the capability cleanly reports unavailable without breaking core Studio imports.
