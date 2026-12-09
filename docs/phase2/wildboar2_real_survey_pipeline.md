# GeoZigZag Phase 2 — Real Wildboar 2 (Jabalí 2) Field Survey Pipeline

Date: 2026-12-09
Branch: `phase2/reusable-pipeline`
Worktree: `/home/robotica/.codex/worktrees/phase2-sensorless-execution/GeoZigZag`

## 1. Test Rosbag Verification (`geozigzag_survey_20261209_111319`)

Immutable local copy:
- Path: `/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2/geozigzag_survey_20261209_111319`
- `geozigzag_survey_20261209_111319_0.db3` SHA-256: `26bdb29a645fbc5c2aca00350cf0aa40099bd3edb699bb885852f4282d86344d`
- `metadata.yaml` SHA-256: `baf0b9f859ea78507085ffebaf78847b92196cb7fd019bf0e5b62c01882da199`
- SQLite integrity check: `ok`, duration `5.687 s`, total messages `4,392`.

### Sensor, Encoding, Calibration, Sync & TF Findings

| Item | Observed Value on Wildboar 2 | Adaptation Required vs Gazebo Nominal |
|---|---|---|
| RGB topic & encoding | `/wildboar2/zed/rgb/color/rect/image`, `bgra8`, `672x376`, `step=2688` | Added `bgra8`/`bgr8`/`rgba8` decoding (Gazebo only accepted `rgb8`). |
| Depth topic, encoding & units | `/wildboar2/zed/depth/depth_registered`, `32FC1`, `672x376`, metres (`0.208–5.000 m`), `nan` + `+inf` present | Added `32FC1` (m) and `16UC1` (mm → m); retains finite positive values. |
| CameraInfo | `zed_left_camera_frame_optical`, `672x376`, `plumb_bob`, `D=0`, `fx=fy=261.246124`, `cx=348.163025`, `cy=193.862732` | `rgb/camera_info` has 85 msgs vs `depth/camera_info` 84 msgs (`rgb_info_only=1`). Removed brittle global stamp-set equality check; validates calibration per paired RGB-D frame. |
| RGB-D synchronization | 84 RGB (~15 Hz), 83 Depth (~15 Hz) → **83/83 exact-stamp pairs** (`delta_ns = 0`, 1 trailing RGB unpaired) | Supports exact pairing (`rgbd_sync_tolerance_ns=0`) and optional bounded nearest-neighbor pairing. |
| TF tree & extrinsics | Dynamic `odom -> base_footprint` (170 msgs, ~30 Hz), static `base_footprint -> base_link` (`z=+0.14130 m`), `base_link -> zed_camera_link` (`[0.18002, 0.0, 0.14300] m`), `base_link -> zed_left_camera_frame_optical` (`[0.17002, 0.05995, 0.15800] m`, RPY `[-90, 0, -90]°`) | **83/83 exact-stamp TF lookups** `odom -> zed_left_camera_frame_optical`. Increased TF buffer cache from `250 s` to `3600 s` for full field surveys; configurable `odom_frame`. |
| Primary odom vs TF | `/wildboar2/odom` (`odom -> base_footprint`) vs `/tf` `odom -> base_footprint`: **170/170 shared stamps, max residual `0.0`** | Confirmed identical. |
| ZED pose status | `/wildboar2/zed/pose/status` (`zed_msgs/msg/PosTrackStatus`) | `zed_msgs` is not installed on the workstation; bag readers only deserialize required standard topics. |
| Segmentation | Lab test bag has no orange crop walls (`height_band` `0.15–1.80 m` in `odom` Z cleanly separates walls/objects from floor `z ≈ -0.029..-0.010 m`) | Configurable `segmentation.mode`: `hsv`, `height_band`, `hsv_and_height`, `hsv_or_height` (Gazebo default `hsv` unchanged). |

### Odometry Comparison & Reference Analysis (`phase2_odom_compare.py`)

The three odometry streams do **not** share the same `child_frame_id` or origin:
1. `/wildboar2/odom`: `frame_id="odom"`, `child_frame_id="base_footprint"`, 170 msgs (29.95 Hz).
2. `/wildboar2/wheel/odometry`: `frame_id="odom"`, `child_frame_id="base_link"`, 141 msgs (24.92 Hz).
3. `/wildboar2/zed/odom`: `frame_id="odom"`, **`child_frame_id="zed_camera_link"`**, 85 msgs (14.98 Hz), starting at `(-0.1438, +0.1861, -0.0350) m` in ZED's internal `odom` frame.

`geozigzag/phase2_odom_compare.py` converts `zed/odom` from `zed_camera_link` to `base_link` using `inv(T_base_link->zed_camera_link)` from `/tf_static`, then aligns all three trajectories at `t0` via `SE(2)` relative-to-start in `base_link`. On the stationary 5.69 s test bag:
- Path lengths: primary `0.0014 m`, wheel `0.0011 m`, ZED `0.0090 m`.
- Aligned XY RMSE vs primary odom: wheel `0.000044 m` (max `0.00010 m`), ZED `0.000359 m` (max `0.00061 m`).

## 2. Single Command for the Full Field Rosbag

Copy directly from Jetson (read-only) and run the complete pipeline (`reconstruction` → `odometry_comparison` → `planner` → `visualization`):

```bash
bash scripts/phase2/run_wildboar2_pipeline.sh --from-jetson ~/rosbags/<NOMBRE_ROSBAG>
```

Or process an already-copied local rosbag:

```bash
bash scripts/phase2/run_wildboar2_pipeline.sh --bag /ruta/al/rosbag
```

Optional overrides:
- `--row-direction-deg auto|<deg>`: data-driven orientation by default (`auto`), or explicit bearing.
- `--segmentation-mode height_band|hsv|hsv_and_height|hsv_or_height`: default `height_band`.
- `--out <dir>`: explicit output directory (refuses to overwrite existing non-empty directories).

Safety guards:
- `--execute` is **hard-blocked** for any `real_robot` / `offline_survey_only` configuration.
- No GNSS is used; no field geometry is presupposed (`row_direction_deg: "auto"`, arbitrary wall count `>= 2` / lane count `>= 1`).
- Every parameter in `field_geometry.json` and `mission_candidate.json` is explicitly separated under `parameters_by_status`: `detected`, `inferred`, and `configured`.

## 3. Outputs Produced per Run

Under `<output_root>/run-<UTC>/` (or `--out <dir>`):
- `manifest.json`: run status, SHA-256 hashes, safety flags (`physical_robot_accessed: false`, `gnss_used: false`).
- `reconstruction/`: `observations.jsonl`, `frame_processing.json`, `reconstruction_preliminary.json`.
- `odometry/`: `odometry_comparison.json`, `odometry_comparison.png`.
- `planning/`: `field_geometry.json`, `planner_request.json`, `planner_response.json`, `mission_candidate.json` (or `abstention_report.json` if insufficient/ambiguous).
- `visualizations/`: `topdown_reconstruction.png`, `topdown_reconstruction.svg`, `sample_rgbd_panels.png`.
