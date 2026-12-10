# GeoZigZag Phase 2 — Real Wildboar 2 (Jabalí 2) Field Survey Pipeline

Date: 2026-12-10
Branch: `phase2/reusable-pipeline`
Baseline Tag: `phase2-wildboar2-experimental-baseline-2026-12-10` (`73a40dd` algorithm baseline + consolidation docs)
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
- `--time-window-ns START_NS,END_NS`: restrict reconstruction, odometry comparison, and planning to a valid contiguous time segment without modifying or duplicating the source rosbag.
- `--complete-experimental-mission`: generate `planning/parameter_summary.json`, `planning/experimental_parameter_completion.json`, per-odometry experimental proposals, and `visualizations/topdown_experimental_*.{png,svg}` alongside automatic outputs.
- `--skip-odom-recon-compare`: skip the secondary `wheel_odom` / `zed_odom` bag replays when only primary EKF reconstruction is required.
- `--out <dir>`: explicit output directory (refuses to overwrite existing non-empty directories).

Standalone odometry validity & segmentation analyzer (read-only):
```bash
python3 scripts/phase2/analyze_odom_validity.py \
  --bag /path/to/rosbag \
  --out /path/to/odometry_validity_dir
```
Emits `odometry_validity.json`, `odometry_validity_timeline.csv`, and `odometry_validity.png` identifying plausible vs. divergent intervals and non-bridged `--time-window-ns` segments.

Safety guards:
- `--execute` is **hard-blocked** for any `real_robot` / `offline_survey_only` configuration (exits `2`).
- No GNSS is used; no field geometry is presupposed (`row_direction_deg: "auto"`, arbitrary wall count `>= 2` / lane count `>= 1`).
- Automatic acceptance gates and collision clearance guards (`clearance_m`) remain strict; experimental completions use explicit `assumed` / `inferred` provenance records and remain labeled `unvalidated_experimental_proposal`.

## 3. Outputs Produced per Run

Under `<output_root>/run-<UTC>/` (or `--out <dir>`):
- `manifest.json`: run status, SHA-256 hashes, safety flags (`physical_robot_accessed: false`, `gnss_used: false`).
- `reconstruction/`: `observations.jsonl`, `frame_processing.json` (includes `tf_static_dynamic_conflicts`, `camera_info_calibration`, `time_window_ns`), `reconstruction_preliminary.json`.
- `odometry/`: `odometry_comparison.json`, `odometry_comparison.png`, `odom_reconstruction_comparison.json`, `experimental_mission_comparison.json`, `reconstructions/{wheel_odom,zed_odom}/`.
- `planning/`: `field_geometry.json`, `planner_request.json`, `planner_response.json`, `mission_candidate.json` (or `abstention_report.json` on `ABSTAINED_*`), always `parameter_summary.json`, plus `experimental_*` files when `--complete-experimental-mission` is active.
- `visualizations/`: `topdown_reconstruction.{png,svg}`, `sample_rgbd_panels.png`, `topdown_experimental_mission.{png,svg}`, `topdown_experimental_{wheel_odom,zed_odom}.{png,svg}`.
- `FIELD_EVALUATION_REPORT.md`: human-readable offline evaluation report.

## 4. Pipeline Capabilities & Hardening Summary (`c758d3c` → `73a40dd`)

1. **Variable `CameraInfo` handling (`c758d3c`):** Causal per-frame calibration association on RGB and Depth, configurable drift/structural limits, transition mismatch accounting, and manifest audit logging (`fx/fy: 261.21643 → 261.34424 px` transition handled cleanly).
2. **`/tf` vs `/tf_static` conflict resolution & odom segmentation (`5224ff4`):** Explicit policy resolving the ZED `zed_camera_center -> zed_left_camera_frame` conflict using dynamic `/tf`, preventing mid-bag static republication (`t ≈ 164.7 s`) from wiping earlier TF history, paired with multi-source kinematic segmentation (`analyze_odom_validity.py`).
3. **Coherent orientation-family scoring (`37ea151`):** `_discover_orientation_families` ranks candidate axes by a 4-factor composite `quality_score` combining continuous multi-wall observation support, longitudinal coverage continuity, parallelism (angular spread + line RMSE), and spacing coherence instead of raw wall count.
4. **KDE wall association & irregular-spacing reporting (`73a40dd`):** `_associate_physical_walls` replaces greedy sequential `0.30 m` bucketing with frame-deduplicated `O(N)` 1D Gaussian KDE peak-and-valley association (`h = max(0.05, 0.40 * offset_gap)`), plateau-aware topological prominence filtering (`rel_prom >= 0.50`), valley-clipped clutter rejection, multi-frame support gating, MAD/RMS uncertainty metrics, and inlier-majority spacing inference.

## 5. Full Real Field Rosbag Evaluation (`geozigzag_field_20261209_130857`)

Immutable local copy: `/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2/geozigzag_field_20261209_130857` (`_0.db3` SHA-256: `61edb3fbe9f2ccbb4c18e12596a07104f088f0c53a97ea75d9e2d286b4751f6f`).

Due to an unintentional in-place spin and sensor/EKF reset (`t ≈ 116.5–174.15 s` containing a `238.5 m` EKF jump, a `43.9 m` ZED jump, and an image gap between `~150` and `~175 s`), the bag is evaluated as two non-bridged valid segments under `/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-WILDBOAR2-SURVEY-002/`:

- **Segment A (`0.0–116.5 s`, `--time-window-ns 1796818138759753123,1796818255259753123`):**
  - *v3 baseline (`5224ff4`):* Primary EKF `102.8° ± 2.93°` across 12 macro groups, Wheel `ABSTAINED_ORIENTATION_AMBIGUOUS` (`93.2° vs 104.1°`), ZED `162.9°`.
  - *`orient_fix` (`37ea151`):* Primary EKF corrected to `41.0° ± 2.68°` (2.41× quality margin) and ZED to `36.8° ± 2.47°`, but sequential `0.30 m` bucketing still fragmented walls into `22` clusters with `21` mixed gaps (`0.09–1.09 m`).
  - *`wall_assoc_fix` (`73a40dd`):* Primary EKF reduces `22` slices to **`7` distinct physical walls** (`763` intra-frame duplicate weights, `204` clutter obs filtered) with **6 navigable gaps** `[1.214, 2.056, 1.158, 1.013, 1.132, 1.371] m` (`0` sub-navigable slivers), median **`1.186 m ± 0.113 m` MAD** (`inferred`), and `lane_count = 6` (`inferred`). Automatic planner truthfully abstains with `ABSTAINED_SPACING_INCONSISTENT` due to the real `2.056 m` double/unobserved-row bay; experimental completion yields `EXPERIMENTAL_PLANNED` (`33.42 m`, `101 wps`, `min_clr = 0.400 m`, mandatory `D=1/I=2/A=3`). ZED (`36.8°`) cleans to `6` walls (`0` slivers); open-loop Wheel stays `ABSTAINED_ORIENTATION_AMBIGUOUS` (`169.8° vs 69.7°`) due to `~25–45°` rotational slip across grass turns.

- **Segment B (`174.15–210.69 s`, `--time-window-ns 1796818312905366227,1796818349450000000`):**
  - *v2 baseline (`5224ff4`):* Scattered bearings across odometries (`EKF 63.0° / Wheel 28.7° / ZED 93.3°`), EKF stub route `1.12 m` / `6.15 m`.
  - *`orient_fix` (`37ea151`):* All 3 odometries aligned within `4.3°` (`34.8° / 32.5° / 36.8°`), but EKF walls still split into `5` slices (`[0.509, 0.467, 0.884, 0.159] m`) → `ABSTAINED_SPACING_INCONSISTENT`.
  - *`wall_assoc_fix` (`73a40dd`):* **All 3 odometries achieve automatic `GEOMETRY_READY`**:
    - **Primary EKF (`34.8° ± 2.62°`):** **`PLAN_READY_EXECUTION_DISABLED`** (`planner=PASS`, `mission_export=PASS_PLAN_ONLY`) with **`2` walls** `[-24.662, -23.637] m`, **`1.025 m` (`detected`)**, `1` lane (`inferred`), `10.19 m` span (`inferred`), `25 wps`, `11.68 m`, `min_clr = 0.513 m` (`D=2/I=3/A=1` with only `headland_m` assumed).
    - **Wheel (`32.5° ± 2.71°`):** `GEOMETRY_READY` (`4` walls, `3` lanes, `1.228 m ± 0.203 m` `detected`, `42.72 m`, `min_clr = 0.400 m`).
    - **ZED (`36.8° ± 2.60°`):** `GEOMETRY_READY` (`5` walls, `4` lanes, `1.182 m ± 0.139 m` `detected`, `63.42 m`, `min_clr = 0.397 m`).

## 6. Known Limitations & Pending Tasks

### Known Limitations
- **Survey recording continuity:** An in-place spin (`116.5–174.15 s`) caused EKF divergence and ZED reset, splitting the bag into two disjoint segments without a validated transform bridging them.
- **Open-loop wheel slip on grass:** Extended multi-turn trajectories on Wheel odometry suffer heading drift (`~25–45°`), preventing single global orientation consensus over `> 100 s` loops.
- **Endpoints & headlands:** Physical crop-row endpoints remain predominantly `inferred` (`segmentation_boundary` / `image_boundary` limits rather than directly observed terminals), and Phase 2 perception does not verify free headland depth beyond row ends (`headland_m` always `missing`/`assumed` unless manually entered).
- **Uniform-spacing planner assumption:** `plan_mission_from_geometry` / `local_coverage_request` construct a constant-pitch lane grid (`anchor + k * row_spacing_m`), so irregular multi-bay fields like Segment A (`2.056 m` wide gap) still abstain automatically under `ABSTAINED_SPACING_INCONSISTENT`.

### Prioritized Pending Tasks
1. **Non-uniform / variable `lane_offsets_m` planning (next backend task):** Extend `plan_mission_from_geometry` and `local_coverage_request` to plan directly from verified navigable wall-pair centerlines (`lane_offsets_m`) and explicit missing-row bay handling without equal-spacing phase drift.
2. **Web UI Field Survey integration (`Codex` scope):** Build `web/` views consuming `parameter_summary.json`, `GET /api/phase2/runs`, `POST /api/phase2/plan`, provenance badges, and operator confirmation gates.
3. **Clean field rosbag & ground-truth campaign:** Capture a smooth multi-row Wildboar 2 survey without sudden obstacle spins, accompanied by manual tape measurements (row spacing, orientation, wall lengths, headland clearances) for quantitative error validation.
4. **Additional acquisition modes (future):** UI-triggered manual rosbag recording (Mode 2) and stationary quick multi-frame snapshot estimation (Mode 3).
5. **Phase 3 (parked):** Live robot execution, controller tuning, and the deferred Gazebo Turn-16 controller diagnostics (`docs/phase2/phase3_deferred_diagnostics.md`).
