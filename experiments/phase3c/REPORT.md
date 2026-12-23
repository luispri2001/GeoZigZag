# GeoZigZag — Phase 3C: Integration of Automatic Field Reconnaissance into GeoZigZag Studio & Original GPS Pipeline

**Branch:** `phase3c/studio-integration` (branched from Phase 3B commit `5d6396c`)  
**Frozen experimental config commit:** `69e86e4`  
**Artifact root (2 TB drive):** `/media/robotica/2TB/geozigzag_phase3c_runs`  
**Visual Evidence Gallery:** `/media/robotica/2TB/geozigzag_phase3c_runs/phase3c_gallery/index.html`

---

## 1. Executive Summary

Phase 3C integrates Phase 3B's sensor-only adaptive bilateral field reconnaissance directly into **GeoZigZag Studio** and **GeoZigZag's original WGS84 GPS mission pipeline**, preserving GeoZigZag's core identity as a **GPS mission generator** and executing missions through **stock ROS 2 Humble `robot_localization` (`/fromLL`) + `Nav2` (`followWaypoints`)** — with **zero** replacement of Nav2, **zero** duplication of planners or geographic conversions, **zero** regressions in manual mode, and **zero** operational use of Gazebo ground truth.

### Key Results (Frozen Configuration, 6/6 Scenarios)
- **6/6 scenarios `MISSION_COMPLETE`** end-to-end from GeoZigZag Studio HTTP API through active reconnaissance, WGS84 mission generation/export, and stock Nav2 GPS execution on a **single live Gazebo instance without restarts or teleportation** — including **`E10_unseen_5row_irreg`**, a brand-new 5-row irregular holdout field tilted at `-37°` never seen during development.
- **`81 / 81` Nav2 GPS goals completed** across **`16 / 16` aisles** (total **`373` standard WGS84 waypoints** exported across all 4 GeoZigZag formats: `waypoints.yaml`, `waypoints.csv`, `route.geojson`, `mission.waypoints`).
- **`0` physical crop collisions** across **`2,401,694`** recorded Gazebo contact samples (`0` events in every scenario).
- **Geographic GPS accuracy (offline GT verification):**
  - Reconstructed row lateral error: **`0.67 – 1.54 cm`** mean.
  - GPS row bearing error: **`0.078° – 0.462°`** (all `<= 0.5°`).
  - Exported WGS84 waypoint RMSE vs true physical aisle centerlines: **`0.66 – 2.28 cm`**.
- **Video synchronization:** `100%` 1-to-1 sim-time frame lock (`pov_frames == topdown_frames == combined_frames`, max timestamp alignment delta **`2.0 ms`** across all 6 scenarios).
- **Automated test regression:** **`573 / 573` pytest passing** (`529` in `tests/` + `44` in `ros2/geozigzag_gazebo/test/`), **`10 / 10` `studio.cjs`** across all 5 desktop/mobile viewports (`1440×900` down to `320×568`), **`5 / 5` `planning-state.cjs`**, and **`1 / 1` `phase3c-auto-recon.cjs`** end-to-end UI suite.

---

## 2. Initial Architecture Audit

Before modifying any code, Phase 3B and original GeoZigZag components were audited against the real Wildboar (`wildboar_localization`, `wildboar_navigation`) ROS 2 stack:

| Component | Phase 3B State | Original GeoZigZag / Wildboar Pipeline | Phase 3C Integration Action |
|---|---|---|---|
| **Coordinate system** | `active_sensor.py` registered RGB-D views in `first_observation_base_link_FLU` using GNSS+IMU ENU but did not persist the WGS84 base anchor in `decision.json`. | `geozigzag/geometry.py` (`ll_to_xy`, `xy_to_ll`) uses local ENU (`+x` East, `+y` North) anchored at WGS84 `(lat, lon)`; `row_direction_deg` is compass bearing CW from North `[0, 180)`; waypoint `yaw` is ENU CCW from East (`0 = East, +π/2 = North`). | Persisted lever-arm-compensated `geographic_anchor` (`origin_wgs84`, `origin_yaw_enu_rad`) in `active_sensor.py` / `active.py` and built pure geographic bridge `geozigzag/auto_recon.py` reusing `geozigzag.geometry`. |
| **Coverage planner** | `experiments/phase3b/mission.py` planned Cartesian local-frame waypoints independently for variable spacings. | `geozigzag/robot_coverage.py` planned WGS84 coverage with crop-wall clearance & headland checks, but only supported uniform `row_spacing_m`. | Extended **original `geozigzag/robot_coverage.py`** backwards-compatibly with optional `lane_anchors` (WGS84) / `lane_anchors_xy` (local ENU), eliminating planner duplication while supporting arbitrary irregular pitches (`[1.00, 1.02, 1.47] m`). |
| **GPS mission export** | Phase 3B did not export `waypoints.yaml` / `CSV` / `GeoJSON` / `WPL`. | `geozigzag/export.py:export_route_bundle()` exports `waypoints.yaml` (`latitude`, `longitude`, `yaw`, `orientation.{qx,qy,qz,qw}`), **matching `wildboar_localization/logged_waypoint_follower.py` line-for-line**. | Reused `export_route_bundle()` directly; Studio's existing CSV/YAML/ArduPilot/Plan JSON downloads and direct server export endpoints serve the exact same WGS84 mission format as manual mode. |
| **Mission execution** | Phase 3B used an experimental local guarded controller (`scripts/phase2/mission_controller.py`). | Wildboar uses stock `robot_localization` (`ekf_node` + `navsat_transform_node` `/fromLL`) + stock `Nav2` (`BasicNavigator.followWaypoints`). | Built stock ROS 2 Humble launch `phase3c_nav2.launch.py` + `phase3c_nav2.yaml` and `geozigzag/nav2_gps_executor.py` (following `logged_waypoint_follower.py`); kept Phase 3B's controller strictly optional for offline evaluation. |

---

## 3. Implemented Architecture

```mermaid
flowchart TD
    UI["GeoZigZag Studio UI\n(web/index.html · auto-recon.js · studio.js)\nManual | Auto recon | Import rosbag"]

    subgraph Server["GeoZigZag Web Server (geozigzag/web_server.py + auto_recon_api.py)"]
        API["REST API (/api/auto-recon/*)\nconnect · sessions · cancel · plan · export · execute"]
        BRIDGE["Geographic Bridge (geozigzag/auto_recon.py)\nSurvey FLU -> Local ENU -> WGS84\nOperator geometry edits & review"]
        PLANNER["Original Geographic Planner\n(geozigzag/robot_coverage.py)\nlane_anchors + crop_walls + headland turns"]
        EXPORT["Original GPS Exporter\n(geozigzag/export.py)\nwaypoints.yaml · csv · geojson · mission.waypoints"]
    end

    subgraph Recon["Phase 1: Active Reconnaissance (Bounded Headland Sweep)"]
        ACTIVE["experiments/phase3b/active.py\nactive_sensor.py (GNSS+IMU+RGB-D)\nactive_move.py (short headland steps)"]
        OUT1["progress.json (live WGS84)\ndecision.json + geographic_anchor"]
    end

    subgraph Nav2Stack["Phase 2: Standard Robot Navigation Stack (Stock ROS 2 Humble)"]
        EXEC["geozigzag/nav2_gps_executor.py\n(mirrors wildboar logged_waypoint_follower.py)"]
        RL["robot_localization\nekf_node (odom vx/vy + IMU yaw + GPS XY)\nnavsat_transform_node (/fromLL)"]
        NAV2["Stock Nav2\nThetaStarPlanner · RotationShimController\nRegulatedPurePursuit · WaypointFollower"]
    end

    ROBOT["Wildboar / Jabalí Robot\n(Gazebo /wildboar_sim or Real /wildboar2)\nGNSS · IMU · RGB-D · Odom · cmd_vel"]

    UI <-->|"HTTP JSON + Polling\nLeaflet WGS84 Map"| API
    API -->|"1. Probe & Connect"| ROBOT
    API -->|"2. Start / Cancel Recon"| ACTIVE
    ROBOT -->|"GNSS + IMU + RGB-D + TF"| ACTIVE
    ACTIVE -->|"Bounded headland cmd_vel"| ROBOT
    ACTIVE --> OUT1
    OUT1 -->|"3. Load & Project"| BRIDGE
    UI -->|"4. Review / Edit Rows & Pitches"| BRIDGE
    BRIDGE --> PLANNER
    PLANNER --> EXPORT
    EXPORT -->|"Standard WGS84 downloads\n(identical to manual mode)"| UI
    EXPORT -->|"5. waypoints.yaml"| EXEC
    API -->|"Dispatch / Cancel"| EXEC
    EXEC <-->|"/fromLL (WGS84 -> map)"| RL
    EXEC -->|"followWaypoints(PoseStamped[])"| NAV2
    ROBOT -->|"GNSS + IMU + Odom"| RL
    RL -->|"map -> odom TF & /global_odom"| NAV2
    NAV2 -->|"cmd_vel (via velocity_smoother)"| ROBOT
```

### Clear Separation of Motion Phases
1. **Active Reconnaissance (`active.py` + `active_move.py`)** performs only safety-gated, short headland sweeps (`<= 0.85 m` forward verified against RGB-D soil clearance) to observe crop rows bilaterally and establish the WGS84 `geographic_anchor`. It never enters crop aisles.
2. **GPS Mission Execution (`nav2_gps_executor.py` + stock `Nav2` + `robot_localization`)** consumes ONLY the standard exported WGS84 `waypoints.yaml`, converts coordinates through `/fromLL`, and drives the agricultural aisles using stock `Nav2` (`ThetaStarPlanner` + `RotationShimController` + `RegulatedPurePursuitController` + `WaypointFollower`).

---

## 4. GeoZigZag Studio Integration

The new **Auto recon** coverage source tab (`#autoReconTab`) sits cleanly alongside **Manual configuration** (still default) and **Import rosbag** inside Coverage mode, implementing the full 9-step operator flow:
1. **Connect robot:** Configure namespace (`/wildboar_sim` or `/wildboar2`), `ROS_DOMAIN_ID`, and simulated/real clock; live badges confirm `GNSS fix`, `IMU`, `RGB-D`, `Odom`, `cmd_vel`, and `Nav2 /fromLL`, plotting the robot's live GPS marker on the Leaflet satellite map.
2. **Start / cancel reconnaissance:** Starts bounded bilateral headland reconnaissance with real-time progress bar, observation/travel/row/bilateral counters, live projected rows on the WGS84 map, and clean `SIGTERM` cancellation.
3. **Review & edit geometry:** Displays reconstructed row bearing (`° CW N`), row length (`m`), and an editable per-aisle table showing individual variable spacings (e.g. `1.00 m`, `1.02 m`, `1.47 m`), computed clearance, and aisle enable/disable toggles — plus a one-click **Restore detected geometry** button preserving immutable automatic detections.
4. **Generate & export GPS mission:** Invokes original `geozigzag.robot_coverage.generate_robot_coverage` and `geozigzag.export.export_route_bundle`, rendering crop rows, variable aisle centerlines, emerald coverage legs, and amber headland turns on the Leaflet map, and enabling both Studio's standard `CSV / YAML / ArduPilot / Plan JSON` downloads and direct server exports (`ROS YAML`, `GPS CSV`, `GeoJSON`, `ArduPilot WPL`).
5. **Send & execute on robot:** Dispatches `waypoints.yaml` to stock Nav2 (`/fromLL` + `followWaypoints`), streaming live waypoint progress and a continuous blue GNSS execution trace onto the Leaflet map with a **Stop robot** cancel button.

---

## 5. Experimental Validation Results

All production scenarios ran strictly sequentially (one Gazebo instance at a time, `ROS_DOMAIN_ID=221`, `GAZEBO_MASTER_URI=http://127.0.0.1:11566`) with the **frozen configuration at commit `69e86e4`**, simulated GNSS, and **zero operational ground truth**.

### 5.1 Production Matrix (6/6 `MISSION_COMPLETE`, 0 Crop Collisions)

| Scenario | Stage & Heading | True Pitches (m) | Reconstructed GPS Pitches (m) | Mean Row Err (cm) | GPS Bearing Err (°) | GPS-to-GT Aisle RMSE (cm) | Exported GPS WPs (4 formats) | Nav2 Goals | Nav2 Duration (s) | Nav2 Track RMSE (cm) | Min Stem Clr (cm)* | Crop Contacts | Video Sync (frames / max Δt) | Status |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| **`E01_reg3_v6_t0`** | V6, `+17°` | `[1.05, 1.05]` | `[1.043, 1.063]` | 1.45 | +0.335 | 1.77 | 45 | 10/10 | 145.0 | 4.04 | +11.9 | **0** | 1176/1176 (`2.0 ms`) | **MISSION_COMPLETE** |
| **`E03_irreg3_v6_t0`** | V6, `+31°` | `[0.92, 1.38]` | `[0.934, 1.376]` | 1.40 | +0.462 | 2.28 | 45 | 10/10 | 141.8 | 9.04 | +1.6 | **0** | 1084/1084 (`2.0 ms`) | **MISSION_COMPLETE** |
| **`E04_real_rep_t0`** | V6, `+22°` | `[1.00, 1.02, 1.47]` | `[1.030, 1.028, 1.480]` | 1.40 | -0.183 | 1.41 | 72 | 16/16 | 217.7 | 2.60 | +14.2 | **0** | 1693/1693 (`2.0 ms`) | **MISSION_COMPLETE** |
| **`E05_juvenile_v3_t0`** | V3 + 1 m gap, `-23°` | `[0.98, 1.06, 1.00]` | `[0.994, 1.054, 1.012]` | 0.75 | -0.118 | 0.66 | 65 | 13/13 | 191.8 | 5.61 | +8.3 | **0** | 1576/1576 (`2.0 ms`) | **MISSION_COMPLETE** |
| **`E06_flowering_vt_t0`** | VT (2.65 m), `+42°` | `[1.10, 1.25]` | `[1.109, 1.260]` | 1.54 | +0.388 | 2.12 | 45 | 10/10 | 130.5 | 2.20 | +20.8 | **0** | 928/928 (`2.0 ms`) | **MISSION_COMPLETE** |
| **`E10_unseen_5row_irreg`** | **Holdout V6**, `-37°` | `[0.95, 1.32, 1.04, 1.18]` | `[0.947, 1.327, 1.045, 1.173]` | **0.67** | **+0.078** | **0.86** | 101 | **22/22** | 314.8 | 8.55 | -1.3* | **0** | 2262/2262 (`2.0 ms`) | **MISSION_COMPLETE** |

*\*`Min Stem Clr` is computed conservatively against a `0.30 m` circumscribed disk radius around `base_link`; Wildboar's actual wheel half-width is `0.26 m`, which is why `E10` recorded `-1.3 cm` relative to the `0.30 m` disk while achieving `0` physical stalk contacts across `625,277` contact checks.*

### 5.2 Diagnostic & Negative Runs Preserved for Traceability

All initial integration iterations were preserved intact under `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/`:

| Run | Outcome | Root Cause Identified | Resolution |
|---|---|---|---|
| `E01_reg3_v6_t0_try01` | `ERROR` (probe failed) | Login shell `bash -lc` sourced host `~/.bashrc`, overriding `ROS_DOMAIN_ID=221` with `103`. | Switched subprocess wrapper in `auto_recon_api.py` and `run_e2e_studio.py` to non-login `bash -c`. |
| `E01_reg3_v6_t0_try02` | `RECON_FAILED` | Host environment already contained `GAZEBO_MASTER_URI=http://localhost:11345`, so `env.setdefault` did not apply `11566`. | Explicitly assigned `GAZEBO_MASTER_URI` and `GAZEBO_IP=127.0.0.1` in `_ros_subprocess_env` when `use_sim_time=True`. |
| `E01_reg3_v6_t0_try03` | `MISSION_COMPLETE` (suboptimal `10.18 cm` RMSE, `0.8 cm` clr) | Stock `NavfnPlanner` with `use_astar: True` on a `0.10 m` grid created 8-connected `0°/45°` triangular bowing between `1.8 m` GPS goals on the `17°`-tilted field. | Switched `planner_server` to Wildboar's stock any-angle **`nav2_theta_star_planner/ThetaStarPlanner`** at `0.05 m` resolution -> E01 RMSE improved **2.5×** (`10.18 -> 4.04 cm`) and stem clearance improved **15×** (`0.8 -> 11.9 cm`). |

---

## 6. Automated Testing & Regression Verification

| Suite | Command | Result |
|---|---|---|
| Core & Phase 2/3A/3B/3C Python suite | `source /opt/ros/humble/setup.bash && PYTHONPATH=ros2/geozigzag_gazebo:.:$PYTHONPATH /usr/bin/python3 -m pytest -q tests/` | **`529 passed, 0 failed, 0 skipped`** |
| ROS 2 Gazebo package suite | `PYTHONPATH=ros2/geozigzag_gazebo:.:$PYTHONPATH /usr/bin/python3 -m pytest -q ros2/geozigzag_gazebo/test/` | **`44 passed, 0 failed`** |
| Planning state isolation | `node tests/browser/planning-state.cjs` | **`5 / 5 passed`** |
| GeoZigZag Studio full UI regression (5 viewports `1440×900`..`320×568`) | `node --test tests/browser/studio.cjs` | **`10 / 10 passed`** |
| Phase 3C Auto Recon E2E browser UI test (connect, cancel, recon, edit, restore, GPS exports, Nav2 exec) | `node --test tests/browser/phase3c-auto-recon.cjs` | **`1 / 1 passed`** |

---

## 7. Visual Evidence & Artifact Index

- **Unified HTML Gallery:** `/media/robotica/2TB/geozigzag_phase3c_runs/phase3c_gallery/index.html`
- **Per-scenario evidence directories** (each contains `studio_mission.png`, `studio_executed.png`, `eval/gps_and_trajectory.png`, `eval/evaluation.json`, `eval/video_sync.json`, `pov.mp4`, `topdown.mp4`, `combined.mp4`, and `studio_sessions/<id>/mission/{waypoints.yaml,waypoints.csv,route.geojson,mission.waypoints}`):
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E01_reg3_v6_t0`
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E03_irreg3_v6_t0`
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E04_real_rep_t0`
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E05_juvenile_v3_t0`
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E06_flowering_vt_t0`
  - `/media/robotica/2TB/geozigzag_phase3c_runs/e2e/E10_unseen_5row_irreg`
- **Automated Playwright UI verification screenshots:** `/media/robotica/2TB/geozigzag_phase3c_runs/ui_tests/`

---

## 8. Remaining Limitations & Real-Robot Transfer Procedure (Jabalí / Wildboar)

### 8.1 Current Limitations
1. **Gentle oblique-heading bow in stock `ThetaStarPlanner`:** On headings furthest from multiples of `45°` (`E03` at `31°`, `E10` at `-37°`), `ThetaStarPlanner`'s grid-cost weighting (`w_traversal_cost: 2.0`) introduces an ~`8–9 cm` mid-aisle lateral bow across `3.5 m` spans, whereas near-axis/45° headings (`E04`, `E06`) track within `2.2–2.6 cm` RMSE. Future improvement: invoke Nav2's `FollowPath` action directly on the straight WGS84 aisle polyline or tune `w_traversal_cost` / tighter interior goal spacing (`1.5–2.0 m`).
2. **GNSS dependency for WGS84 georeferencing:** Automatic reconnaissance requires an active RTK/GNSS fix to establish `geographic_anchor` and align with `/fromLL`. GNSS-denied indoor operation remains covered by the Phase 2 local-metric workflow (`odom` frame).
3. **Costmap foliage handling:** Phase 3C used Nav2's standard outdoor rolling inflation costmap without raw overhanging ZED leaf marking, because overhanging V6/VT maize leaves protrude `25–45 cm` into navigable `0.95 m` aisles. On the real robot, any reactive obstacle layer enabled inside crop rows must filter out soft upper foliage (`z > 0.35 m` or stem-only filtering) to avoid false blockage.
4. **Terrain scope:** Per Phase 3C scope, validation focused on flat terrain (`T0`); ridged/sloped terrain dynamics (`T1–T4`) remain governed by the Phase 3B envelope.

### 8.2 Transfer Procedure to the Real Jabalí (Wildboar) Robot

No physical commands were sent to Jabalí during Phase 3C. To deploy on the real robot in an outdoor test field:

1. **Pre-flight hardware & ROS 2 checks (on Jabalí):**
   - Verify hardware E-stop, battery voltage, and clear headland (`>= 3.0 m` open apron in front of the crop rows).
   - Launch Wildboar base drivers, u-blox RTK GNSS (`/ublox_gps_node/fix` — confirm RTK Fix status `>= 2`), calibrated compass IMU (`/imu/data_compass`), and ZED RGB-D camera.
   - Verify static TF tree (`base_link -> imu_link`, `base_link -> ublox_rtk_base_link`, `base_link -> zed_left_camera_optical_frame`) matches physical lever arms within `<= 2 cm`.
   - Confirm topic names match or export overrides (`GZZ_RGB_TOPIC`, `GZZ_DEPTH_TOPIC`, `GZZ_ODOM_TOPIC`, `GZZ_IMU_TOPIC`, `GZZ_GNSS_TOPIC`, `GZZ_CMD_VEL_TOPIC`).
2. **Launch GeoZigZag Studio in real-robot mode:**
   ```bash
   python3 -m geozigzag.web_server \
     --port 8000 \
     --robot-ns /wildboar2 \
     --ros-domain-id <JABALI_DOMAIN_ID> \
     --no-use-sim-time \
     --auto-recon-dir ~/geozigzag_field_sessions
   ```
3. **Run reconnaissance BEFORE activating autonomous Nav2 control (or via `twist_mux`):**
   - Open `http://<host>:8000/web/index.html?mode=coverage&source=auto_recon`.
   - Click **Connect robot** and confirm `GNSS fix: OK`, `IMU: OK`, `RGB-D: OK`, `Odom: OK`, `cmd_vel: OK`.
   - With operator holding the hardware E-stop, click **Start reconnaissance** and supervise the bounded headland sweep (`Cancel` stops motion cleanly via `SIGTERM`).
4. **Operator review & GPS mission generation (mandatory safety gate):**
   - Inspect the reconstructed crop rows overlaid on the satellite map in Studio.
   - Verify row bearing, row length, and every individual variable aisle spacing in **Step 3**; adjust or disable any narrow aisle (`< 0.85 m` or clearance `< 10 cm`) before proceeding.
   - Click **Generate GPS mission**, inspect the WGS84 route and minimum wall clearance, and download `waypoints.yaml` as an auditable record.
5. **Bring up Wildboar localization + Nav2 and execute:**
   - Start `wildboar_localization` (`dual_ekf.launch.py use_sim_time:=false`) and `wildboar_navigation` (configured with `ThetaStarPlanner`, `RotationShimController`, `RegulatedPurePursuitController`, `xy_goal_tolerance: 0.06`, `desired_linear_vel: 0.18`).
   - Click **Refresh** in Studio to confirm `Nav2 /fromLL: OK`.
   - Click **Send & execute GPS mission** (or equivalently run `ros2 run wildboar_localization logged_waypoint_follower <session>/mission/waypoints.yaml`) while monitoring live GPS progress and keeping hardware E-stop ready.
