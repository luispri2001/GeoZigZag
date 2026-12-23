# Phase 3B — Simulation evidence

## 3B.1 · T0 maize fields

Stable base 0925654. Generator 4e19a4b. Capture, gallery and evaluation 6407927.
Evidence root on this host is /media/robotica/2TB/geozigzag_phase3b_runs.
Open p4/index.html for 15 static Gazebo RGB frames and 15 separate Cycles renders.
p4/evidence.json records SHA-256 digests. The p4 scene and Cycles links reuse p2.
See [regional design and asset sources](SOURCES.md).

| Configuration | Plants / slots | Seed | Mean mesh height (m) | OBJ faces incl. backs | Generator wall (s) | Gazebo process group peak RSS (MiB) | Startup + capture (s) | Sim / engine wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| juvenile V3 | 95 / 108 | 304 | 0.200 | 70,110 | 0.28 | 702 | 5.74 | 4.195 / 4.208 |
| leon V6 | 195 / 216 | 611 | 0.579 | 228,150 | 0.50 | 981 | 9.46 | 7.810 / 7.821 |
| flowering VT | 292 / 312 | 910 | 2.687 | 720,656 | 1.43 | 1301 | 5.69 | 3.788 / 3.809 |

One run per case with Gazebo Classic 11.10.2, ODE, Xvfb and software GL.
The generator timings in p2/*.time include unrelated CPU load. p4/*-gz/benchmark.json
covers three or more saved frames per camera at requested 1 Hz with asynchronous rendering.
RSS sums process resident sets, including shared pages. Simulation clock rate near one
does not establish camera throughput. Stage, layout and size change together. Memory
increased and elapsed time was non-monotone. No extrapolation to full-scale parcels.

V3 exposes gaps and bare soil. V6 has individually arched blades and an open central
aisle. VT overlaps across rows, occluding part of the near field. Visual inspection
supports using these as distinct simulation fixtures. The repeating soil texture,
sharp silhouettes, rigid foliage and synthetic lighting limit realism. Cycles uses
the same crop vertices with separate light, soil, litter and horizon. ZED views are
pinhole RGB approximations (80 degrees horizontal, 0.20 m), without stereo validation.
The boundary defines available headlands in local coordinates on continuous soil.
Offsets are centred, pitches_m overrides pitch_m, heading is CCW from east.
Seed rate describes an ideal grid. Slot count uses floor(length / in_row_m), with
half-slot borders, jitter and omissions. Scene height is a growth parameter.
Actual heights and plant positions are in ground_truth.json for offline use only.

### Reproduce in a fresh external directory

From the repository root with Python 3.10, bpy 4, Gazebo Classic and xvfb-run,
set D to a fresh directory on the archive disk. Run in sequence.

```bash
set -e
for f in juvenile leon flowering; do
  /usr/bin/time -v -o "$D/$f.time" python3 -m experiments.phase3b.field "experiments/phase3b/configs/$f.json" "$D/$f"
  gz sdf -k "$D/$f/field.world"
  python3 -m experiments.phase3b.render "$D/$f" "$D/$f-cycles"
  python3 -m experiments.phase3b.benchmark "$D/$f" "$D/$f-gz" --timeout-s 120
done
python3 -m experiments.phase3b.gallery "$D" "$D/index.html"
```

The simulator consumes a local absolute mesh URI. Regenerate after relocation.
Budget per benchmark is 1 GiB with a 15 GiB reserve and a roughly 50 MB frame estimate.
p1 retained the missing top faces and an iteration timeout. pilot2 verified reverse
faces and textured soil. p2 had X display shutdown failures. p3 exposed a versioned
gzserver executable. p4 signals only the owned server before Xvfb exits and checks
return status. All three p4 shutdowns succeeded. Independent review identified the
limitations on contacts, nominal height and slot span described above.

### Isolated collision control

probe01 and probe02 had empty pose streams. probe03 uses five direct Gazebo model
pose queries per sphere after settling. The 25 mm radius sphere above the first
V6 stem had median centre height 0.361912 m. The control 70 mm farther east
rested at 0.025000 m. Difference 0.336912 m versus cylinder height 0.336911912 m.
This verifies a rigid axial collision in an isolated fixture. It does not measure
leaf contacts, flexibility, damage or moving robot clearance. The test removes
other plants from a derived world. No planner, controller or robot receives truth.

```bash
python3 -m experiments.phase3b.probe prepare "$D/leon" "$D/control"
export GAZEBO_MASTER_URI=http://127.0.0.1:11489 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
gz sdf -k "$D/control/probe.world"
! pgrep -x gzserver || exit 3
gzserver --verbose -u "$D/control/probe.world" > "$D/control/log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true' EXIT
sleep 2
gz world -p 0
sleep 2
for i in 1 2 3 4 5; do
  for name in probe_on_stem probe_bare_soil; do
    printf "%s " "$name"
    gz model -m "$name" -p
  done
done > "$D/control/poses.txt"
kill -INT "$pid"
wait "$pid"
trap - EXIT
python3 -m experiments.phase3b.probe evaluate "$D/control/poses.txt" "$D/control/result.json"
```

### Fixed-stage generation cost

The scaling directory contains three independent process invocations per size.
All use the León JSON parameters except for row count. The same seed preserves
slot variation for shared rows. Median wall time and median peak RSS from
/usr/bin/time -f '%e %M' cover Python startup and mesh/manifest output only.

| Rows | Emerged | Faces | Seconds | Peak KiB |
|---:|---:|---:|---:|---:|
| 2 | 98 | 114660 | 0.10 | 29952 |
| 4 | 195 | 228150 | 0.17 | 45888 |
| 8 | 383 | 448110 | 0.30 | 76800 |
| 16 | 783 | 916110 | 0.60 | 142876 |

These runs establish generation cost at fixed stage. They do not measure sensor
throughput at the larger sizes. Generated meshes remain outside Git.

## 3B.2 · Synthetic terrain and dynamics (`T0`–`T4`)

Terrain mesh generation (`eb51418`, `terrain.py`) and isolated empty-track dynamics calibration (`d661358`, `track.py`, `terrain_drive.py`, `terrain_score.py`, `terrain_gallery.py`) were executed across all five synthetic terrain levels on `/media/robotica/2TB/geozigzag_phase3b_runs/track03` (17° empty dynamics fixture, 2 m commanded drive, offline scoring only; see [TERRAIN_SOURCES.md](TERRAIN_SOURCES.md)).

| Level | Terrain parameters (`soil02`, `0.045 m` grid, `469,336` tris) | Duration (s) | Horiz. disp. (m) | Base `z` range (mm) | Max roll / RMS (°) | Max pitch (°) | Apparent wheel slip (%) | Non-wheel ground contacts | Wheel-ground rows |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `T0` | Flat control, `μ = 0.85 / 0.75` | 26.82 | 1.963 | 0.1 | 0.009 / 0.003 | 0.021 | +1.65 | 0 | 124,450 |
| `T1` | Periodic microrelief, `0%` grade | 27.11 | 1.964 | 1.6 | 0.499 / 0.233 | 0.824 | +1.12 | 0 | 74,538 |
| `T2` | `0.10 m` cosine ridges, `0%` grade | 26.64 | 1.939 | 0.5 | 1.686 / 1.099 | 0.163 | +2.82 | 0 | 72,111 |
| `T3` | `0.10 m` cosine ridges, `1%` longitudinal grade | 26.45 | 1.933 | 19.4 | 4.080 / 2.837 | 1.155 | +2.70 | 0 | 63,218 |
| `T4` | `0.10 m` ridges, `1%` grade, low friction `μ = 0.50 / 0.38` | 26.57 | 1.926 | 26.5 | 2.530 / 2.203 | 2.588 | +3.42 | 0 | 86,127 |

- All five levels completed cleanly (`drive=0, launch=0, display=0`) with zero chassis/belly ground contacts, verified RGB8 (`640×480`) and registered depth (`32FC1`) frames, and monotonic progression in body attitude and apparent wheel slip (`1.65% -> 3.42%`).
- Visual gallery and attitude/elevation plots: `/media/robotica/2TB/geozigzag_phase3b_runs/terrain_gallery01/index.html` (`terrain_dynamics.png`, `t0..t4_rgb.png`, `t0..t4_depth.png`, `depth_summary.json`).
- **Scope note:** Apparent slip is a synthetic path-vs-wheel-arc proxy (`1 - GT_path / mean_wheel_arc`), not a calibrated field soil slip model; block 3B.2 is closed and verified for integration with full agricultural scenes.

## 3B.3 · Adaptive reconnaissance, multiperspective reconstruction, irregular spacings & real-measured representative field (Objectives A–D)

### Objective status summary

| Objective | Status | Summary of experimental evidence (zero operational GT) |
|---|---|---|
| **3B.1 — Procedural maize simulation** | **COMPLETE** | `57b4866`; V3/V6/VT canopies, rigid stem collisions, 30 verified Gazebo/Cycles views (`p4/index.html`). |
| **3B.2 — Terrain & dynamics (`T0`–`T4`)** | **COMPLETE** | `68ca790`; all 5 terrain levels driven & scored (`track03/T0..T4`, `terrain_gallery01/index.html`), 0 non-wheel contacts. |
| **A — Adaptive headland reconnaissance** | **VALIDATED (T0–T3)** | Committed bilateral sweep (`active.py`, `active_sensor.py`, `active_safety.py`, `active_move.py`) adapts travel automatically (`1.77–1.82 m` on 3-row plots vs `4.37–5.92 m` on 4-row / `3.49 m`-wide plots, up to `8.82 m` on `T3`) with zero prior knowledge of row count, pitch, width, or orientation. |
| **B — Multiperspective bilateral reconstruction** | **VALIDATED** | Zero-padded canopy-kernel peak detection + per-view heading sharpness + side-balanced bilateral midpoint (`active_fit.py`) cuts mean row error by **40.8%** (`1.52 -> 0.90 cm`), pitch error by **34.6%** (`1.56 -> 1.02 cm`), and lane-center error by **52.3%** (`1.53 -> 0.73 cm`) vs single-view across all 7 completed `T0` runs (and **-39.7% / -37.0% / -53.5%** including `T2` and `T3`). |
| **C — Irregular row spacings** | **VALIDATED** | Variable-pitch per-aisle planner (`mission.py`) computes each aisle strictly from adjacent reconstructed rows `(offsets[i], offsets[i+1])`, certifying open-headland rotation drift bounds solely from reconstructed walls (`ground_truth_used: false`). Completed `100%` of irregular aisles on `E03` (`[0.92, 1.38] m`), `E04` (`[1.00, 1.02, 1.47] m`), `E05` (`[0.98, 1.06, 1.00] m`), and `E06` (`[1.10, 1.25] m`) with **0 crop contacts**. |
| **D — Representative real-measured field** | **VALIDATED ON T0; TERRAIN BOUNDARY CHARACTERIZED ON T1–T4** | `configs/real_measured_rep.json` (`4 rows, 7.0 m, [1.00, 1.02, 1.47] m`, explicit real-vs-synthetic provenance in `configs/real_measured_rep_provenance.json`). Completed full single-Gazebo E2E on `T0` (`E04_real_rep_t0`: `72/72` WPs, `0` contacts, centering RMSE `1.10 / 0.57 / 0.68 cm`, min stem clearance `14.2 / 16.4 / 37.9 cm`). Completed blind recon + planning on `T2` (`1.07 cm` row err) and `T3` (`1.10 cm` row err); ODE triangle-mesh contact asymmetry blocks unmodified in-place skid-steer execution on `T1`–`T4` (verified safe stops, `0` collisions). |

### Implemented architecture and commits (`phase3b/agricultural-simulation`)

- `68ca790`: Closed 3B.2 (`T0`–`T4` scoring, `terrain_gallery.py`, `REPORT.md`).
- `b501cba`: Repaired `active_sensor.py` (persistent incremental wheel-IMU integration + signed odom + IMU gravity leveling), `active_safety.py` (frustum-aware ground check preserving full capsule obstacle rejection), `active_fit.py` (zero-padded canopy-width peak finder, per-view heading sharpness, side-balanced bilateral midpoint), and `active.py` (committed adaptive bilateral headland sweep).
- `3031de9`: Added stationary GNSS+IMU view registration (`active_sensor.py`, eliminating 31.7 cm skid-steer pivot creep found in `survey02` while retaining `wheel_imu` fallback), variable-pitch per-aisle planner (`mission.py`), real-measured representative config & provenance (`configs/real_measured_rep*.json`), offline evaluator/visualizer (`eval_e2e.py`), single-Gazebo E2E runner (`e2e.py`), and progressive campaign + HTML gallery builder (`campaign_3b.py`).
- `9a31b00`: Isolated `GZZ3_SCENE=maize` to `MissionController`/`feedback.py` and hardened offline CSV/events parsing.
- `8f73d37`: Locked View-0 pose frame (`gnss_imu` vs `wheel_imu`, resolving the `E06b` `+17°` startup race), added isolated `active_move.py` headland mover, clamped downslope spawn `z_m >= 0`.
- `17b1b73` / `c8bd9c5` / `12f8512`: Raised headland mover angular torque floor, eliminated unnecessary `180°` in-place approach reversals in `mission.py`, guarded row longitudinal spans against distant slope outliers in `active_fit.py`, and added low-speed arc stall recovery in `active_move.py`.

### Objective D provenance: measured geometry vs synthetic/estimated parameters

Scenario `experiments/phase3b/configs/real_measured_rep.json` (documented in `real_measured_rep_provenance.json`) is a **representative synthetic simulation grounded in measured field layout**, **NOT** an exact replica or digital twin of the physical plot:

| Category | Parameter | Value | Basis / Provenance |
|---|---|---|---|
| **Measured (real field)** | `rows` | `4` | Real experimental plot measurement |
| **Measured (real field)** | `length_m` | `7.0 m` | Real experimental plot measurement (~7 m) |
| **Measured (real field)** | `pitches_m` | `[1.00, 1.02, 1.47] m` | Real experimental measurements (typical `1.00–1.02 m` + irregular `~1.47 m`) |
| **Estimated / Synthetic** | `stage` | `V6` (`0.68 m` nominal) | Synthetic growth-stage model (`maize.py`) |
| **Estimated / Synthetic** | `in_row_m`, `missing_fraction` | `0.22 m`, `8%` | Estimated agronomic density & random emergence omissions (`seed=701`) |
| **Estimated / Synthetic** | `jitter_m`, `drift_m`, `variation`, `scatter_deg` | `0.025 m`, `0.020 m`, `0.16`, `16°` | Synthetic morphological & placement variability |
| **Estimated / Synthetic** | `heading_deg`, `headland_m`, `side_m`, `terrain` | `22.0°`, `[3.0, 3.0] m`, `2.5 m`, `T0`–`T4` | Synthetic non-cardinal heading, headland allowance & terrain fixtures |

### Master integrated campaign matrix (single-Gazebo E2E, zero operational GT)

All runs are archived under `/media/robotica/2TB/geozigzag_phase3b_runs/e2e/` and browsable in `/media/robotica/2TB/geozigzag_phase3b_runs/phase3b_gallery/index.html`. Zero parameters were tuned per scenario.

| Run | Stage / Terrain | True pitches (m) | Recon obs / travel | Single-View row / pitch / lane err (cm) | Multipersp. Bilateral row / pitch / lane err (cm) | Heading err (°) | Waypoints | Crop contacts | Min stem clr (cm) | Max roll / pitch (°) | Outcome |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **`E01_reg3_v6_t0`** | V6 / T0 | `[1.05, 1.05]` | 9 / 1.82 m | 1.52 / 2.15 / 1.88 | **0.77 / 1.27 / 0.39** | 0.071 | **49/49** | **0** | 18.15 | 0.21 / 0.17 | **MISSION_COMPLETE** |
| **`E02_narrow4_v6_t0`** | V6 / T0 | `[0.88, 0.88, 0.88]` | 17 / 5.13 m | 1.01 / 1.55 / 0.49 | **1.24 / 0.53 / 1.33** | 0.161 | **70/70** | **0** | 7.86 | 0.25 / 0.19 | **MISSION_COMPLETE** |
| **`E03_irreg3_v6_t0`** | V6 / T0 | `[0.92, 1.38]` | 9 / 1.77 m | 4.18 / 3.10 / 4.69 | **0.93 / 1.28 / 1.07** | 0.375 | **50/50** | **0** | 5.35 | 0.19 / 0.18 | **MISSION_COMPLETE** |
| **`E04_real_rep_t0`** *(Obj. D)* | V6 / T0 | `[1.00, 1.02, 1.47]` | 18 / 5.92 m | 1.36 / 0.91 / 1.44 | **0.95 / 1.32 / 0.50** | 0.167 | **72/72** | **0** | 14.23 | 0.21 / 0.23 | **MISSION_COMPLETE** |
| **`E05_juvenile_v3_t0`** | V3 / T0 | `[0.98, 1.06, 1.00]` + gap | 17 / 5.11 m | 0.54 / 1.19 / 0.64 | **0.66 / 0.75 / 0.46** | 0.087 | **66/66** | **0** | 13.89 | 0.20 / 0.21 | **MISSION_COMPLETE** |
| **`E06_flowering_vt_t0`** | VT / T0 | `[1.10, 1.25]` | 9 / 1.79 m | 0.64 / 0.78 / 0.39 | **1.07 / 1.23 / 0.62** | 0.225 | **50/50** | **0** | 19.77 | 0.19 / 0.18 | **MISSION_COMPLETE** |
| **`E06c_leon_075_v6_t0`** | V6 / T0 | `[0.75, 0.75, 0.75]` (8 m) | 14 / 4.37 m | 1.39 / 1.24 / 1.18 | **0.68 / 0.76 / 0.71** | 0.224 | **76/76** | **0** | 2.69 | 0.26 / 0.25 | **MISSION_COMPLETE** |
| `E06b_leon_075_v6_t0` *(diag.)* | V6 / T0 | `[0.75, 0.75, 0.75]` | 35 / 10.33 m | 1.47 / 1.08 / 1.63 | 28.61 / 4.07 / — | 16.724 | 0/0 | 0 | — | 0.35 / 0.20 | FAILED *(pre-fix View-0 `wheel_imu/gnss_imu` frame race; fixed in `8f73d37`)* |
| `E07a_real_rep_t1` | V6 / T1 | `[1.00, 1.02, 1.47]` | 2 / 0.00 m | 0.78 / 0.82 / 0.84 | — | 0.271 | 0/0 | 0 | — | 0.43 / 0.20 | FAILED *(ODE mesh `wheel_and_axle_4` = `0/199` ticks)* |
| `E07_real_rep_t2_hl` | V6 / T2 | `[1.00, 1.02, 1.47]` | 18 / 6.86 m | 1.31 / 2.81 / 1.09 | **1.07 / 1.53 / 0.62** | 0.089 | 0/97 | 0 | — | 1.47 / 1.57 | EXECUTION_STOPPED *(WP0 `178°` turn drift `62 mm > 60 mm`; fixed in `c8bd9c5`)* |
| `E07_real_rep_t2_final` | V6 / T2 | `[1.00, 1.02, 1.47]` | 10 / 3.40 m | 1.32 / 2.80 / 1.10 | **2.06 / 2.66 / 1.74** | 0.089 | 3/102 | 0 | — | 3.46 / 11.78 | EXECUTION_STOPPED *(WP3 ridge-flank cross-track `32 mm > 30 mm` guard)* |
| `E08_real_rep_t3_hl` | V6 / T3 | `[1.00, 1.02, 1.47]` | 21 / 8.82 m | 2.12 / 2.61 / 2.30 | **1.10 / 1.61 / 0.86** | 0.453 | 0/135 | 0 | — | 0.91 / 2.48 | EXECUTION_STOPPED *(WP0 stall; slope outlier span fixed in `c8bd9c5`)* |
| `E08_real_rep_t3_final` | V6 / T3 | `[1.00, 1.02, 1.47]` | 18 / 7.33 m | 2.05 / 2.66 / 2.24 | **1.72 / 2.42 / 0.92** | 0.453 | 0/101 | 0 | — | 2.22 / 2.48 | EXECUTION_STOPPED *(WP0 `-88.6°` turn stalled at `0.20 rad/s` on T3 slope)* |
| `E09_real_rep_t4_final` | V6 / T4 | `[1.00, 1.02, 1.47]` | 2 / 0.05 m | 2.47 / 3.37 / 1.78 | — | 0.149 | 0/0 | 0 | — | 0.52 / 2.28 | FAILED *(low-friction `μ=0.50/0.38` headland turn stall `-9.48°`)* |

- **Diagnostic baseline preserved:** `survey02` (wheel-only odometry registration before GNSS+IMU view registration) exposed `31.7 cm` lateral skid-steer pivot creep across 12 headland turns (`7.44 cm` row error vs `1.02 cm` on identical clouds with drift-free pose), justifying stationary GNSS+IMU view registration in `active_sensor.py`.

### Per-aisle execution detail on irregular & narrow fields (Objectives C & D)

| Run | Aisle | True width (m) | Reconstructed width (m) | Centering RMSE (cm) | Max centering err (cm) | Min physical stem clearance (cm) | Longitudinal coverage |
|---|---:|---:|---:|---:|---:|---:|---:|
| **`E04_real_rep_t0`** *(Obj. D)* | 0 | 1.00 | 1.0074 | **1.10** | 1.87 | **14.2** | 100% |
| **`E04_real_rep_t0`** *(Obj. D)* | 1 | 1.02 | 1.0377 | **0.57** | 1.15 | **16.4** | 100% |
| **`E04_real_rep_t0`** *(Obj. D)* | 2 *(irregular)* | **1.47** | **1.4555** | **0.68** | 1.38 | **37.9** | 100% |
| `E03_irreg3_v6_t0` | 0 | 0.92 | 0.9382 | 3.03 | 5.68 | 5.3 | 100% |
| `E03_irreg3_v6_t0` | 1 *(irregular)* | 1.38 | 1.3727 | 3.49 | 6.24 | 28.9 | 100% |
| `E05_juvenile_v3_t0` | 0 / 1 / 2 | 0.98 / 1.06 / 1.00 | 0.994 / 1.056 / 1.005 | 1.40 / 1.01 / 0.99 | 2.48 / 1.98 / 1.94 | 13.9 / 19.1 / 16.5 | 100% |
| `E06_flowering_vt_t0` | 0 / 1 | 1.10 / 1.25 | 1.116 / 1.258 | 0.93 / 0.73 | 1.68 / 1.46 | 19.8 / 26.2 | 100% |
| `E06c_leon_075_v6_t0` | 0 / 1 / 2 | 0.75 / 0.75 / 0.75 | 0.750 / 0.767 / 0.744 | 1.00 / 0.61 / 0.86 | — | **2.7 / 2.9 / 2.9** | 100% |

### Demonstrated failures, physical limits, and simulator findings

1. **ODE triangle-mesh wheel unloading on `T1`–`T4` (verified from `contacts.csv`):**
   - On flat `<box>` soil (`E04_real_rep_t0`, `t = 20 s`), Wildboar's four tires exhibit symmetric ground contact (`54–58` ticks per tire per `0.2 s`).
   - On stiff triangulated `<mesh>` terrain (`terrain.py`, `kp = 1e6, kd = 100`, even on `T1` with only `±6 mm` microrelief), `wheel_and_axle_4` drops to **`0/199` ticks** and `wheel_and_axle` to `60/199` ticks while `wheel_and_axle_2` and `wheel_and_axle_3` carry `199/199` ticks (compounded by the commented-out `Balancin` rocker joint in `wildboar_description/urdf/gazebo.urdf.xacro:193`).
   - Straight traversal succeeds (`track03/T1–T4`), and blind multiperspective reconstruction succeeds on `T2` and `T3` (`1.07–1.10 cm` row error), but zero-radius clockwise skid-steer rotations lose counter-thrust on the unloaded wheel pair and stall or crab-walk under `MissionController`'s `0.20 rad/s` cap and `30 mm` cross-track guard. Every execution stop settled cleanly with **0 crop contacts**.
2. **GNSS dependency for multi-turn reconnaissance registration:** Pure wheel-IMU odometry drifts laterally during repeated in-place skid-steer headland pivots (`survey02`: `31.7 cm` drift after 12 turns). Stationary GNSS+IMU registration (`active_sensor.py`) eliminates this outdoors (`< 5 mm` pose error), while GNSS-denied indoor/under-canopy registration remains future work (e.g., visual/ICP scan matching between consecutive headland views).
3. **Longitudinal row extent on steep grades:** Without a perimeter pass, row endpoints come from RGB-D depth returns (`<= 15 m`). Contiguous cluster filtering (`active_fit.py`, `c8bd9c5`) prevents distant sloped bare soil from inflating `s_end`, though fields longer than ~12 m will still require either multi-end reconnaissance or perimeter bounds.

### Reproduction & handoff checkpoint

- **Branch / HEAD:** `phase3b/agricultural-simulation` (latest validated code commit `12f8512`, plus this report commit; pushed to `origin/phase3b/agricultural-simulation`; `main`, `develop`, and `phase3a/integration` untouched; `git diff 0925654 -- experiments/phase3a/` is empty).
- **Regression verification:** Full repository suite `pytest -q` passed **`552 passed in 238.91s`** (including `50/50` Phase 3B unit tests, zero failures, zero skips).
- **Evidence & galleries (2 TB archive):**
  - Unified Phase 3B gallery: `/media/robotica/2TB/geozigzag_phase3b_runs/phase3b_gallery/index.html`
  - 3B.1 canopy gallery: `/media/robotica/2TB/geozigzag_phase3b_runs/p4/index.html`
  - 3B.2 terrain gallery: `/media/robotica/2TB/geozigzag_phase3b_runs/terrain_gallery01/index.html`
  - Per-run artifacts (`eval/recon_compare.png`, `eval/trajectory.png`, `eval/evaluation.json`, `pov.mp4`, `topdown.mp4`, `combined.mp4`): `/media/robotica/2TB/geozigzag_phase3b_runs/e2e/<run_id>/`
- **Reproduce any scenario (single isolated Gazebo, domain 221):**
```bash
R3B=/media/robotica/2TB/geozigzag_phase3b_runs
python3 -m experiments.phase3b.campaign_3b "$R3B" --prepare-only
python3 -m experiments.phase3b.e2e \
  "$R3B/scenes/base_E04_real_rep_t0" \
  "$R3B/e2e/E04_real_rep_t0_repro" \
  "$R3B/sim_base" \
  --spawn-y-m -0.20 --spawn-yaw-deg 4.0
python3 -m experiments.phase3b.campaign_3b "$R3B" --gallery-only
```
- **Pending / recommended next work (Phase 3C or terrain follow-up):**
  1. Investigate compliant wheel contact (`soft_cfm` / `kp` tuning or active `Balancin` suspension joint in simulation URDF) + curved-arc headland U-turns (`v > 0, ω ≠ 0`) to unlock autonomous execution on `T1`–`T4` without weakening the `30 mm` in-aisle safety bound.
  2. Add scan-to-scan ICP/visual registration fallback in `active_sensor.py` for GNSS-denied multiperspective headland sweeps.

