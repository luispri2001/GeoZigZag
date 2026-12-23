# Phase 3D independent technical audit

**Decision — retain the geographic workflow for simulation. Withhold physical motion approval.** The six archived runs support successful ordered waypoint actions and complete aisle traversals. They do not establish safe lateral clearance or identify the cause of the tracking error.

Audit base `phase3c/studio-integration` at `ee2bcacbeb9e6ddc51a46367ee387371947a4572`. The [original report](../phase3c/REPORT.md) names `69e86e4` as its frozen configuration. This is report provenance, not an independently signed record of the running processes. Review branch `phase3d/technical-audit`. No new simulation, hardware connection, survey, perception tuning or merge. Source changes are offline-tested. A fresh Gazebo regression remains for coordinated experimental validation.

## What ran and what it proves

Read-only inputs under `/media/robotica/2TB/geozigzag_phase3c_runs` include the six named final directories in `e2e`, their Studio sessions, world descriptions, pose and contact CSVs, navigator logs, video streams, POV timestamps and matching `scenes/base_*` truth. E01 try01, try02 and try03 have separate ERROR, RECON_FAILED and MISSION_COMPLETE records. The six cases are a selected final configuration, not nine independent successes or an estimate of field reliability. E04 is also simulated. The archive alone cannot establish holdout independence, uninterrupted simulator provenance or a clean source checkout.

| Case | YAML | Merged rotations | Omitted straight samples | Nav2 succeeded | Aisles | Row error cm | Bearing absolute ° | GPS RMSE cm | Tracking RMSE cm | Video packets per stream |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| E01 |45|2|33|10|2|1.45|0.335|1.77|4.04|1176|
| E03 |45|2|33|10|2|1.40|0.462|2.28|9.04|1084|
| E04 |72|4|52|16|3|1.40|0.183|1.41|2.60|1693|
| E05 |65|4|48|13|3|0.75|0.118|0.66|5.61|1576|
| E06 |45|2|33|10|2|1.54|0.388|2.12|2.20|928|
| E10 |101|6|73|22|4|0.67|0.078|0.86|8.55|2262|
| Total |373|20|272|81|16||||||

Row error averages absolute lateral offsets of matched ordered rows. GPS RMSE uses exported row samples inside field ends. Tracking averages per-aisle RMS lateral errors to surveyed aisle axes with equal aisle weight. This includes localization and reference error. Each aisle had a single contiguous visit spanning over 99.9% of its length. This stronger check avoids joining disjoint visits. Video packet counts agree across POV, top-down and composite, with a maximum nearest-pose time difference of 2 ms. This checks timing and cardinality, not the content of each rendered frame.

## Geographic and action trace

1. The sensor uses stationary fixes, antenna translation rotated by IMU orientation and inverse mount rotation, then a component-wise median of up to five corrected positions. The FLU origin is the first base pose. For forward x and left y, E = x cos ψ − y sin ψ and N = x sin ψ + y cos ψ. Add the FLU line angle to ψ, normalize and convert to compass bearing (90° − yaw) modulo 180° for rows only. Motion yaw stays directed, CCW from east. WGS84 arrays use latitude then longitude except GeoJSON. The ellipsoid curvature approximation in geometry.py is local. Independent WGS84 inverse geodesics on archived observation positions differ from rotated FLU by at most 0.55 µm. That measures consistency, not GNSS sensor accuracy. A separate comparison of all 94 archived WGS84 observations with the nearest simulated base pose (within 2 ms) found maximum horizontal differences of 26.18, 0.88, 30.62, 11.06, 5.50 and 8.15 mm in table order, with at most 0.0031° wrapped yaw error. Raw antenna/IMU messages and physical extrinsics were not independently calibrated.
2. [auto_recon.py](../../geozigzag/auto_recon.py) derives geometry from decision.json, uses median starts and 75th-percentile ends, and passes enabled aisle anchors and crop walls to the original [planner](../../geozigzag/robot_coverage.py). The optional anchor path was added in 253d76a. The legacy grid remains the default. The original [exporter](../../geozigzag/export.py) writes the bundle. The old Cartesian Phase 3B planner is outside this route. The live preview did duplicate row rotation. It now shares the bridge while preserving individual spans. No truth input is required to replay the six plans from decisions and options. The audit uses truth only for scoring. This is a source and artifact check, not an isolation proof for prior processes.
3. Replanned positions, Studio JSON, CSV and GeoJSON match YAML to within 0.07 µm. WPL contains **353 position commands plus six home records**, one home per file, since it omits stationary rotations. It cannot represent the same yaw sequence. CSV yaw and YAML quaternions agree. Studio used 3.5 m thinning, while the direct executor CLI defaults to 1.8 m and yields 113 goals here. The threshold is a sampling rule, not a maximum gap.
4. **373 − 20 − 272 = 81**. Identical rotations keep the last yaw. For every retained pair, the skipped positions project monotonically onto that finite segment. The maximum distance to its chord was 0.38 µm. Recomputed yaw differs from the last corresponding input yaw by at most 0.000027°. Each [evidence record](evidence.jsonl) gives zero-based YAML indices per goal. Gaps between groups identify omitted samples. These are replayed associations, since 3C did not persist indices. The original and corrected reducers give the same six archived sequences. Synthetic shallow bends and distinct 1 cm vertices exposed a real defect outside these cases. The fix preserves those vertices. No guarantee is made for arbitrary action semantics or identical control dynamics at different densities.
5. The 81 WGS84 goals and rounded yaw agree with execution_result.json. Relative map vectors from /fromLL differ from geodesic ENU vectors by at most 1.52 mm after subtracting the first goal. Logs show UTM zone 30T. The 81 ordered navigator targets agree within 6.58 mm with stored map coordinates at two-decimal log precision. Each zero-based index succeeded and each navigation reported success. Logs do not independently expose the full action quaternion, absolute map origin or achieved yaw. The executor copies ENU yaw, so a rotated map requires explicit validation before use. First-goal approach and Nav2 replanning are outside the exported polyline.

## Clearance and causal attribution

Signed gaps in **millimetres**. The first three computed columns use a 300 mm disk and finite SDF cylinder radii. The rectangle column uses the oriented, unpadded Nav2 footprint at recorded poses. Old values used stem axes and subsampling.

| Case | Planned polyline | Reduced polyline | Executed sweep | Rectangle | Old report metric |
|---|---:|---:|---:|---:|---:|
| E01 |152.5|152.5|110.2|124.5|119.0|
| E03 |68.6|68.6|6.7|7.3|16.0|
| E04 |131.5|131.5|132.7|131.9|141.6|
| E05 |153.9|153.9|78.1|88.3|83.3|
| E06 |175.1|175.1|190.9|208.1|207.7|
| E10 |123.0|123.0|−22.6|−12.3|−13.2|

We matched each stem model by ID, ENU coordinates and radius. The execution window follows the runner's last observation time plus one second, an estimate of dispatch. Five incomplete final pose rows were excluded. Complete samples have a maximum gap of 5 ms. The disk sweep interpolates linearly between consecutive centers. The rectangle ignores roll, pitch, padding and actual collision meshes. A 300 mm disk does **not** circumscribe a 600 × 560 mm rectangle (corner radius 410.4 mm). Neither envelope certifies the hardware.

- **E03**, 104.208 s, plant_r001_p0024. The global plan already passes one stem with 68.6 mm clearance. At the actual limiting stem the plan has 148.2 mm, while the base departs 141.6 mm from the nearest row leg. Both a tight plan elsewhere and execution deviation matter.
- **E10**, 169.204 s, plant_r002_p0001, near the row end. The same stem has 149.2 mm planned clearance and the base departs 171.8 mm from the row leg. The negative gap is geometric interference with the modelled envelope. It is not a recorded impact.
- **2,401,094** contact records including six incomplete rows, 600 fewer records than the headline. Zero exact stem IDs in 2,401,088 complete rows. This cannot exclude missed contacts or demonstrate a safe margin.
- The GPS plan and thinning do not explain the excursions geometrically. The archive lacks synchronized global plans, local paths, command velocities, localization estimates and action feedback sufficient to distinguish ThetaStar, controller response, slip or localization. Attributing the bow to grid cost alone is unsupported. Compare 1.8 and 3.5 m from the same YAML under matched conditions, logging these streams and ground truth separately. Keep the planner and grid fixed. No such experiment ran here.

## Operational findings and fixes

**Blocking for hardware.** Both simulation costmaps use only inflation. There is no obstacle observation source. The direct reconnaissance mover has a pre-step RGB-D check and bounded motion, without continuous obstacle protection during pivots or translation. It assumes 0.20755 m base height and a safe initial footprint. No independent autonomous watchdog, arming chain, physical stop distance or RTK integrity is established. Studio bypasses the Phase 2 controller handshake. Its stop button is software cancellation. See the [Jabalí runbook](JABALI.md).

**Corrected.** The executor now checks active lifecycle servers with deadlines, cancellation during conversion, GNSS source time and wall reception, action rejection and missed indices. Errors during an accepted mission request cancellation and check the terminal result. A killed process without confirmation reports failure. Eight offline Humble fault cases include a bad fix followed immediately by recovery. Motion guards allow up to 500 ms source age, 100 ms future skew and 1 s reception age. These engineering limits need commissioning. Real reconnaissance requires GNSS and TF, guards IMU and odometry during motion and disables the simulated forward unstick pulse. Invalid GNSS clears prior fixes. Hardware HTTP service is loopback-only with startup target binding. Replanning during motion and abstained sessions are blocked. Input edits invalidate dispatch. Reviewed YAML is hashed, snapshotted for execution and previous execution folders retained. Regenerate legacy plans lacking a digest. The evaluator now subtracts stem radii and sweeps all segments, with a versioned metric. Archived results remain unchanged.

**Residual risks.** Humble BasicNavigator can block inside action acceptance or cancellation. The manager may kill a child after six seconds and the mover runs in a separate process group. A lost client cannot guarantee a stopped robot. Fix status alone cannot ensure RTK quality or detect every jump. Active session state is process-local. HTTP has no operator authentication. Environment topic overrides and global ROS endpoints require independent verification. A stored mission digest does not guarantee current field conditions. Prohibit unattended operation, stale-session reuse and multiple control clients.

## Reproduction

From the repository root with Humble, the survey/dev requirements and ffprobe installed, use a fresh output directory. Commands read the archive and do not launch simulation.

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2/geozigzag_gazebo:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1
archive=/media/robotica/2TB/geozigzag_phase3c_runs
out=$(mktemp -d)
python3 experiments/phase3d/audit.py "$archive" > "$out/evidence.jsonl"
python3 experiments/phase3d/crosscheck.py "$archive" > "$out/streams.jsonl"
diff -u experiments/phase3d/evidence.jsonl "$out/evidence.jsonl"
diff -u experiments/phase3d/streams.jsonl "$out/streams.jsonl"
python3 -m pytest -q tests ros2/geozigzag_gazebo/test experiments/phase3d/test_humble_offline.py
node tests/browser/planning-state.cjs
```

Audit host versions were Python 3.10.12, NumPy 1.24.2, PyYAML 6.0.2, pyproj 3.7.1, Shapely 2.0.6, ffprobe 4.4.2 and Node 24.24.0 for browser tests. Compare numerically when library versions differ. The full suite uses prior Phase 2 references and local HTTP sockets. Browser tests require a recent Node runtime with Playwright, Chrome and a dedicated local Studio server. The automatic test starts its own mock backend.

```bash
python3 -m geozigzag.web_server --host 127.0.0.1 --port 19847 --no-auto-port --no-dem --no-catastro --auto-recon-dir "$out/sessions" &
server=$!
trap 'kill "$server"' EXIT
sleep 2
kill -0 "$server" || exit 1
CHROME_PATH=/usr/bin/google-chrome STUDIO_URL=http://127.0.0.1:19847/ node --test --test-concurrency=1 tests/browser/phase3c-auto-recon.cjs tests/browser/studio.cjs
```

## Verification record

On 2026-12-23 the final runtime revision 38bf047 passed 593 Python tests in 281.18 s, including eight offline Humble fault cases. Browser rerun passed ten Studio cases and one automatic workflow with simulated backend, plus five planning-state cases. The new input-edit test disables execution until regeneration. The 34-test commissioning subset passed locally. Bash syntax and embedded Python syntax were checked for the runbook. The audit-only extensions in 7683564 and 5d7efb9 ran against all six archives and retained the previous numerical results. No target installation, DDS motion, Gazebo rerun or physical safety qualification was performed.
