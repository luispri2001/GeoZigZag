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
