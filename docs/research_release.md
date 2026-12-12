# GeoZigZag v0.2.0-research

This milestone combines the geographic application, Phase 2 field survey and
the validated Phase 2.1 replay optimizations. It provides offline reconstruction,
review and waypoint export for research. The release tag identifies the integrated
revision. Numerical evidence below identifies the commit actually measured.

| Milestone | Git reference | Evidence |
|---|---|---|
| Geographic mission and coverage planner | [`f35b586`](https://github.com/luispri2001/GeoZigZag/commit/f35b586aabe8216ee7923d62f693b3ea46b4271d) | [Interface archive](https://drive.google.com/drive/folders/1LRie3BwSRil9r59OcgE-wGqpy26ZFGsO) |
| Phase 2 Gazebo scenario and paired observations | [`efd82a3`](https://github.com/luispri2001/GeoZigZag/commit/efd82a3a23a9c07e5f8058c203731ac329f022d1) | [Simulation archive](https://drive.google.com/drive/folders/1JAHxlYIOPXM1q3Fr3GvDC6_BQgcVYZQL) |
| Integrated RGB-D baseline | [`ed2dd2d`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-experimental-baseline-2026-12-10) | [Recorded field evidence](https://drive.google.com/drive/folders/1Rt1mKQYiyRLt12hGKBLRmSlTJtOd4SUE) |
| Frozen GNSS baseline and frame correction | [`912200f`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-gnss-baseline-2026-12-10), [`09e291d`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-framefix-2026-12-10) | [Independent review and figure bundle](https://drive.google.com/drive/folders/1cvjHrG81eAfpLZ3yaTDlYtrW35jJg_lh) |
| Robust source arbitration and field geometry | [`93347f7`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-robust-estimation-2026-12-10) | [Comparative results archive](https://drive.google.com/drive/folders/1t3dU0BIMomt4PM1Hw7fG0WAARbs9OXvM) |
| Integrated Studio with separate workspaces | [`082c907`](https://github.com/luispri2001/GeoZigZag/commit/082c9078097e9765269ea08be29f5d61e380f716) | [Web release candidate evidence](https://drive.google.com/drive/folders/1cFeQO4cO5y65KP79fn6r_uHWNCV23c8Y) |
| Resource audit and optimized replay | [`7708f9c`](https://github.com/luispri2001/GeoZigZag/commit/7708f9c415ac1a821c0aaf0bbd5cc4ebcc1297b7) | [Resource audit](https://drive.google.com/drive/folders/18rmhOkLFpC1aUPKnIno6YAuRYlbO9B8s), [optimization evidence, figures and scripts](https://drive.google.com/drive/folders/1ZV0BqzcMGEs_3N_XhLK_KafdxxMv7AEH) |

## Reproduce

Use the [README](../README.md) to install and launch. The optimization bundle
specifies the exact baseline, candidate and source bag hashes used by the
benchmark. Use those revisions for the archived comparison. This consolidation
changes the survey configuration's default filesystem paths to home-relative
paths. Pass explicit `--bag` and `--out` for current replays.
The numerical settings and topic configuration come from the validated candidate.

With ROS Humble and the survey dependencies available, run from the repository root:

```bash
export PYTHONPATH="$PWD/ros2/geozigzag_gazebo${PYTHONPATH:+:$PYTHONPATH}"
python -m pytest -q tests ros2/geozigzag_gazebo/test \
  -k 'not test_plan_only_entry_point_reproduces_the_attempt_019_reference and not test_real_wildboar2_test_bag_abstains_safely_and_generates_visualizations'
```

The two exclusions are the historical attempt-019 replay and a separate
Dec-9 Wildboar replay. They refer to external recordings and, for attempt-019,
a frozen mission reference. The release run used the Dec-10 ROBUST references
and a real Roundtrip 1 browser import. Use Node.js 20+ and the browser runner
below while the application is open:

```bash
npm install --no-save playwright@1.50.1
npx playwright install chromium
STUDIO_URL='http://127.0.0.1:8788/web/index.html?terrain=off' \
node --test --test-concurrency=1 tests/browser/{planning-state,studio,phase2}.cjs
```

Add `ui-ux-editor.cjs` and `phase2-real.cjs` when the saved ROBUST runs,
the Straight web fixture and the original Roundtrip 1 bag are available.
Those suites select saved run IDs recorded in the test sources and write new
runs only to the configured release state. Set `SCREENSHOT_DIR` to capture
evidence. Set `CHROME_PATH` when using a locally installed Chromium binary.

The Gazebo package is under `ros2/geozigzag_gazebo`. Its historic pilot config
records absolute references to external simulator overlays, a recording and
a reference mission. Use the archive to select those artifacts and provide
their paths in a local copy of that config. Gazebo package unit tests cover
configuration, geometry and observation contracts. The release validation
uses offline replay and planning.

## Historical and operational boundaries

The release descends from the optimized candidate and includes the validated
simulation and survey work in its ancestry. The separate semantic-router
prototype, manuscript workspace, endpoint experiments and existing local edits
are preserved as historical sources. The endpoint experiments at `dc4cb9d` and
`0969700` remain separate. The integrated version already carries its own
authoritative endpoint mask and alignment gates, with validation at the commits
listed above. Uncommitted work in the existing worktrees remains outside
publication. The root repository has no declared general distribution license.
Historical component notices and author attribution stay with their original files.

Field measurements support comparisons on the recorded cases. Inferred row
coverage, RTK outages, source disagreement, missing ends and insufficient
clearance require review or can cause abstention. Mapping services are optional
for fixture-based tests and need access for uncached real data. The release
offers offline plan exports. Field execution, a shared ingestion pipeline and
guided acquisition remain future experiments.
