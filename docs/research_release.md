# GeoZigZag v0.2.0-research

This milestone combines the geographic application, Phase 2 field survey and
the validated Phase 2.1 replay optimizations. It provides offline reconstruction,
review and waypoint export for research. The release tag identifies the integrated
revision. Numerical evidence below identifies the commit actually measured.

| Milestone | Git reference | Evidence |
|---|---|---|
| Geographic mission and coverage planner | [`f35b586`](https://github.com/luispri2001/GeoZigZag/commit/f35b586aabe8216ee7923d62f693b3ea46b4271d) | [Interface archive](https://drive.google.com/drive/folders/1LRie3BwSRil9r59OcgE-wGqpy26ZFGsO) |
| Phase 2 Gazebo scenario and paired observations | [`efd82a3`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase2-gazebo-simulation) | [Simulation archive](https://drive.google.com/drive/folders/1JAHxlYIOPXM1q3Fr3GvDC6_BQgcVYZQL) |
| Integrated RGB-D baseline | [`ed2dd2d`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-experimental-baseline-2026-12-10) | [Recorded field evidence](https://drive.google.com/drive/folders/1Rt1mKQYiyRLt12hGKBLRmSlTJtOd4SUE) |
| Frozen GNSS baseline and frame correction | [`912200f`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-gnss-baseline-2026-12-10), [`09e291d`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-framefix-2026-12-10) | [Independent review and figure bundle](https://drive.google.com/drive/folders/1cvjHrG81eAfpLZ3yaTDlYtrW35jJg_lh) |
| Robust source arbitration and field geometry | [`93347f7`](https://github.com/luispri2001/GeoZigZag/tree/phase2-wildboar2-robust-estimation-2026-12-10) | [Comparative results archive](https://drive.google.com/drive/folders/1t3dU0BIMomt4PM1Hw7fG0WAARbs9OXvM) |
| Integrated Studio with separate workspaces | [`082c907`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase2/release-candidate) | [Web release candidate evidence](https://drive.google.com/drive/folders/1cFeQO4cO5y65KP79fn6r_uHWNCV23c8Y) |
| Resource audit and optimized replay | [`7708f9c`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase21/reconstruction-efficiency) | [Resource audit](https://drive.google.com/drive/folders/18rmhOkLFpC1aUPKnIno6YAuRYlbO9B8s), [optimization evidence, figures and scripts](https://drive.google.com/drive/folders/1ZV0BqzcMGEs_3N_XhLK_KafdxxMv7AEH) |
| Phase 2.1 efficient sensor acquisition | [Measured revision `ee5c988`](https://github.com/luispri2001/GeoZigZag/commit/ee5c988e39465b0504d08eb63b40055310f10aa0) | [Scientific evidence index](https://docs.google.com/document/d/1ssYlssZCQNDPSVHNaHbJDqixqUv3rIZO/edit), [reproduction and future research](../experiments/phase21_sensor_acquisition/README.md#closed-experiment) |


## Sensor and acquisition research follow-up

The three studies below are integrated research tools. They use Straight and
both Roundtrips as development recordings. The scored comparisons are to
archived pipeline outputs and separately defined synthetic geometry.

| Study | Measured revision | Reproduction and evidence |
|---|---|---|
| Sensor ablation ([PR #3](https://github.com/luispri2001/GeoZigZag/pull/3)) | [`30dd738`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase21/minimum-sensor-information) | [Instructions](../experiments/phase21_minimum_sensors/README.md), [scientific evidence](https://docs.google.com/document/d/1BhWQ5X8NliKJrdE9McEERUXBS1lP458h/edit) |
| Minimum acquisition ([PR #4](https://github.com/luispri2001/GeoZigZag/pull/4)) | [`8c5c739`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase23/minimum-acquisition) | [Instructions](../experiments/phase23_minimum_acquisition/README.md), [scientific evidence](https://docs.google.com/document/d/1cLRN4gXqjtKSOUZvsJmqfffMvrENqtuO/edit) |
| Sufficiency frontier ([PR #5](https://github.com/luispri2001/GeoZigZag/pull/5)) | [`e7324cb`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase24/sufficiency-frontier) | [Instructions](../experiments/phase24_sufficiency_frontier/README.md), [scientific evidence](https://docs.google.com/document/d/1eojvLYKSUgBpE7dAf6L-4lxxA4RWkwqU/edit) |

Phase 2.2 uses the Phase 2.1 analysis helper and full-data outputs. Phase 2.3
uses the Phase 2.2 full-acquisition local estimates for scoring after fitting.
Phase 2.4 loads the hash-verified Phase 2.3 extractor from Git and also uses
the Phase 2.2 references for scoring. The pinned extractor and comparison
inputs are available in the evidence ZIPs. The replay dependencies are the
existing survey requirements, ROS Humble message packages, and SQLite. The
consolidation adds no production Python or ROS dependencies.

The wheel-topic ablation reproduced the three reference plans. That result
applies to replay with the recorded poses and does not establish hardware
independence. The direct-depth adapter with RGB messages removed diverged on
both Roundtrips in Phase 2.2. Phase 2.4 matched the same-pattern outputs across
image modes within its separate causal height-band estimator.

**No repeatable fixed minimum acquisition was established.** A nearly static
five-pair estimate matched the local pattern at one Straight start; the
result did not generalize across starts or field dimensions. This is separate
from complete mission sufficiency, which also requires independent field
geometry and verified clearance. **Geographic accuracy remains unvalidated
against independent physical ground truth.** Exact replay agreement and
acceptance in the synthetic rectangles do not measure error in a real field.
The archives retain unavailable windows, abstentions, unsuccessful
configurations and generated routes that failed the synthetic checks.


### Offline research closure

[Phase 2.5 (PR #6)](https://github.com/luispri2001/GeoZigZag/pull/6) preserves
lightweight localization experiments at measured revision
[`24dd9b8`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase25/lightweight-localization).
The [offline research handoff](phase2/offline_research_handoff.md) records the
selected no-wheel recording profile, its dependencies, the pending JPEG Q90
and Float32 Jetson validation, and the limitations of the unsuccessful pose
alternatives. These findings do not change production defaults.

## Archived Git references

The active branches are `main` for stable Studio and `develop` for the full research environment. The [branch workflow](../README.md#branch-workflow) describes how to promote validated changes. Archived experiment links resolve through annotated tags.

| Former branch | Exact revision | Archival tag | Purpose |
|---|---|---|---|
| `perception/endpoint-integration` | `dc4cb9d` | [`archive/perception/endpoint-integration`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/perception/endpoint-integration) | Standalone RGB-D endpoint extraction and authoritative mask handling. The experimental branch stays outside the release. |
| `perception/endpoint-support-gate` | `0969700` | [`archive/perception/endpoint-support-gate`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/perception/endpoint-support-gate) | Experimental endpoint support alignment gate. The experimental branch stays outside the release. |
| `phase2-gazebo-simulation` | `efd82a3` | [`archive/phase2-gazebo-simulation`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase2-gazebo-simulation) | Gazebo scenario, paired sensor freshness and footprint clearance. |
| `phase2/release-candidate` | `082c907` | [`archive/phase2/release-candidate`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase2/release-candidate) | Integrated Studio and separate planning workspaces. |
| `phase2/reusable-pipeline` | `93347f7` | [`phase2-wildboar2-robust-estimation-2026-12-10`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/phase2-wildboar2-robust-estimation-2026-12-10) | Field reconstruction and robust source arbitration. |
| `phase2/survey-web` | `9a1291b` | [`archive/phase2/survey-web`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase2/survey-web) | Shared geographic planning state and field-survey UI. |
| `phase21/reconstruction-efficiency` | `7708f9c` | [`archive/phase21/reconstruction-efficiency`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/phase21/reconstruction-efficiency) | Validated offline replay optimizations. |
| `research/v0.2.0` | `e267318` | [`v0.2.0-research`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/v0.2.0-research) | Frozen integrated research release validated and merged via PR #1. |
| `semantic-waypoint-router` | `bf98a00` | [`archive/semantic-waypoint-router`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/semantic-waypoint-router) | Standalone Streamlit semantic waypoint and map prototype. The prototype stays outside the release. |
| `sim-integration` | `8df8637` | [`archive/sim-integration`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/sim-integration) | Early simulation integration. |
| `local:field-survey-perception` | `caf4504` | [`archive/local/field-survey-perception`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/local/field-survey-perception) | Pre-association RGB-D perception checkpoint. |
| `local:perception/endpoint-mask-contract` | `aee97c8` | [`archive/local/endpoint-mask-contract`](https://github.com/luispri2001/GeoZigZag/tree/refs/tags/archive/local/endpoint-mask-contract) | Endpoint mask contract and wall association checkpoint. |

Use `git fetch origin --tags` and `git rev-parse "<tag>^{commit}"` to verify
an archived revision before creating a detached worktree. The experimental
results and reproducibility bundles are indexed in the [scientific release archive](https://drive.google.com/drive/folders/1sSeIem-uzDG6FdrKg3p9cJwhfU9FWlmr).

## Reproduce

Use the [developer guide](../README.md#development-setup) to install and launch. The optimization bundle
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
