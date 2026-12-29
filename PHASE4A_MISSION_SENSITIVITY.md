# Phase 4A mission sensitivity

## Scope and protocol

P4A-29 M is an offline, one-factor sensitivity study on six distinct archived Phase 3D scenes. Each scene contributes one blind reconstruction and one nominal plan. Repeated navigation runs are not independent scenes. Inputs are the archived mission geometry and planning options. The original `generate_robot_coverage` is called with the same crop-wall and lane-anchor construction as the Studio mission adapter. The archived start corner is fixed. The scene and plant truth are read only for evaluation. There is no navigation, sensing, ROS or Gazebo execution.

The selected worlds are D01, D02, D04, D06, D09 and D11. A completed mission is preferred when available, followed by an unfrozen source and lexical run order. Operator-edited missions are excluded. The frozen navigation replays share the original GPS mission and contribute no additional independent geometry. The sample is historical development evidence with prior tuning exposure. The D11 blind run belongs to the same scene as its repeated and assisted trials. No held-out generalization claim follows.

## Perturbations

Each scene uses the baseline and four signed changes for each factor. Orientation rotates the row axis about the geographic anchor by ±1 or ±3 degrees. Lateral displacement shifts all row offsets by ±0.05 or ±0.15 m. Pitch changes every adjacent spacing by ±0.05 or ±0.15 m while keeping the offset centroid fixed. Length moves the far end by ±0.5 or ±1.5 m, with the near end fixed. Endpoint shift moves both ends by the same amounts. Headland changes the planner option by ±0.25 or ±0.5 m. These are imposed geometric perturbations, not measured error distributions.

The planner constructs its own polygon from the geometry and headland option. Changing headland here also changes that constructed polygon, while the scoring boundary stays fixed. The result cannot establish feasibility on an independently constrained or irregular headland. Planner acceptance does not imply physical feasibility.

## Scoring

The local ENU projection uses the archived world origin. True aisle centerlines span the nominal crop length and lie halfway between adjacent nominal rows. Coverage is the fraction of each true aisle within 0.15 m of a row-phase segment, averaged equally over aisles. A usable aisle has at least 90% coverage by this diagnostic definition. Centerline error is the mean distance from each true aisle midpoint to the union of planned row segments. The signed minimum gap is the distance from each finite-radius stem center to the full planned polyline minus its radius and a 0.30 m disk. A crop intersection counts a stem whose signed disk gap is negative. Multiple intersections with the same stem count once. Headland violations count sampled headland segments not covered by the fixed scene boundary inset 0.30 m. The test does not model steering, localization, slip, dynamic obstacles or a physical footprint. It cannot certify navigation safety.

## Results

All 150 plans were accepted by the original planner. All six nominal plans had full diagnostic coverage and no intersected stems. Reconstructed baseline waypoint counts matched the archived missions in all six scenes. The maximum position discrepancy was 0.043 mm, attributable to geometry serialization precision. The lowest nominal disk gap was 72.3 mm. The six scenes have different lengths and row counts, so the following means give each scene equal weight. Minimum gap is the minimum over the six scenes. Overlap scenes count scenes with at least one intersected stem.

| Perturbation | Mean coverage | Minimum gap mm | Overlap scenes |
|---|---:|---:|---:|
| Baseline | 1.000 | 72 | 0/6 |
| Orientation −3° | 0.123 | −301 | 6/6 |
| Orientation −1° | 0.866 | −197 | 1/6 |
| Orientation +1° | 0.776 | −82 | 3/6 |
| Orientation +3° | 0.109 | −307 | 6/6 |
| Lateral −150 mm | 0.624 | −21 | 3/6 |
| Lateral −50 mm | 1.000 | 79 | 0/6 |
| Lateral +50 mm | 1.000 | 22 | 0/6 |
| Lateral +150 mm | 0.376 | −78 | 3/6 |
| Pitch −150 mm | 0.774 | −284 | 3/6 |
| Pitch −50 mm | 0.952 | 16 | 0/6 |
| Pitch +50 mm | 1.000 | 21 | 0/6 |
| Pitch +150 mm | 0.710 | −279 | 3/6 |
| Length −1.5 m | 0.899 | −282 | 6/6 |
| Length −0.5 m | 0.996 | 72 | 0/6 |
| Length +0.5 or +1.5 m | 1.000 | 72 | 0/6 |
| Endpoint shift −1.5 m | 0.899 | −282 | 6/6 |
| Endpoint shift −0.5 m | 0.996 | 72 | 0/6 |
| Endpoint shift +0.5 m | 1.000 | 72 | 0/6 |
| Endpoint shift +1.5 m | 0.930 | −290 | 3/6 |
| Headland ±0.25 or ±0.5 m | 1.000 | 72 | 0/6 |

Orientation produces large lateral displacement over a long field. Its effect depends on the anchor location and direction. Underestimation of length can bring the turn into a true crop row even with an accepted plan. Overestimation by 1.5 m did not cause an overlap in these particular fields. These results depend on the 0.85 m exit margin, geometry and discretization. The headland parameter changes yielded no difference in the reported metrics with this polygon construction and skid-steer planner. Headland violations against the fixed inset were zero throughout. The result cannot be extended to constrained turns, Ackermann vehicles or physical boundaries.

The analysis ranks orientation, lateral displacement, pitch and early turns as important geometric risks under the tested perturbations. A mission-risk model should also represent correlations among row offsets, heading and endpoints. The magnitudes tested are sensitivity probes. Estimating operational probabilities requires independent error distributions and a validated vehicle and obstacle model.

## Reproduction

The derived table is `experiments/phase4a/data/mission_sensitivity.csv`. The table records the seed and SHA-256 of each mission, scene and truth input. Timing is wall-clock and varies across hosts. All other columns should reproduce to numerical tolerance with the same dependencies.

```bash
export OPENBLAS_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH=.
R=/media/robotica/2TB/geozigzag_phase3d_consolidation
OUT=$(mktemp -d)
python3 -m experiments.phase4a.mission_sensitivity --root "$R" --output "$OUT/mission_sensitivity.csv"
python3 -m pytest -q experiments/phase4a/test_mission.py
```

The output path must be new. The archived study took approximately 4.1 s in the planner and scoring calls on the local host, excluding startup and I/O outside the calls. Tests use synthetic geometries to check isolation, pitch, orientation and scoring. Source code is in `experiments/phase4a/mission_sensitivity.py`.
