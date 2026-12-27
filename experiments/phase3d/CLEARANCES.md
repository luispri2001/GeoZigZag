# Offline clearance reevaluation

## Scope and method

This analysis replays the twelve primary runs named in the frozen Neon report, using only archived data. No ROS graph, Gazebo or robot is started. The failed initial attempts remain in the original archive and are outside this twelve-run comparison. Ground truth is used only for evaluation.

For each recorded base pose after the final reconstruction view timestamp plus 1 s, the evaluator computes the minimum signed horizontal gap to each finite-radius SDF stem. A negative value denotes overlap of the two 2D shapes. The three envelopes are the historical 0.30 m radius disk, the historical local Nav2 footprint polygon from the archived YAML, and the projected URDF collision hull in `jabali_collision.json`. Polygon orientation follows the recorded base quaternion. The hull is a conservative convex projection, with continuous wheels bounded through a full turn. It does not model plant deformation, 3D separation, or real-world uncertainty.

The 0.05 m guard band is one historical Nav2 costmap cell. It is a diagnostic threshold, not a certified physical safety margin. Values are minima over recorded poses, with no interpolation or swept-volume guarantee. Contact counts cover the full recorder lifetime, including startup, and are independent of geometric clearance. A row is one recorded contact entry. An event here is a contiguous sequence of matching rows, broken by any other row or incomplete record. It is not necessarily a distinct physical impact. Each partial final contact row is counted separately as incomplete. A truncated final pose row is excluded.

## Results

All distances below are metres. The three columns include stem radius, unlike a point-to-stem-center distance. Status is the archived Nav2 outcome.

| Run | Status | Disk | Nav2 polygon | URDF hull | Stem contact rows | Contiguous events |
|---|---|---:|---:|---:|---:|---:|
| D01 | MISSION_COMPLETE | +0.0269 | +0.0269 | +0.1613 | 0 | 0 |
| D02 | MISSION_COMPLETE | +0.0134 | +0.0298 | +0.1609 | 0 | 0 |
| D03 | MISSION_COMPLETE | -0.0084 | -0.0083 | +0.1338 | 0 | 0 |
| D04 | MISSION_COMPLETE | +0.0952 | +0.1047 | +0.2454 | 0 | 0 |
| D05 | MISSION_COMPLETE | +0.0864 | +0.1008 | +0.2350 | 0 | 0 |
| D06 | MISSION_COMPLETE | -0.0220 | -0.0226 | +0.1188 | 0 | 0 |
| D07 | MISSION_COMPLETE | +0.0467 | +0.0564 | +0.1893 | 0 | 0 |
| D08 | MISSION_COMPLETE | +0.0424 | +0.0587 | +0.1916 | 0 | 0 |
| D09 | TIMEOUT | +0.6728 | +0.5851 | +0.7480 | 0 | 0 |
| D10 | MISSION_COMPLETE | +0.0417 | +0.0595 | +0.1912 | 0 | 0 |
| D11 | TIMEOUT | -0.2312 | -0.2405 | -0.1397 | 65156 | 40056 |
| D12 | MISSION_COMPLETE | +0.0395 | +0.0392 | +0.1810 | 0 | 0 |

D11 records 65,156 robot–plant contact rows and 40,056 contiguous events, matching the two distinct counts in Neon's detailed failure taxonomy. The headline's 40,056 “contact samples” should therefore be interpreted as contiguous events. D09 timed out without a recorded stem contact. D03 and D06 show overlap for the historical disk and polygon, but positive URDF hull clearance and no recorded stem contacts. These findings do not establish physical safety. D11 has negative URDF hull clearance and recorded robot–plant contacts.

Neon's reported disk margins differ from this table because this replay uses all execution-window poses, including turns, and finite stem radii. Its selected per-aisle values cannot be treated as whole-execution minima. A global minimum alone does not isolate planner error from controller tracking error. Use the independent path diagnostics for that attribution.

## Reproduction

From the repository root, with NumPy, SciPy, Shapely 2 and PyYAML available, run

```bash
OPENBLAS_NUM_THREADS=1 python3 -m experiments.phase3d.clearance_campaign /media/robotica/2TB/geozigzag_phase3d_runs --json /tmp/clearances.json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q experiments/phase3d/test_clearance_campaign.py
```

The archived output is `/media/robotica/2TB/geozigzag_phase3d_consolidation/baseline/clearances.json`. It includes per-envelope limiting plant and timestamp, sample counts below zero and the guard band, maximum pose spacing, and incomplete contact counts. The historical YAML is read from the archive's `sim_base/install` tree. Input recordings are never modified. The scenario mapping is explicit in the script. The output is preliminary simulated evidence and does not authorize hardware operation.
