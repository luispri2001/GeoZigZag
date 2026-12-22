# Phase 3A maize scenario generator

`cornfield.generate` extends the existing GeoZigZag `ScenarioConfig` and
`render_world_sdf` path. It writes one SDF model per plant and a separate
`ground_truth.json`. Keep the truth file outside every survey, reconstruction,
localization and planning input directory.

The current nominal defaults create four configured rows when the supplied
scenario requests four rows, using `plant_spacing_m=0.25`. Row-to-row spacing
comes from `ScenarioConfig.rows.spacing_m`, so a nominal pitch near 1.05 m is
selected by the experiment configuration after the robot swept width and side
margins are measured. Optional per-row offsets and lengths support irregular
layouts. The random seed controls mesh variant, scale and orientation as well
as the requested plant-position jitter. Missing plant IDs remain explicit in
the exported truth.

Every plant uses a stable Gazebo model ID such as `plant_r002_p0003`. Its
visual canopy references Summit Agriculture `corn_3`, `corn_4` or `corn_5`.
The default physical proxy is one vertical cylindrical stem collision using
Gazebo Classic's default ODE solid response. The optional
`canopy_collision_enabled=True` adds the original Summit COLLADA mesh collision
with the contact parameters from `maizes2.world`. The mesh collision's zero
stiffness settings are retained for controlled comparison. Contact frequency,
penetration and episode behavior still require measured Gazebo contact trials.

The generated world sets `spherical_coordinates/heading_deg` to 180 degrees,
using the sign convention identified by the Phase 2.7 isolated simulator
probe. Robot GNSS reception and signed displacement still require a dynamic
check before mission planning.

## Use

Run from the repository root after sourcing ROS 2 Humble and setting the model
path. For the local Summit checkout:

```python
from pathlib import Path
from geozigzag_gazebo.scenario import load_scenario_config
from experiments.phase3a.simulation.cornfield import generate

scenario = load_scenario_config(Path("ros2/geozigzag_gazebo/config/scenarios/baseline.yaml"))
world_path, evaluator_truth_path = generate(
    scenario,
    Path("/absolute/path/to/new/run/world"),
    assets_root=Path("/home/robotica/easynav_sim_ws/src/simulation_assets"),
    plant_spacing_m=0.25,
)
```

The function refuses to replace an existing `field.world` or
`ground_truth.json`. ROS/Gazebo must receive the Summit `models` directory in
`GAZEBO_MODEL_PATH`. For example:

```bash
export GAZEBO_MODEL_PATH=/home/robotica/easynav_sim_ws/src/simulation_assets/models
```

Validation uses no Gazebo process:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
PYTHONPATH=ros2/geozigzag_gazebo:$PYTHONPATH \
/usr/bin/python3 -m pytest -q tests/test_phase3a_simulation.py --disable-warnings
```

The test suite checks stable IDs, deterministic output, exact scenario-to-SDF
world hash linkage, nominal row and lane counts, explicit omissions,
per-row geometry, ENU/WGS84 projection, collision toggling, asset failures and
refusal to overwrite previous artifacts. It does not validate Gazebo physics,
mesh contact behavior, camera topics or localization.
