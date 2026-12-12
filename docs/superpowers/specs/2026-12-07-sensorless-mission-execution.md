# Sensorless Mission Execution

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

## Context

The Phase 2 RGB-D survey bag has already been acquired. Mission execution needs
odometry, TF, IMU and command/event streams, but does not consume camera images,
depth images or point clouds. A previous Gazebo Classic mission run ended in an
OGRE assertion while camera sensors were active. The crash cause is unconfirmed.

## Decision

Add an opt-in `camera_sensors` launch argument to `phase2.launch.py`, defaulting
to `true`. When set to `false`, remove only camera and depth sensor elements
from the generated robot description and do not start the depth-noise adapter.
Keep camera links and joints, drive, odometry, TF, IMU, GNSS, scenario geometry
and survey defaults intact. The flag is a reversible execution diagnostic, not
a claim that camera rendering caused the prior crash.

## Acceptance

- Default launch behavior retains the camera/depth sensors.
- `camera_sensors:=false` removes all camera/depth sensor elements and their
  plugins while retaining sensor frames/links, IMU, GNSS, differential drive
  and joint-state plugins.
- The depth-noise adapter is not launched when camera sensors are disabled.
- Focused description-overlay tests pass.
- A new isolated Gazebo attempt completes the frozen mission and records an
  execution bag. If Gazebo crashes again, preserve evidence and stop retries.

## Limits

The previous crash had no stack trace identifying the responsible component.
Disabling camera sensors tests one plausible load contributor; it does not
prove causation. The accepted survey bag remains the RGB-D evidence source.
