# Jabalí commissioning procedure for automatic reconnaissance

**Proposed procedure only. Physical acquisition remains frozen.** No robot was contacted. Obtain explicit authorization naming the unit and operation before connection, installation, recording or motion. A stationary capture needs acquisition approval too. A successful bench check does not authorize driving. Use a trained safety operator with an independent physical stop, a second observer and a cleared test area. No firmware or system service changes are required by this procedure. Reserve a maintenance window with autonomous command output inhibited throughout installation. Duration is unmeasured.

## 1. Prepare an isolated checkout

Use Ubuntu 22.04 with the target's approved ROS 2 Humble environment, Python 3.10, existing Wildboar bringup, robot_localization, Nav2, nav2_simple_commander, TF2 and message packages. Prefer the approved operator host when the Jetson lacks binary dependencies. Use the same architecture and interpreter as the intended host for dependency preparation. Do not copy x86 wheels to a Jetson. Pin the audited runtime below. The adjacent audit documents can be read from the branch tip.

```bash
set -e
rev=11eed3ce3b3f63256ca924f62e1d8efb55aa1606
dest="$HOME/geozigzag-audit-$rev"
test ! -e "$dest"
git clone --single-branch --branch phase3d/consolidation git@github.com:luispri2001/GeoZigZag.git "$dest"
cd "$dest"
git switch --detach "$rev"
test "$(git rev-parse HEAD)" = "$rev"
source /opt/ros/humble/setup.bash
deps="$HOME/.local/share/geozigzag/deps-$rev"
test ! -e "$deps"
/usr/bin/python3 -m pip install --target "$deps" --only-binary=:all: -r requirements-survey.txt -r requirements-dev.txt
export PYTHONPATH="$PWD:$deps:$PYTHONPATH"
/usr/bin/python3 -m pip freeze --path "$deps" > "$deps/installed.txt"
/usr/bin/python3 -c 'from experiments.phase3b import active, active_fit, active_move, active_safety, active_sensor; from nav2_simple_commander.robot_navigator import BasicNavigator; from robot_localization.srv import FromLL; from lifecycle_msgs.srv import GetState; from nav2_msgs.action import FollowWaypoints; print(FollowWaypoints.Result())'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q tests/test_phase3c_geo_recon.py tests/test_phase3d_audit.py experiments/phase3d/test_humble_offline.py
/usr/bin/python3 -m geozigzag.web_server --help
```

If Git access or binary wheels are unavailable, stage an approved checkout and wheelhouse offline, verifying the same revision and dependencies. Stop on any import or ABI error. Studio children explicitly run /usr/bin/python3 after sourcing Humble. Activating a venv alone is insufficient. Preserve the environment, installed versions, unit ID, software revisions, TF calibration and baseline launch configuration privately. No Gazebo overlay or Phase 3C simulation launch is required. The installed ROS imports and CLI were checked on the audit host only. The clean install and all target steps are unverified.

The revision above is a research checkpoint for inhibited rehearsal only.
Keep GZZ_FLANK, GZZ_DENSE_DEPTH and GZZ_VIEW_ZERO_ONLY unset. The exterior
survey and modified behavior trees are simulation experiments. Never copy
the inflation-only configuration to a robot. Use its approved obstacle sources,
controller, command arbitration and navigation bringup.

## 2. Establish the interface contract with drive power inhibited

After named access approval, source the unit's approved workspace and set ROBOT_NS and ROS_DOMAIN_ID from its deployment record. Verify identity before discovery. Do not assume domain 221 or derive it from a fleet number. Use the same shell for all stages. Never source an unreviewed setup file. Use a private, isolated ROS domain with only the intended robot and no simulation. Check effective ROS_LOCALHOST_ONLY, RMW implementation, clock synchronization and DDS configuration on both ends. A remote operator host needs the site's approved network discovery configuration.

```bash
: "${ROBOT_NS:?set approved namespace including leading slash}"
: "${ROS_DOMAIN_ID:?set verified robot domain}"
export ROBOT_NS ROS_DOMAIN_ID GZZ_USE_SIM_TIME=0
export GZZ_ROBOT_NS="$ROBOT_NS"
ros2 node list --no-daemon
ros2 topic list -t
ros2 service list -t
ros2 action list -t
```

Local source snapshots, **not deployment inventory**, were wildboar_localization 5aca23c, wildboar_navigation 6e82de9, wildboar_sensors 1a593f3 and wildboar_jetson_firmware 43101f8 under ~/easynav_sim_ws/src. Inspect actual remappings. The localization dual_ekf launch reads relative fix and imu/data_compass, while the Studio defaults end in gnss/fix and imu/data. Navigation bringup remaps nav2_cmd_vel and cmd_vel. The serial bridge source subscribes to absolute /cmd_vel and /controller_active. Its controller_timeout_sec concerns manual control. Loss of manual activity can allow autonomous commands. Never use joystick release as an emergency stop.

Map each variable below to a **verified fully qualified topic** from discovery and approve the velocity path separately. Do not route a test directly to the serial bridge. No automatic remapping can prove the correct robot.

| Exported variable | Required contract |
|---|---|
| GZZ_GNSS_TOPIC | sensor_msgs/msg/NavSatFix with antenna frame, valid source stamp and verified RTK status from receiver diagnostics |
| GZZ_IMU_TOPIC | sensor_msgs/msg/Imu with earth-referenced ENU quaternion, mounting TF and validated geographic heading |
| GZZ_ODOM_TOPIC | nav_msgs/msg/Odometry with odom parent, base_link child, signed displacement and reliable twist |
| GZZ_RGB_TOPIC and GZZ_DEPTH_TOPIC | sensor_msgs/msg/Image in the same registered optical frame, rgb8/bgr8 and 32FC1 metres or 16UC1 millimetres |
| GZZ_RGB_INFO_TOPIC and GZZ_DEPTH_INFO_TOPIC | sensor_msgs/msg/CameraInfo matching streams and calibrated intrinsics |
| GZZ_CMD_VEL_TOPIC | geometry_msgs/msg/Twist at the approved safety arbiter input, independently gated and watched |

```bash
for var in GZZ_GNSS_TOPIC GZZ_IMU_TOPIC GZZ_ODOM_TOPIC GZZ_RGB_TOPIC GZZ_DEPTH_TOPIC GZZ_RGB_INFO_TOPIC GZZ_DEPTH_INFO_TOPIC GZZ_CMD_VEL_TOPIC; do
  test -n "${!var}" || exit 1
  export "$var"
  ros2 topic info -v "${!var}"
done
for topic in "$GZZ_GNSS_TOPIC" "$GZZ_IMU_TOPIC" "$GZZ_ODOM_TOPIC" "$GZZ_RGB_INFO_TOPIC" "$GZZ_DEPTH_INFO_TOPIC"; do
  timeout 10 ros2 topic echo --once --qos-reliability best_effort "$topic"
done
ros2 service type /fromLL
ros2 action info /follow_waypoints
for server in controller_server bt_navigator waypoint_follower; do
  ros2 lifecycle get "/$server"
  ros2 param get "/$server" use_sim_time
done
```

Recon alone does not require active Nav2. For mission dispatch require exactly one intended global /fromLL (robot_localization/srv/FromLL), one global /follow_waypoints (nav2_msgs/action/FollowWaypoints) server and all three lifecycle nodes active on real time. Namespaced-only actions or TF require reviewed integration before proceeding. The namespace field alone cannot redirect these endpoints. Avoid duplicate EKFs, multiple map publishers and concurrent velocity sources. Do not launch phase3c_nav2.launch.py on hardware.

Measure the loaded unit in the base_link frame. Record wheel extremes, camera
brackets, antenna, bumper, cables and implements at all relevant heights and
steering positions. Measure the turning envelope and braking distance under
the intended load and surface. Compare the measured polygon to both live
costmaps, padding and the independent collision monitor. The simulated hull
(0.425 × 0.298 m), historical Nav2 rectangle (0.60 × 0.56 m), 0.30 m radius
and 0.05 m diagnostic threshold are separate quantities. None certifies
operational clearance. Require a reviewed allowance for pose and crop errors,
latency and stopping distance before choosing an aisle.

Verify map → odom → base_link and base_link → each actual sensor frame with `ros2 run tf2_ros tf2_echo base_link "$FRAME"` for each observed frame. Verify antenna lever arm, base height (code assumes 0.20755 m), wheel footprint, IMU sign, declination and optical alignment independently. Check a surveyed east and north baseline by calling /fromLL on three known points with drive disabled, substituting verified decimal coordinates.

```bash
ros2 service call /fromLL robot_localization/srv/FromLL "{ll_point: {latitude: $LAT, longitude: $LON, altitude: 0.0}}"
```

Map differences must agree with east-positive x and north-positive y and the approved error budget. Check base yaw 0 east and +π/2 north. A translation is permissible. An unexplained rotation, wrong datum, unreliable RTK, missing TF or sensor calibration mismatch blocks motion. NavSatFix status alone is insufficient. The probe is advisory.

## 3. Stationary acquisition after explicit release of the freeze

Keep drive inhibited. Choose an approved private archive path with at least 15 GiB free **after** projected acquisition and logs. Check with df. Estimate space using the first NPZ size times maximum views plus logs, concurrent recording rates times duration and contingency. Never reuse an earlier output directory.

```bash
: "${ARCHIVE:?set approved archive root}"
df -h "$ARCHIVE"
export RUN_DIR="$(mktemp -d "$ARCHIVE/jabali-XXXXXXXX")"
/usr/bin/python3 - <<'PY'
import os, rclpy
from experiments.phase3b.active_sensor import Sensor
rclpy.init(args=[])
sensor = Sensor(os.environ["RUN_DIR"], robot_ns=os.environ["ROBOT_NS"], use_sim_time=False)
try:
    if not sensor.wait_for_geographic_anchor(timeout_s=30.0):
        raise RuntimeError("No valid geographic anchor")
    view = sensor.observe(0)
    assert sensor.geographic_anchor["pose_source"] == "gnss_imu"
    print(view["archive"], view["stamp_s"], view["yaw_enu_rad"], view["points"].shape)
finally:
    sensor.destroy_node()
    rclpy.try_shutdown()
PY
du -h "$RUN_DIR/view_00.npz"
```

Require meaningful registered depth and level ground, coherent orientation, RGB/depth skew ≤40 ms, pose age ≤200 ms, latest GNSS ≤250 ms at exposure and stationary velocities ≤0.03 m/s and ≤0.05 rad/s. Inspect the saved data. Do not relax gates to make an incompatible driver pass.

## 4. Inhibited rehearsal and separately authorized movement

Start Studio only on loopback, outside any shared browser session. Keep unrelated web pages closed. This service is unauthenticated. Prevent untrusted local clients and disable external forwarding. A dedicated sessions directory prevents reuse of an old plan.

```bash
/usr/bin/python3 -m geozigzag.web_server --host 127.0.0.1 --port 19847 --no-auto-port \
  --robot-ns "$ROBOT_NS" --ros-domain-id "$ROS_DOMAIN_ID" --no-use-sim-time \
  --auto-recon-dir "$RUN_DIR/sessions" --no-dem --no-catastro
```

1. Open http://127.0.0.1:19847/ locally. In Coverage → Auto recon manually confirm namespace, verified domain and **simulated time unchecked** before Connect. Do not press Start on the strength of the probe alone. Start can immediately command motion.
2. With traction physically isolated and outputs routed to a verified test sink, rehearse cancellation, publisher loss, invalid GNSS, out-of-date stamps, IMU/odom loss, process death and network loss. Inject faults only in an isolated bench environment. Verify zero velocity downstream, cancellation result, actual actuator inactivity, watchdog deadline and rearming requirements. A failed or unconfirmed stop requires the physical stop and inspection. No automatic retry.
3. Before any powered test require separate approval, a proven independent velocity watchdog and physical stop, exclusive command arbitration, calibrated collision protection including turns, measured stopping distance and sufficient clearance for uncertainty. Record authorized limits. Stop if unavailable. The 3C costmaps have no obstacle source. Never use E03/E10 as initial field trials.
4. Only after these gates, begin with a cleared headland, a stationary oblique view spanning several rows, a spotter outside the swept envelope and an approved small travel budget. Start reconnaissance, verify cancellation first and inspect the standstill before a fresh session. Review decision.json, observed support, aisle widths, crop ends and field boundaries. Abstention, GNSS degradation, unexpected drift or inadequate margin ends the trial. A provisional fit grants no motion permission. Check the first view uses gnss_imu.
   Treat unknown, estimated or out-of-range ends as unresolved. Record any
   independently surveyed operator length and its provenance separately.
   A visible patch of ground between rows cannot certify the full turn area.
5. Generate and review the GPS mission separately. Verify first approach, turns, each swept footprint and final exit. Require a separate mission authorization before Send & execute. Record action results, planned and local paths, command arbitration input/output, odometry, TF, GNSS quality and independent measured positions. Never substitute GNSS trace for truth.

**Rollback.** Inhibit drive, request cancellation, confirm action termination and measured standstill, then stop only this Studio process. If confirmation fails, keep the emergency stop engaged. Restore the approved baseline launch and topic routing, close the isolated shell, retain the checkout and all logs, verify no new command publisher remains and obtain release from the responsible operator. Do not restart autonomous control as part of rollback.
