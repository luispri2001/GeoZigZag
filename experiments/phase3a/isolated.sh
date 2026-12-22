#!/bin/bash
# Called only by the clean-environment supervisor.
set -eo pipefail
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 LANG=C.UTF-8
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source "$HOME/easynav_sim_ws/install/share/wildboar_description/local_setup.bash"
source "$GZZ_SIM_INSTALL/local_setup.bash"
export AMENT_PREFIX_PATH="$HOME/easynav_sim_ws/install:$GZZ_SIM_INSTALL/geozigzag_gazebo:/opt/ros/humble"
export GAZEBO_MASTER_URI=http://127.0.0.1:11566 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI='' LIBGL_ALWAYS_SOFTWARE=1
export GAZEBO_MODEL_PATH="$HOME/easynav_sim_ws/src/simulation_assets/models"
export GAZEBO_PLUGIN_PATH="$HOME/easynav_sim_ws/install/lib:$GAZEBO_PLUGIN_PATH"
export ROS_LOG_DIR="$2/log" PYTHONPATH="$PWD:$PYTHONPATH"
mkdir -p "$ROS_LOG_DIR"
export GEOZIGZAG_EXPECTED_ROS_DOMAIN_ID=221 GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI="$GAZEBO_MASTER_URI"
export GEOZIGZAG_ARTIFACT_ROOT="$2" OPENBLAS_NUM_THREADS=1
case "$1" in
mission_record)
  exec ros2 bag record -s sqlite3 --node-name phase3a_recorder --qos-profile-overrides-path "$PWD/experiments/phase26/qos.yaml" -o "$2/bag" /tf /tf_static /clock /wildboar_sim/{gnss/fix,gnss/velocity,imu/data,odom,cmd_vel,mission/events} ;;
video)
  exec python3 -m experiments.phase3a.video_recorder --out-mp4 "$2/pov.mp4" --key-dir "$2/frames" --fps "${3:-10}" --key-interval-s "${4:-25}" ;;
preflight)
  exec python3 scripts/phase2/preflight_no_command.py --output "$2/preflight.json" --task-id GZZ3A --bag-entry-x-m 0 --bag-entry-y-m 0 --bag-entry-yaw-rad 0 --expected-recorder-fqn /phase3a_recorder ;;
mission)
  exec python3 -m experiments.phase3a.feedback --mission "$2/mission.json" --events-jsonl "$2/events.jsonl" --expected-sha256 "$3" --expected-recorder-fqn /phase3a_recorder ;;
launch) exec ros2 launch geozigzag_gazebo phase2.launch.py scenario:="$3" output_dir:="$2/world" ros_domain_id:=221 namespace:=wildboar_sim camera_sensors:="${4:-true}" ;;
record)
  if [[ "$GZZ3_CORNERS" == 1 ]]; then
    exec ros2 bag record -s sqlite3 --qos-profile-overrides-path "$PWD/experiments/phase26/qos.yaml" -o "$2/bag" /tf /tf_static /clock /wildboar_sim/{gnss/fix,gnss/velocity,imu/data,odom}
  fi
  exec python3 -m experiments.phase26.session record "$2/bag" ;;
drive)
  limit="${6:-75}"
  if [[ "$GZZ3_CORNERS" == 1 ]]; then limit=220; fi
  exec timeout -s INT "$limit" ros2 run geozigzag_gazebo observation_runner --ros-args -r __ns:=/wildboar_sim -p use_sim_time:=true -p profile_path:="$4" -p scenario_path:="$3" -p mapping_path:="$PWD/ros2/geozigzag_gazebo/config/mappings/simulation.yaml" -p initial_world_yaw_rad:="$5" ;;
*) exit 2 ;;
esac
