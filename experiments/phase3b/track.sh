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
launch)
  exec ros2 launch "$PWD/ros2/geozigzag_gazebo/launch/phase2.launch.py" scenario:="${GZZ3B_SPAWN:-$PWD/experiments/phase3b/configs/track.yaml}" output_dir:="$2/world" ros_domain_id:=221 namespace:=wildboar_sim camera_sensors:=true ;;
video)
  exec python3 -m experiments.phase3a.video_recorder --out-mp4 "$2/pov.mp4" --key-dir "$2/frames" --fps 10 --key-interval-s 8 ;;
active)
  exec python3 -m experiments.phase3b.active "$2/survey" ;;
drive)
  exec python3 -m experiments.phase3b.terrain_drive "$PWD/experiments/phase3b/configs/track.yaml" "$2/drive" ;;
esac
