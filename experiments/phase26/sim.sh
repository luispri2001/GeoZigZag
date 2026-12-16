#!/bin/bash
# Invoke with env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin bash ...
set -eo pipefail
if [[ "${GZZ_SIM_CLEAN:-}" != yes ]]; then
  exec env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin GZZ_SIM_CLEAN=yes bash "$0" "$@"
fi
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 LANG=C.UTF-8
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source "$HOME/easynav_sim_ws/install/share/wildboar_description/local_setup.bash"
sim_install="${GZZ_SIM_INSTALL:-/tmp/gzzbuild/install}"
source "$sim_install/local_setup.bash"
export GAZEBO_MASTER_URI=http://127.0.0.1:11566 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI= LIBGL_ALWAYS_SOFTWARE=1
export AMENT_PREFIX_PATH="$HOME/easynav_sim_ws/install:$sim_install/geozigzag_gazebo:/opt/ros/humble"
export ROS_LOG_DIR="$2/log"
mkdir -p "$ROS_LOG_DIR"
case "$1" in
launch)
  display_runner=(xvfb-run -a)
  if [[ -n "${DISPLAY:-}" ]]; then display_runner=(); fi
  exec "${display_runner[@]}" ros2 launch geozigzag_gazebo phase2.launch.py scenario:="$3" output_dir:="$2/world" ros_domain_id:=221 namespace:=wildboar_sim ;;
drive)
  found=false
  for attempt in 1 2 3 4 5; do
    if ros2 topic list --no-daemon | grep -Fx /wildboar_sim/odom; then found=true; break; fi
    sleep 1
  done
  if [[ "$found" != true ]]; then echo "Missing isolated simulation odometry" >&2; exit 1; fi
  exec timeout -s INT 65 ros2 run geozigzag_gazebo observation_runner --ros-args -r __ns:=/wildboar_sim -p use_sim_time:=true -p profile_path:="$4" -p scenario_path:="$3" -p mapping_path:="$PWD/ros2/geozigzag_gazebo/config/mappings/simulation.yaml" -p initial_world_yaw_rad:="$5" ;;
record) exec python3 -m experiments.phase26.session record "$2/bag" "${@:4}" ;;
topics) exec ros2 topic list -t --no-daemon ;;
esac
