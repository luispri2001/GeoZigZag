#!/usr/bin/env bash
set -eo pipefail
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd "$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
export PYTHONPATH="$PWD:$PWD/experiments/phase21_sensor_acquisition:${PYTHONPATH:-}"
export MPLBACKEND=Agg
exec "${GEOZIGZAG_PYTHON:-/usr/bin/python3}" experiments/phase21_sensor_acquisition/evaluate.py "$@"
