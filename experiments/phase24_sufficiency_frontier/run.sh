#!/usr/bin/env bash
set -eo pipefail
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000
cd "$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
exec /usr/bin/python3 experiments/phase24_sufficiency_frontier/combine.py "$@"
