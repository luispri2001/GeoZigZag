#!/bin/bash
# Offline, from repository root. Never writes to the input directory.
set -eo pipefail
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export GEOZIGZAG_SEGMENTATION_MODE=height_band GEOZIGZAG_MAX_SEGMENTATION_POINTS=4000 MPLBACKEND=Agg
source /opt/ros/humble/setup.bash
bag=$(realpath -e "$1")
out=$(realpath -m "$2")
case "$out/" in "$bag/"*) exit 2 ;; esac
mkdir "$out"
mkdir "$out/survey"
python3 -m experiments.phase26.session inspect "$bag" > "$out/survey.json"
python3 -m experiments.phase26.replay "$bag" "$out/survey/frames.jsonl"
python3 -m experiments.phase26.compare "$out/survey"
