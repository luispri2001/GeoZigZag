#!/usr/bin/env bash
set -euo pipefail
out="${1:?Artifact directory required}"
jobs="${JOBS:-1}"
bags="${GEOZIGZAG_BAG_ROOT:-/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2}"
here="$(cd "$(dirname "$0")" && pwd)"
shift
if [[ $# == 0 ]]; then
    set -- hz10 hz7.5 hz5 hz2 hz1 jpeg90 jpeg80 jpeg70 png m0.10 m0.15 m0.25 m0.50 m0.25+yaw5 depth-only
fi
for variant in "$@"; do
    for bag in "$bags"/geozigzag_{straight,roundtrip,static,full}_20261210_*; do
        run="$out/runs/${bag##*/}/$variant"
        if [[ ! -e "$run" ]]; then
            printf '%s\0' "$bag" "$run" "$variant"
        fi
    done
done | xargs -0 -r -n3 -P "$jobs" bash "$here/run.sh"
