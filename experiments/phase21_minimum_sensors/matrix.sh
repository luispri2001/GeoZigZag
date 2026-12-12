#!/usr/bin/env bash
set -euo pipefail
out="${1:?Artifact directory required}"
root="${GEOZIGZAG_BAG_ROOT:-/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2}"
here="$(cd "$(dirname "$0")" && pwd)"
shift
if [[ $# == 0 ]]; then
    set -- no-rgb-stock depth-direct no-gnss no-wheel no-zed no-ekf zed-only
fi
for variant in "$@"; do
    for name in geozigzag_straight_20261210_125000 geozigzag_roundtrip_20261210_125159 geozigzag_roundtrip_20261210_125243; do
        printf '%s\0' "$root/$name" "$out/runs/$name/$variant" "$variant"
    done
done | xargs -0 -r -n3 -P "${JOBS:-1}" bash "$here/run.sh"
