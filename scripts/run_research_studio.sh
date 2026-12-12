#!/usr/bin/env bash
# Launch the offline-planning research application from any working directory.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
phase2_root="${GEOZIGZAG_PHASE2_ROOT:-${XDG_DATA_HOME:-$HOME/.local/share}/geozigzag/phase2}"
state_root="${GEOZIGZAG_STATE_ROOT:-$phase2_root/research-release}"
bag_root="${GEOZIGZAG_BAG_ROOT:-$phase2_root/rosbags}"
port="${GEOZIGZAG_PORT:-8788}"

mkdir -p "$state_root/runs" "$state_root/jobs"
cd "$repo_root"
exec "${GEOZIGZAG_PYTHON:-python3}" -u -m geozigzag.web_server \
  --host 127.0.0.1 --port "$port" --no-auto-port \
  --phase2-bag-root "$bag_root" \
  --phase2-runs-dir "$state_root/runs" \
  --phase2-jobs-dir "$state_root/jobs" "$@"
