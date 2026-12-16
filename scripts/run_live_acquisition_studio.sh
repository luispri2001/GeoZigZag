#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
fi

export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export GEOZIGZAG_LIVE_ACQUISITION=1
export PYTHONPATH="${REPO_ROOT}:${PYTHONPATH:-}"

PORT="${GEOZIGZAG_PORT:-8792}"
if [[ $# -gt 0 && "$1" =~ ^[0-9]+$ ]]; then
  PORT="$1"
  shift
fi

exec python3 -u -m geozigzag.web_server \
  --host 127.0.0.1 \
  --port "$PORT" \
  --no-auto-port \
  --enable-live-acquisition \
  "$@"
