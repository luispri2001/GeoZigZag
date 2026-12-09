#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
config_path="$repo_root/configs/phase2_nominal_mvp.json"
args=("$@")
for ((index = 0; index < ${#args[@]}; index++)); do
  if [[ "${args[index]}" == "--config" && $((index + 1)) -lt ${#args[@]} ]]; then
    config_path="${args[index + 1]}"
    break
  fi
  if [[ "${args[index]}" == --config=* ]]; then
    config_path="${args[index]#--config=}"
    break
  fi
done

if [[ ! -f "$config_path" ]]; then
  echo "Configuration file does not exist: $config_path" >&2
  exit 2
fi

COLCON_TRACE="${COLCON_TRACE:-}"
mapfile -t ros_setup_files < <(
  python3 - "$config_path" <<'PY'
import json
import sys
from pathlib import Path
config = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
for item in config.get("ros", {}).get("setup_files", []):
    print(item)
PY
)

for setup_file in "${ros_setup_files[@]}"; do
  if [[ ! -f "$setup_file" ]]; then
    echo "Configured ROS setup file does not exist: $setup_file" >&2
    exit 2
  fi
  set +u
  source "$setup_file"
  set -u
done

export PYTHONPATH="$repo_root${PYTHONPATH:+:$PYTHONPATH}"
cd "$repo_root"
exec python3 -m geozigzag.phase2_pipeline "${args[@]}"
