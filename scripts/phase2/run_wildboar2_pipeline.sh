#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
config_path="$repo_root/configs/phase2_wildboar2_survey.json"
local_bag_root="${GEOZIGZAG_WILDBOAR_BAG_ROOT:-${XDG_DATA_HOME:-$HOME/.local/share}/geozigzag/phase2/rosbags/wildboar2}"
jetson_host="${GEOZIGZAG_JETSON_HOST:-jetson@192.168.2.1}"

pass_args=()
from_jetson=""
idx=0
args=("$@")
while [[ $idx -lt ${#args[@]} ]]; do
  arg="${args[$idx]}"
  if [[ "$arg" == "--config" && $((idx + 1)) -lt ${#args[@]} ]]; then
    config_path="${args[$((idx + 1))]}"
    idx=$((idx + 2))
    continue
  elif [[ "$arg" == --config=* ]]; then
    config_path="${arg#--config=}"
    idx=$((idx + 1))
    continue
  elif [[ "$arg" == "--from-jetson" && $((idx + 1)) -lt ${#args[@]} ]]; then
    from_jetson="${args[$((idx + 1))]}"
    idx=$((idx + 2))
    continue
  elif [[ "$arg" == --from-jetson=* ]]; then
    from_jetson="${arg#--from-jetson=}"
    idx=$((idx + 1))
    continue
  fi
  pass_args+=("$arg")
  idx=$((idx + 1))
done

if [[ ! -f "$config_path" ]]; then
  echo "Configuration file does not exist: $config_path" >&2
  exit 2
fi

if [[ -n "$from_jetson" ]]; then
  bag_name="$(basename "${from_jetson%/}")"
  dest_dir="$local_bag_root/$bag_name"
  if [[ -e "$dest_dir" ]]; then
    echo "Refusing to overwrite existing local rosbag directory: $dest_dir" >&2
    exit 2
  fi
  mkdir -p "$local_bag_root"
  remote_kb="$(ssh -o BatchMode=yes "$jetson_host" "du -sk $(printf '%q' "$from_jetson") | cut -f1")"
  local_avail_kb="$(df -Pk "$local_bag_root" | awk 'NR==2 {print $4}')"
  required_kb=$((remote_kb + 2097152))
  if [[ "$local_avail_kb" -lt "$required_kb" ]]; then
    echo "Insufficient local disk space for rosbag copy: need ${required_kb} KiB (incl. 2 GiB margin), available ${local_avail_kb} KiB." >&2
    exit 2
  fi
  echo "[wildboar2] Copying read-only rosbag (${remote_kb} KiB) from $jetson_host:$from_jetson -> $dest_dir" >&2
  scp -r -p "$jetson_host:$from_jetson" "$dest_dir"
  find "$dest_dir" -type f -exec chmod 444 {} + || true
  pass_args+=(--bag "$dest_dir")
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
exec python3 -m geozigzag.phase2_pipeline --config "$config_path" "${pass_args[@]}"
