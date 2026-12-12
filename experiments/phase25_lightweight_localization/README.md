# Lightweight localization study

This study starts from consolidated develop `687b91962eccc4f9d3c407bfe0f58c58c8689a55`. The two reference runs are the archived full-data Phase 2.1 baseline and Phase 2.2 no-wheel case. The latter is reused without repeating previous acquisition experiments. Proposed transforms, bag adapters and preflight checks live only in this directory. The production pipeline, confidence rules and coverage planner are unchanged.

Use ROS 2 Humble with the project survey requirements, SQLite3 and the recorded UBlox message types. From the repository root, use the three immutable source bags and new evidence directories:

```bash
study=experiments/phase25_lightweight_localization
bags=/absolute/path/to/wildboar2/recordings
out=/absolute/path/to/new/artifacts
full=/absolute/path/to/full-data-acquisition-archive
sensor=/absolute/path/to/minimum-sensors-archive
for bag in geozigzag_straight_20261210_125000 geozigzag_roundtrip_20261210_125159 geozigzag_roundtrip_20261210_125243; do
  for variant in tf-stock tf-bridge zed-ground rtk-imu; do
    mkdir -p "$out/runs/$bag"
    dest="$out/runs/$bag/$variant"
    if [[ "$variant" = rtk-imu ]]; then
      /usr/bin/time -v -o "$out/runs/$bag/rtk-imu-time.txt" \
        bash "$study/run.sh" "$bags/$bag" "$dest" "$variant"
    else
      bash "$study/run.sh" "$bags/$bag" "$dest" "$variant"
    fi
  done
done
MPLBACKEND=Agg /usr/bin/python3 "$study/compare.py" "$out" "$full" "$sensor"
```

The measured runs used parallel jobs by bag. See [PROTOCOL.md](PROTOCOL.md) for study scope and acceptance. The stock failure is expected and recorded. The bridge creates an experimental topic from recorded TF only. The grounded ZED path queries the recorded ZED stream explicitly and combines it with depth and static extrinsics from a pose-pruned copy. Its one-time native-frame leveling estimates a local ground reference, not ground slope away from the calibration patch. The RTK/IMU path logs a position-only track and tests whether heading and pose synchronization are observable. It publishes no replacement stream when its preflight fails. No future EKF or external pose source is used as a fallback.

The comparison CSV and figures can be rebuilt from the archive without any bag. Extract the ZIP and use `MPLBACKEND=Agg python3 source/phase25_lightweight_localization/compare.py . references/full references/no-wheel`. The archive contains the measured source code, deployed-configuration evidence summary, all comparisons, pose diagnostics, timing, planning outputs and checksums for the originals.
