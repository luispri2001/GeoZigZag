# Minimum acquisition for a regular row pattern

The causal RGB-D probe lives in this experiment directory. The same row estimator and planner entry points used by the production pipeline retain their configuration and gates. A separate static/sparse diagnostic fits co-visible near-parallel line families. It exports local pattern evidence only. See [PROTOCOL.md](PROTOCOL.md) for the frozen reference and criteria.

## Reproduce

Use the repository's survey environment with ROS 2 Humble, SQLite3, NumPy, OpenCV, SciPy, Shapely and Matplotlib. Use the three original Phase 2.2 recordings and check the archive manifest before processing. Run from the repository root in an isolated checkout of the measured revision.

```bash
study=experiments/phase23_minimum_acquisition
bags=/absolute/path/to/wildboar2/recordings
out=/absolute/path/to/new/artifacts
reference=/absolute/path/to/extracted-phase22-minimum-sensor-archive
for bag in geozigzag_straight_20261210_125000 geozigzag_roundtrip_20261210_125159 geozigzag_roundtrip_20261210_125243; do
  mkdir -p "$out/$bag"
  /usr/bin/time -v -o "$out/$bag/time.txt" \
    bash "$study/run.sh" "$bags/$bag" "$out/$bag" > "$out/$bag/run.log" 2>&1
done
MPLBACKEND=Agg /usr/bin/python3 "$study/analyze.py" "$out" "$reference"
```

The pose at each paired image is a causal zero-order hold using actual TF and IMU publication and header times. The recorded producer state can precede the window. No GNSS, odometry smoothing, full-run wall model or fitted cross-run alignment enters any final window. The same causal frame evidence may be reused across overlapping windows. `run.sh bag out --windows-only` fits windows from the archived frame evidence without opening the bag; the bag argument still selects an allowlisted case. The evaluation stops when the suffix lacks a requested distance. Reference files are read exclusively by `analyze.py` after reconstruction.

Window timing combines measured per-frame reads, decoding, projection and line fitting with the actual window fit, temporary JSONL handling and planning. It excludes shared metadata indexing and file hashing, which are recorded separately. It is an estimate of replay compute rather than an online or robot benchmark. The archive includes every window and the prefix-equivalence audit.
