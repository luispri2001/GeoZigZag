# Offline acquisition evaluation

See [PROTOCOL.md](PROTOCOL.md) for the frozen reference, selection policy and decision criteria. Use a dedicated checkout from the experiment branch. No ROS graph or bag playback is needed. The runner sources ROS 2 Humble, uses the Python interpreter selected by `GEOZIGZAG_PYTHON` (default `/usr/bin/python3`), and fixes BLAS and OMP to one thread. Use the same ROS message packages as the original bags, including the recorded UBlox types. Python needs the application and survey requirements, plus the packages imported by the scripts.

From the repository root:

```bash
experiment=/absolute/path/to/experiment-artifacts
scripts=experiments/phase21_sensor_acquisition
bash "$scripts/matrix.sh" "$experiment" original
JOBS=4 bash "$scripts/matrix.sh" "$experiment"
python3 "$scripts/analyze.py" "$experiment"
```

Set `GEOZIGZAG_BAG_ROOT` to the external directory with the six unmodified Dec 10 recordings. The defaults select the existing GeoZigZag field recordings. The matrix treats an existing run directory as reserved. If a replay fails, preserve that directory as failure evidence and rerun into a fresh output directory. With adequate disk space, the runner will create temporary derived SQLite recordings under each run then remove the derived copy after replay. It retains pipeline outputs, timing, input counters and logs. Output data belongs outside the source tree.

For a single configuration, run `bash "$scripts/run.sh" "$bag" "$output" "$variant"`. Examples are `hz7.5`, `jpeg80`, `png`, `m0.25+yaw5`, and `depth-only`. Combine tokens with plus signs only after independent screening. JPEG and PNG envelopes are experiment-specific and cannot be consumed without the opt-in decoder. The command records invoked CLI arguments and disables physical execution through the unchanged survey configuration.

Analyze completed outputs with `analyze.py`. The output contains CDR and SQLite sizes, codec benchmarks, GNU time statistics, geometry and route comparisons, safety decisions, and the Pareto set restricted to variants passing all six recordings. The plotted overlays use plan coordinates in the common ENU origin for the primary cases. The negative control matrix uses the automatic decision, independent of any experimental route proposal.
