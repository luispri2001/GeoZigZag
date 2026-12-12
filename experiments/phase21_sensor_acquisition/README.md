# Offline acquisition evaluation

See [PROTOCOL.md](PROTOCOL.md) for the frozen reference, selection policy and decision criteria. Use a dedicated checkout at the measured revision `ee5c988e39465b0504d08eb63b40055310f10aa0` for direct comparison with the archived replays. No ROS graph or bag playback is needed. The runner sources ROS 2 Humble, uses the Python interpreter selected by `GEOZIGZAG_PYTHON` (default `/usr/bin/python3`), and fixes BLAS and OMP to one thread. Use the same ROS message packages as the original bags, including the recorded UBlox types. Python needs the application and survey requirements, plus the packages imported by the scripts.

From the repository root:

```bash
experiment=/absolute/path/to/experiment-artifacts
scripts=experiments/phase21_sensor_acquisition
bash "$scripts/matrix.sh" "$experiment" original
JOBS=4 bash "$scripts/matrix.sh" "$experiment"
JOBS=2 bash "$scripts/matrix.sh" "$experiment" jpeg70+png
MPLBACKEND=Agg python3 "$scripts/analyze.py" "$experiment" \
  --overlay jpeg90 png m0.25+yaw5 depth-only
python3 "$scripts/report_tables.py" "$experiment" > "$experiment/NUMERICAL_TABLES.md"
```

Set `GEOZIGZAG_BAG_ROOT` to the external directory with the six unmodified Dec 10 recordings. The defaults select the existing GeoZigZag field recordings. Ensure the bag directory contains exactly the six matching recordings listed in the bundle’s `source_checksums.json`. Check the DB3 and metadata hashes before replay. The matrix treats an existing run directory as reserved. If a replay fails, preserve that directory as failure evidence and rerun into a fresh output directory. With adequate disk space, the runner will create temporary derived SQLite recordings under each run then remove the derived copy after replay. It retains pipeline outputs, timing, input counters and logs. Output data belongs outside the source tree.

For a single configuration, run `bash "$scripts/run.sh" "$bag" "$output" "$variant"`. Examples are `hz7.5`, `jpeg80`, `png`, `m0.25+yaw5`, and `depth-only`. Combine tokens with plus signs only after independent screening. JPEG and PNG envelopes are experiment-specific and cannot be consumed without the opt-in decoder. The command records invoked CLI arguments and disables physical execution through the unchanged survey configuration.

Analyze completed outputs with `analyze.py`. The output contains CDR and SQLite sizes, codec benchmarks, GNU time statistics, geometry and route comparisons, safety decisions, and the Pareto set restricted to variants passing all six recordings. The plotted overlays use plan coordinates in the common ENU origin for the primary cases. The negative control matrix uses the automatic decision, independent of any experimental route proposal.

## Closed experiment

`GZP2-P21-SENSOR-ACQUISITION-20261212` contains 102 completed replays, a preserved JPEG pilot and a repeat of the Full 1 false acceptance. The full-data reference is `2052e9dcb69011a4ede2410ccc43e9e3148e0be6`. The two ZIPs contain no recordings. The archived results include unsuccessful configurations. The `0.25 m OR 5°` selection produced an offline automatic plan on the designated Full 1 negative control twice, with the same geometry and mission. It fails the comparative acceptance criterion. JPEG Q90 with Float32 depth at the original cadence is the candidate for future robot validation.

- [Technical report](https://docs.google.com/document/d/1tVjOB40GvzqnZ9pv2KbqkeVRFxNH-_Ry/edit)
- [Primary evidence bundle](https://drive.google.com/file/d/1YUboZd6aeaLjNdljg5GrYBbvMDi7lXYP/view) and [supplemental analysis inputs](https://drive.google.com/file/d/1E9WluAP5FxSn5ZYqVpugO9IsHhZrprxu/view)
- [Scientific evidence index](https://docs.google.com/document/d/1ssYlssZCQNDPSVHNaHbJDqixqUv3rIZO/edit)

### Rebuild tables and figures from archived outputs

Extract both ZIPs into the same empty directory. The supplement adds parameter summaries and experimental mission JSONs used by the comparison exporter. The original bundle and its manifest remain frozen. Use the analysis environment pinned in `environment.txt`. From the extraction directory:

```bash
MPLBACKEND=Agg python3 source/analyze.py "$PWD" \
  --overlay jpeg90 png m0.25+yaw5 depth-only
python3 source/report_tables.py "$PWD" > NUMERICAL_TABLES.md
```

This procedure regenerated all four figures, the comparison CSV and JSON, the Pareto data and the numerical tables byte for byte in the recorded analysis environment. For a future replay of the Full 1 result, run `run.sh` with the checksum-matched `geozigzag_full_20261210_125506` directory, a fresh output directory and variant `m0.25+yaw5`. Compare the automatic decision, localization source, `field_geometry.json` and `mission_candidate.json` to the saved repeat.

### Future research

1. Decouple RANSAC seeds from the retained RGB message indices so frame selection and changes in sampling sequence can be studied separately.
2. Investigate geometric sensitivity to depth quantization, including height mask boundaries, wall association, endpoint support and localization arbitration.
3. Identify the minimum sensor information required to estimate agricultural row geometry and report which parameters remain unobservable.
4. Compare single RGB images, single RGB-D captures, stationary observations and progressively longer partial surveys against full-data references and independent field observations.
5. Define confidence criteria for sparse observations that distinguish direct support from inferred structure and can still reject false geometric acceptance.
6. Validate JPEG Q90 with Float32 depth at the original cadence on the physical robot under operator authorization. Measure recorder and decoder load, frame drops, storage, and the resulting geometric evidence.
7. Test the independence of height-based reconstruction from RGB pixel content. The neutral-pixel replay preserved RGB headers and calibration, so pixel independence and removing the RGB stream need separate validation.
