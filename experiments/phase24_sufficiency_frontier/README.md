# Sufficiency frontier for row-pattern coverage

This study reuses the causal extraction in Phase 2.3 and the full-data local comparisons in Phase 2.2. The experimental adapters and synthetic planner requests are isolated here. See [PROTOCOL.md](PROTOCOL.md) for the frozen questions, gates and fixture assumptions.

## Reproduce the recording window comparison

Use the repository's survey environment, ROS 2 Humble, SQLite3, NumPy, OpenCV, SciPy, Shapely and Matplotlib. The experiment branch starts at validated develop. The runner resolves and verifies the measured Phase 2.3 source blob by commit. That commit is in the history of consolidated develop and is preserved at the annotated `archive/phase23/minimum-acquisition` tag. Use `git fetch origin tag archive/phase23/minimum-acquisition` if a shallow checkout lacks it. Verify each bag hash against the evidence manifest. From the repository root:

```bash
study=experiments/phase24_sufficiency_frontier
bags=/absolute/path/to/wildboar2/recordings
out=/absolute/path/to/new/artifacts
reference=/absolute/path/to/extracted-phase22-minimum-sensor-archive
for bag in geozigzag_straight_20261210_125000 geozigzag_roundtrip_20261210_125159 geozigzag_roundtrip_20261210_125243; do
  for mode in raw jpeg90 depth; do
    dest="$out/runs/$bag/$mode"
    mkdir -p "$dest"
    /usr/bin/time -v -o "$dest/time.txt" \
      bash "$study/run.sh" "$bags/$bag" "$dest" "$mode" > "$dest/run.log" 2>&1
  done
done
PYTHONPATH="$PWD" MPLBACKEND=Agg /usr/bin/python3 "$study/evaluate.py" "$out" "$reference"
```

The measured runs used one parallel job per bag. The inherited fitter also emitted the wider Phase 2.3 window tables, which are kept as secondary evidence. Only the preregistered cells in `selected.json` contribute to the headline comparison. JPEG is encoded and decoded in memory on the workstation. The direct depth mode maps the image driver to the depth topic and reads both CameraInfo streams. It does not deserialize or index RGB images. The pose and calibration are shared controls. Each selected result retains its exact start and cutoff. No candidate can read the prior full-data reference during fitting.

## Synthetic comparison

After fitting, the comparison transfers signed orientation, spacing and cross-track anchor residuals from each available pattern to separately specified synthetic rectangular fields. The anchor residual is computed at the reference anchor station. There is no modulo-lane relabeling. The planner receives the candidate parameters, outer boundary and confirmed headland, while the independent scorer holds out the nominal crop walls and corridor axes. Coverage is assessed per corridor, and clearance includes connectors and turns. Absolute field dimensions and crop ends are synthetic and are not claims about the recordings.

To regenerate figures without the recordings, extract the evidence archive, provide a checkout of the pinned GeoZigZag application on `PYTHONPATH`, then run `python3 source/evaluate.py . reference` at the extraction root. Planning elapsed times will vary. The archived tables and figures distinguish a pattern comparison from checked synthetic mission coverage. All motions are hypothetical local routes.
