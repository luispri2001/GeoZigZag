# Historical acquisition inventory

The CSV is an index of discovered local evidence. It contains one row per
identified run, bag or derived study archive. It is not a count of independent
field realizations. All records have already been exposed to development or
historical evaluation. None is designated a fresh independent test set.
A future validation needs new fields and seeds fixed before examining outcomes.

## Interpretation

Phase 2 rows include nine Wildboar 2 recordings, three older disk bags with
unverified GeoZigZag lineage, and 62 GZP2 study or support directories including Phases 2.1, 2.3,
2.4 and 2.5. Physical recordings lack independently surveyed crop geometry in
the available evidence. Their use is limited to timing, descriptive replay and
historical comparisons. The older bags are explicitly unclassified. The
Phase 2.6–2.9 reports and protocols are under `experiments/phase26` through
`experiments/phase29`. Those reports describe additional simulated studies
whose source bags are distributed separately. Their raw archive location was
not established by this index. Their historical results cannot be treated as
new validation data.

Phase 3A continuous runs contain ROS bag metadata, independent simulated poses
and contacts, boundary fixes, trajectory metrics and replay candidates. Their
view counts are unknown under the later NPZ contract. Phase 3B end-to-end runs
contain per-view NPZ evidence where available, decisions and scene truth.
Standalone probes and terrain studies are auxiliary rows. The auxiliary
index covers recognized probe, soil, survey, track and scaling contracts.
Render assets, galleries and derived reports are supporting material
rather than independent acquisitions. Phase 3C and 3D runs retain failures
and reused scenes. The consolidation includes 39 attempts and 10 stationary
anchors. Frozen-source runs reuse the original survey and are not new
observations. Operator edits are flagged.

The inventory reads only the first NPZ member names to identify the format,
and counts files without decompressing them. RGB/depth flags indicate
presence of members or matching bag topics with messages. They do not prove
synchronization, calibration or valid depth. Bag topic matching is heuristic,
and false means no matching topic in metadata. View poses are local sensor
records; the separate world CSV is simulation truth. A missing field is
unknown or unavailable under the discovered schema. A world digest is copied
from the truth sidecar when present, without rehashing the world. Scenario,
seed and world digests identify shared realizations for grouping. Exact code
revisions are reported only when recorded in result.json. The historical
Phase 3C and frozen Phase 3D baseline is identified in
`experiments/phase3d/NEON_6404b88.md` as ee2bcac. The 16 historical 3D rows retain this baseline tag. Some older
attempts lack a commit field and remain unknown in the CSV.

Sensor configuration paths point to capture manifests or spawn files where
available. Inspect the associated simulation launch, scene and recording
metadata for full sensor settings. Source paths and available mission and
decision paths are recorded without copying private raw recordings into Git.
The archive is mutable outside this repository. Preserve an external checksum
manifest for raw data before further studies. Existing diagnostic views from
a single field, repeated runs, synthetic perturbations and GPS goals are
correlated and cannot be counted as independent samples.

## Reproduction

From the repository root with PyYAML available, choose a new output file.

```bash
python3 -m experiments.phase4a.inventory --output /tmp/phase4a-inventory-new.csv
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q experiments/phase4a/test_inventory.py
```

The default roots are the mounted 2 TB disk and the private Phase 2 archive.
Use `--disk` and `--private` to point to equivalent copies. The script
refuses to overwrite the output. The absolute paths in historical
`result.json` files must remain available for automatic sidecar lookup.
