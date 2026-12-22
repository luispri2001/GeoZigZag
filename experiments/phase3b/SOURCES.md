# Phase 3B.1 — Agronomic and asset sources

Research note for the first realistic maize-field fixture. This is a source inventory and a set of bounded design inputs, not a claim that one cultivar or field is fully characterized. Values below are reported measurements unless explicitly marked as a proposed simulation assumption.

## Regional row spacing and stand density

| Source | Reported evidence | Use and limits |
|---|---|---|
| ITACyL / GENVCE, *Red de ensayos de maíz* (2008), Santa María del Páramo, León, [trial report (PDF)](https://www.itacyl.es/documents/20143/235841/Red_Ensay_Maxz_WEB.pdf/b510eaa9-09b9-69a0-0ba1-c4fa663b9bea?t=1539684630449#page=38) | Trial design: 3 replicates, 12 m² plots (8.0 × 1.5 m), 75 cm row spacing. | Direct regional precedent for a 0.75 m row pitch; it describes a trial layout, not a universal commercial practice. |
| ITACyL / GENVCE, *Maíz en Castilla y León: nuevas variedades*, 2017, [report (PDF)](https://www.itacyl.es/documents/20143/0/ITACYL_Resultados_Maiz_17_V02.pdf/1d1d1439-e06e-f31a-e2a7-57569e33a225#page=27) | Reported harvested stand density across sites/varieties is commonly about 7.2–9.0 plants/m². Examples: Fresno de la Ribera site trial mean 7.76 plants/m²; San Juan de Torres mean 7.67 plants/m²; San Bernardo mean 7.76 plants/m². Plant heights span roughly 2.3–3.3 m in displayed site tables. | Regional field observations support a nominal stand near 7.7–8.0 plants/m². These are end-of-season observed densities, not sowing-rate recommendations; site and variety differ. |

The [2008 trial design, p. 14](https://www.itacyl.es/documents/20143/235841/Red_Ensay_Maxz_WEB.pdf/b510eaa9-09b9-69a0-0ba1-c4fa663b9bea?t=1539684630449#page=14) motivates the León fixture of four 8 m rows at 0.75 m and 90,000 seeds/ha. Ideal in-row pitch is 10,000 / (90,000 × 0.75) = 0.14815 m. The seeded 10% omission probability is synthetic. Flowering uses 0.17 m as an alternative nominal pitch (7.84 slots/m² before omissions). Neither setting guarantees vehicle clearance.

## Plant and leaf geometry by stage

| Source | Reported evidence | Use and limits |
|---|---|---|
| Lacube et al. (2017), “Distinct controls of leaf widening and elongation by light and evaporative demand in maize,” *Plant, Cell & Environment*, [DOI 10.1111/pce.13005](https://doi.org/10.1111/pce.13005), [full text](https://onlinelibrary.wiley.com/doi/full/10.1111/pce.13005) | A panel of 251 hybrids: field leaf 8 maximum width 5.1–9.9 cm; platform 5.6–8.3 cm. Field and platform leaf 8 differed (platform leaves +30% length and −26% width on average). Width and length correlation was weak; environment affected geometry. | Strong evidence to avoid one fixed leaf width/length ratio. The measured ranges apply to leaf 8 in the paper’s experiments, not to all leaves, cultivars, or a Castilla y León stand. |
| WUR research record for Song et al. (1998), “Morphological analysis of leaf growth of maize: responses to temperature and light intensity,” [record/abstract](https://research.wur.nl/en/publications/morphological-analysis-of-leaf-growth-of-maize-responses-to-tempe/) | Growth-chamber treatments used cv. Luna at day/night 13/8, 18/13, 23/18, 28/23 °C and PPFD 104, 185, 277 μmol m⁻² s⁻¹. Leaf appearance, elongation duration, final length and maximum width responded to temperature/light; leaf shape differed for leaves 1–2 versus higher leaves. | Supports stage/leaf-position-dependent shape and environmental variation. Abstract supplies relationships, not a ready-made set of per-stage dimensions. |
| OGTR, *The Biology of Zea mays L. ssp. mays* (Australia, 2016), [technical biology review (PDF)](https://www.ogtr.gov.au/sites/default/files/files/2021-07/the_biology_of_zea_mays_l._ssp_mays_maize_or_corn.pdf) | Describes vegetative development and leaf emergence; by the end of the reviewed later vegetative stage the 16th leaf has started to emerge, and lower leaves may senesce. | Use the V-stage convention for a stage sequence, not as regional cultivar-specific timing. This review does not give leaf dimensions for each stage. |

The V3, V6, V10 and VT presets in maize.py are illustrative morphological hypotheses. Counts include emerging blades, not just collared leaves. Heights, leaf angles, curvature, rank profiles, sizes, woody collision proxies and random variations are synthetic. We chose original procedural geometry to vary these independently and to avoid assuming a license for recovered assets. No model files were copied from the sources below.

## Reusable 3D assets and licensing

- **Existing Summit Agriculture maize models:** preserved in the Phase 3A baseline. Before redistributing or publishing derived model files, record the exact recovered file/source and its license/permission evidence in the experiment manifest. This note does not verify that license.
- **Open 3D Models, “Grains, roots and legumes,” [asset page](https://open3dmodel.org/models/plants-grains-roots-legumes/):** lists maize (*Zea mays*) at flowering and harvest, says models use metres with ground at zero, and explicitly permits commercial use under CC BY 4.0 with attribution. This is a useful openly licensed fallback/reference asset; verify downloaded files and attribution text before bundling.
- **Phenospex, “Maize 3D & RGB scan | Stage V11,” [Sketchfab page](https://sketchfab.com/3d-models/maize-3d-rgb-scan-stage-v11-04a6e6a957c04cb2a4f969a1c68e02cc):** scanned V11 specimen, useful as a stage-specific visual reference. The search result did not expose a clear reuse license; do not assume downloadable means reusable.
- Commercial examples (Maxtree, 3DGardenPlants) advertise maize assets but require checking their current individual license terms. They are not recommended as assumed-free research assets.

## Reproducibility and interpretation

1. Keep measured regional trial facts, external morphology measurements, model-source facts, and synthetic choices in separate manifest fields.
2. Record cultivar/source model, file hash, source URL, license evidence, scale transform, row pitch, within-row spacing, plant count, stage, and random seed for each generated field.
3. Keep the 0.75 m × 0.17 m nominal grid as a proposed baseline until robot-clearance compatibility is checked. Preserve original GeoZigZag worlds separately as stress scenarios.
4. No field acquisition or physical-robot measurement is represented by this source note.
