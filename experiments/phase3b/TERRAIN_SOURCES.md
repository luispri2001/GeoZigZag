# Phase 3B.2 — Terrain geometry and elevation sources

This note separates published field-treatment dimensions, national elevation products, simulator capabilities, and proposed synthetic terrain parameters. Ridge–furrow trials below are mainly rain-harvesting systems from semi-arid China; they establish physically used dimensions, not local Castilla y León prevalence. Use them as bounded design evidence rather than claiming they describe a particular Spanish parcel.

## Published maize ridge and furrow dimensions

| Source | Published design / evidence | Relevance and limitation |
|---|---|---|
| Li et al. (2019), “Incorporation of Manure into Ridge and Furrow Planting System Boosts Yields of Maize by Optimizing Soil Moisture and Improving Photosynthesis,” *Agronomy* 9(12), 865, [DOI](https://doi.org/10.3390/agronomy9120865), [article](https://www.mdpi.com/2073-4395/9/12/865) | Two alternating ridge forms: wide ridge 70 cm wide × 10 cm high and narrow ridge 40 cm wide × 20 cm high. Maize rows were in furrows; average row spacing 55 cm, plant spacing 30 cm. | Direct measured/constructed crop-system dimensions and an example of nonuniform cross-section. It is a water-harvesting system in a different climate and crop-management regime, not a local Spanish template. |
| Li et al. (2017), “Effects of Ridge-Furrow System Combined with Different Degradable Mulching Materials on Soil Water Conservation and Crop Production in Semi-Humid Areas of China,” [article](https://pmc.ncbi.nlm.nih.gov/articles/PMC5671591/) | Equal ridge/furrow widths of 60 cm, ridge height 15 cm; maize row spacing 60 cm and plant spacing 30 cm. | Gives another field-built profile and supports 10–15 cm as a trial-scale ridge-height range. Mulch/rain-harvesting treatments strongly affect surface and should not be copied into an unmulched baseline. |
| Zhang et al. (2016), “Alternate or equal ridge–furrow pattern: Which is better for maize production in the rain-fed semi-arid Loess Plateau of China?”, *Field Crops Research*, [article](https://www.sciencedirect.com/science/article/pii/S0378429016300508) | Field treatments include equal 55 cm ridge widths and alternating 70 cm / 40 cm ridge widths. | Confirms multiple experimentally used ridge pitches/forms; not a claim that one shape is agronomically optimal in Castilla y León. |
| WUR, *Water management for rainfed maize* (technical dissertation/report), [PDF](https://edepot.wur.nl/302752) | Describes ridge–furrow spacing from ≤1 m to 2 m and ridge height from 0.1 to 0.4 m; notes a 1% furrow grade as a drainage gradient in the cited practice. | Broad agronomic range and a modest grade reference. It is a synthesis, not a direct survey of local fields. The 1% value must not be presented as a measured field slope for our site. |

The field designs above report ridge width/height and row spacing, but do **not** provide a universal flank profile or a transferable microrelief spectrum. A ridge flank slope calculated from height and half-width is only valid if a triangular cross-section is explicitly assumed; no such slope is a measured value in the cited sources.

## PNOA elevation products and their scale limits

- IGN/CNIG’s PNOA download catalogue lists **MDT02** (second coverage, 2015–present, coverage incomplete) at 2 m grid spacing, with ETRS89/UTM and orthometric heights in mainland Spain; **MDT05** is the first-coverage 5 m product. See [PNOA products for download](https://pnoa.ign.es/web/portal/pnoa-lidar/productos-a-descarga).
- The same catalogue describes **MDT 0.5 m, third coverage (2022–2025)** as a terrain model interpolated from classified ground returns, delivered as COG; coverage and quality must be checked for the chosen location. The catalogue separately lists MDS (surface) products; use **MDT**, not MDS, for ground relief. Source: [IGN/CNIG catalogue](https://pnoa.ign.es/web/portal/pnoa-lidar/productos-a-descarga).
- ITACyL’s regional [altimetry data page](https://www2.itacyl.es/web/guest/agro-y-geo-tecnologia/descarga-datos-geograficos/datos-altimetricos) describes historical PNOA LiDAR acquisition in Castilla y León (2009–2010; 0.5 points/m²). This historic density is not equivalent to current second/third-coverage density.

**Resolution implication:** a 2 m MDT cannot resolve 0.75 m row pitch or 10–15 cm crop ridges. A 0.5 m MDT has only about 1.5 cells per 0.75 m row pitch and is still too coarse to reconstruct row-scale cross-sections faithfully. PNOA MDT is appropriate for site-scale ground trend, broad grade and terrain context; synthesize crop ridges separately at higher resolution. Do not claim that a ridge mesh was “reconstructed from PNOA.” Also record CRS, vertical datum, source coverage/date, tile IDs and interpolation/resampling. Orthometric heights require a documented vertical conversion if combined with ellipsoidal GNSS heights.

## Gazebo Classic 11 terrain support

Gazebo Classic’s official [DEM tutorial](https://classic.gazebosim.org/tutorials?cat=build_world&tut=dem) loads DEM files via an SDF `<heightmap>` element. Its documented `<size>` specifies world dimensions in metres (including vertical range); `<pos>` can offset the terrain so its minimum elevation rests at world z=0. The sample includes both collision and visual heightmap geometry. Treat the SDF/Classic 11 heightmap as a plausible efficient representation for broad terrain; verify collision contact against the installed Gazebo 11 build before relying on it for narrow ridges. A visual-only relief texture is not collision evidence.

The classic tutorial demonstrates scaling and placement but is not a guarantee of correct georeferencing, lossless DEM import, or adequate collision resolution for sub-metre relief. For a test patch, preserve source raster cell size and dimensions, capture a mesh/heightmap metadata manifest, and compare several known raster cells with Gazebo world coordinates and ray/contact results. Avoid silently normalizing the elevation range, as that changes grade.

## Proposed first synthetic terrain (assumptions, for controlled testing)

This baseline is deliberately a simplified test profile, not a reconstruction of a named field:

| Parameter | Proposed value | Basis / status |
|---|---:|---|
| Row / ridge pitch | 0.75 m | Matches ITACyL maize trial row spacing in the Phase 3B.1 source note; local field evidence for ridged maize is not established. |
| Crest-to-furrow relief | 0.10 m | Lower end of published field-built maize ridge heights (10–15 cm and 10–20 cm cited above). The interpretation as crest-to-furrow height is a simulator parameter. |
| Cross-row profile | Smooth periodic cosine, one crest per 0.75 m pitch, crest aligned to crop row; trough at half-pitch | Explicit procedural assumption chosen to avoid sharp mesh corners. Not a measured source profile. |
| Maximum cross-row flank grade | about 42% (22.8°) | Derived from cosine derivative: for relief H=0.10 m and wavelength P=0.75 m, max slope = πH/P ≈ 0.419. This is a geometric consequence, not literature-measured slope. |
| Along-row grade | 0% nominal; separate 1% sensitivity case | Flat baseline isolates cross-row relief. The 1% sensitivity case is based on the cited WUR drainage-gradient description and is not claimed as local field slope. |
| Small irregularity | zero in nominal case; later sensitivity layer with a stated seed and amplitude bounded below relief amplitude | No retrieved source provides a local microtopography spectrum; therefore no specific random amplitude is represented as measured. |

Before interpreting traversability, test contact and collision behavior for: (a) the 0.10 m cosine profile, (b) flat ground, and (c) a higher 0.15 m profile as a sensitivity derived from the published treatment range. Record wheel/footprint dimensions, collision geometry, contact parameters, map resolution and controller settings. Any terrain that exceeds the robot safety envelope must remain a labelled stress case rather than redefining the nominal field.

## Evidence discipline

Keep PNOA-derived broad terrain and generated row-scale relief in separate layers. Mark outputs as measured source data, derived numeric transforms, or synthetic assumptions. Retain original GeoZigZag worlds as stress scenarios. This note contains no new Gazebo run, robot measurement, or parcel-specific terrain observation.
