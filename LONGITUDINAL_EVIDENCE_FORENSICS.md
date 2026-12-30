# OB-R1 · Where archived evidence disappeared

All 24 histories were decoded again. Counts below describe archived simulated
depth samples. The NPZ masks contain 20,290,880 sampled pixels and 10,471,313
valid XYZ returns. Of these 10,460,256 pass the positive forward and horizontal
15 m checks. A rejected or absent return never becomes soil. These are counts
after acquisition stride, not the original full-resolution camera stream.

The evaluator projects first and last stem abscissae at the nominal row offset
into the fixed survey basis after blind inference. For each of 87 final rows,
each view and each direction it inspects a strip from 0.30 to 2.35 m past the
label, within 0.25 m of the associated row. This is a retrospective measurement
window. It never enters the estimator. Coordinates and a 10 cm bin mask are in
[funnel.csv](experiments/phase4b1b/funnel.csv). An empty bin is unknown.
The last bin is 5 cm. The 174 summaries in [rows.csv](experiments/phase4b1b/rows.csv)
include perspective counts, maxima, lateral occupancy, observed and unknown
bins. Density is sampled occupancy, not an independent sample count.

| Sequential filter | Far returns | Far rows with any | Near returns | Near rows with any |
|---|---:|---:|---:|---:|
| Height-compatible, broad band | 343 | 59 | 2,394,115 | 87 |
| Forward and radial range | 319 | 57 | 2,394,115 | 87 |
| Local plane | 316 | 57 | 2,394,115 | 87 |
| ±0.12 m corridor | 159 | 50 | 1,126,080 | 87 |
| Angular erosion | 3 | 3 | 1,125,896 | 87 |
| Exclude crop-occupied bins | 3 | 3 | 1,121,054 | 87 |
| Axial incidence | 3 | 3 | 530,109 | 87 |
| Inside the original selected soil band | 0 | 0 | 423,946 | 79 |

The final stage counts in-window points belonging to the band chosen by the
original model. It is not a count of verified endings. At the near end 191
bands existed across all views and rows. Only 14 on 13 rows passed confirmation
geometry before novelty weighting. Zero far bands existed. In the recovered
estimator 10 near rows retain some matched soil, none reaches the diversity
gate. Every prefix remains unqualified for a complete row-level mission.

![Evidence funnel and error distributions](experiments/phase4b1b/funnel.png)

## Attribution, with overlapping mechanisms

* **A, acquisition.** In 28/87 far evaluation corridors no height-compatible
  return was recorded. Median longitudinal occupancy was one of 21 cells,
  maximum seven, even after pooling views. Missing samples cannot distinguish
  optical occlusion, stride, range and unmeasured physical ground. The archive
  alone does not identify a physical cause for each missing pixel.
* **B, geometry.** In 26/87 rows no accepted low-band return was within
  0.25 m of the true far stem. The longest-segment split also removes real
  continuation in D06. No original unstrided point cloud is synthesized.
* **C, adapter.** The angular rule removes 156/159 remaining far soil samples.
  At zero lateral displacement the two 0.007 rad scales consume the full
  0.18 m allowance at 9.09 m. This is an assumed uncertainty guard.
  Overall 340/343 (99.13%) broad-band far returns disappear before the
  likelihood. Of 302,700 low-band crop returns, 292,837 survive the two-per-bin
  rule. Dropping 9,863 (3.26%) disproportionately affects extremal samples.
* **D, continuity.** Even before erosion, the largest connected far strip in
  any one view is 0.284 m, median best span 0.0075 m, using at most 0.35 m
  between samples. Zero of 87 reaches 0.90 m. Removing angular protection
  alone cannot produce a single valid far witness. The near median best
  raw span is 2.030 m and after filtering 1.328 m.
* **E, likelihood.** Median absolute far support error across all 87 rows
  rises from 0.178 m raw to 0.324 m after density selection to 2.438 m after
  the per-view 95th percentile. Foreground density governs this order statistic.
  A positive crop likelihood alone cannot bound the unseen continuation.
* **F, prior.** The same observations were replayed with reference spans
  35, 70 and 140 m, holding the physical grid and all likelihoods fixed.
  Far median tail masses were 0.340, 0.583 and 0.764. Finite far medians
  numbered 86, 0 and 0 of 87. Near median absolute errors were 15.12 m,
  32.52 m and unbounded. Only 10/87 near medians were finite in the last
  case. This identifies prior sensitivity without selecting the most
  favorable scale. See [prior.csv](experiments/phase4b1b/prior.csv).
* **G, frames.** Zero tagged pose/cloud mismatches. Maximum horizontal
  anchor-to-record inconsistency was below 4e−10 m. This checks internal
  transforms, not absolute GNSS accuracy. Reverse-direction and grid tests pass.
* **H, conflicts.** Zero historical conflicts or recoveries in the paired
  replay. The synthetic single-fault case is real but does not explain the
  archived failure.
* **I, interaction.** Of 59 rows with raw far soil, 56 lose it entirely
  before the likelihood and three retain isolated hits. All 59 also fail
  raw continuity. Counts cannot be added as mutually exclusive causes.
