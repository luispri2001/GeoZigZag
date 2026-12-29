# Endpoint fragility on archived views

## Cohort and test

[Session ledger](PHASE4A_EXPERIMENTAL_RESULTS.csv) and [ablation table](experiments/phase4a/data/ablations.csv) cover 59 non-frozen sessions containing fitted rows, view history and paired local and survey clouds. All 880 leave-one-view-out trials were scored twice. One score holds the archived fit fixed. The second runs the Phase 3D fitter again on the retained members of the original crop-facing selection. The evidence gate sees all retained views. A fit failure is unknown. Both methods agree on all 59 unmodified binary decisions. This is a retrospective assessment of earlier data under the current gate. A positive endpoint does not imply the complete reconnaissance or mission passed.

The 2,560 records include unmodified controls. Indices of removed views start at zero. Time groups are nonoverlapping blocks of three or five consecutive acquisitions, with a shorter trailing block. They test local dependence without assuming equal spacing or a measured decorrelation time. Perspective groups use observer lateral position outside the low edge, between edges or outside the high edge, relative to the final fitted lines. Thinning retains every second, third or fourth view starting with zero. Groups can leave no usable support. This tests the information remaining after deletion and does not simulate resampling.

| Intervention | Positive sessions losing confirmation at least once / 37 | Failed refits or negative decisions / interventions on those 37 |
|---|---:|---:|
| One view |15|24/641|
| Three-view blocks |32|40/222|
| Five-view blocks |32|42/140|
| Entire perspective |37|39/77|
| Periodic thinning |37|81/111|
| Reduced range |37|82/185|
| Posterior ground removal |37|53/111|
| Optical depth scale |4|4/74|
| Lateral pose drift |1|2/74|
| Yaw drift |1|1/74|

![Fragility across positive sessions](experiments/phase4a/figures/03_fragility.png)

Of the 37 positives, 22 had no individually decisive image, eight had one, six had two and one had four. Restricting to the 24 positive georeferenced sessions leaves 11 sensitive to an individual omission. Among the 22 initial negatives, removing view 1 of the first historical D10 attempt changed its decision to positive after refitting at 11.011 m for a 12 m field. Removing information can also remove contradictory or fit-shifting evidence. The first attempt lacked a usable geographic anchor.

## D11 and false endpoints

| Sequence | First lateral ready | First positive end | Critical NPZ indices after refit | Length m |
|---|---:|---:|---|---:|
| B11 gate |14|none|inapplicable|15.247|
| adaptive11 |14|27|23, 24, 25, 26|17.703|
| repeat11 |14|28|27|17.801|
| shifted11 |14|28|23, 27|17.765|
| auto11 |14|28|27|17.797|

Prefix counts start at one. The fitted geometry at each historical prefix is read from its own history entry and assessed against the prefix alone. At auto11 view 14 the row MAE was 24.2 mm and the far-end MAE 3.676 m. At view 27, 11 ground returns and 3.6 mm transverse MAE still did not suffice. The next view increased transverse MAE to 18.4 mm and supported a positive endpoint. More independent views of the weak terminal rows and ground from different lateral positions would test whether the same evidence survives occlusion. Repeating pixels in the same view cannot resolve this.

![Chronological reconstructions](experiments/phase4a/figures/02_length.png)

A shared endpoint and individual row ends are different estimands. D06 confirmed 6.919 m on a 7 m scene. Rows 1 and 2 ended 4.895 and 3.114 m before their last modeled stems in the fit. The scene contains intentional gaps, and the fitter truncates disconnected support. Two remaining rows can sustain a plausible shared end. D11 repeat11 also has a row 1.804 m short of its final stem. See [stem residuals](experiments/phase4a/data/stem_errors.csv). No per-row safety claim follows from a positive shared gate.

A separate diagnostic flags absolute shared length errors above the archived 0.85 m exit margin. Five positive final fits exceed it, all on the same 3B E07 T2 family, overestimating 7 m by 1.225–1.569 m. Two also have the wrong row count. The first positive occurred at view two in each. Only one of these five histories contains a ready prefix. Terrain, ground-relative height and segmentation are confounded. These are endpoint-only inconsistencies, not five unsafe dispatches. A length residual cannot uniquely identify which end is wrong. The 0.85 m screen is descriptive and changes no operational gate.

## Artificial interventions

The camera center was recovered by rigid least squares from valid optical rays, intrinsics and local XYZ. Every reconstruction passed a 0.1 mm correspondence check. Depth scaling multiplies full rays about that center by 0.98 or 1.02. Drift increases linearly from zero to ±0.05 m along survey y or ±1° in yaw, keeping the anchor fixed. Poses and transformed clouds change together. Reduced optical depths also lower the assessment cap. The posterior strip removes the first 50%, 90% or 100% of ground-height points in storage order, separately per view, from 0.30 to 2.35 m beyond the original estimated end. This is a deterministic structured deletion, not a random dropout model. It includes the full strip across lateral positions. Positive counts remaining were 32, 26 and zero. Synthetic outcomes measure sensitivity, never field error frequencies.
