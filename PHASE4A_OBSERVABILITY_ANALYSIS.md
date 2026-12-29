# Observability, geometry and range

## Effective reach

Define an empirical ground-support proxy per acquisition as the upper edge of the farthest 0.5 m optical-depth bin containing at least four points within 55 mm of the local ground plane. The session proxy takes its maximum. The alternative 12-point version is in [prefixes](experiments/phase4a/data/prefixes.csv). These are diagnostic support measures, conditional on historical sampling and the chosen path. They do not measure reliable object detection, continuous visibility, or a sensor specification. A maximum favors longer surveys. A missing return is unknown. A ground ray supports only the sampled region. Even positive ground does not rule out a gap or an occluded continuation.

For a nominal 15 m cap, 13.5 m gives rho = 0.90. D10b fixed and adaptive both had 12 m proxy reach and rho = 1.125. Only adaptive confirmed, at view 17 after readiness at 9. Dense fixed sampling had 14 m proxy reach and rho = 0.964 but failed. Its two oblique views at about 30° saw 52 ground-like points in the true beyond-end strip. Remaining longitudinal distance still exceeded 15 m. The conservative projected range plus 0.85 m guard excluded these views. Optical depth, Euclidean range and projection along the row differ. No online rule was relaxed.

D11 gate and auto11 both have rho = 1.20 nominal and 1.50 by the proxy. The former abstained and the latter confirmed after displacement. Estimated reach depends on policy. Use remaining projected distance, heading, side, terminal support by row, post-end visibility and viewpoint diversity alongside rho. Do not feed true field length to an online estimator.

![Two different convergence times](experiments/phase4a/figures/01_convergence.png)

Among 37 positive sessions, controlled caps of 6, 9, 12, 13 and 14 m retained 0, 4, 33, 33 and 33 positives. These are paired deletions. At 14 m the lost positives were both anchored D10 scans, adaptive11 and shifted11. The other two adaptive D11 scans retained confirmation. A gate on the far edge and a broad ground histogram measure different things.

## Distance, incidence and reconstructed geometry

In 584 anchored views, optical-axis yaw relative to the field serves as a viewpoint proxy. Surface normals are unavailable. For forward views within 45°, 9/9 with at most 8 m remaining, 37/117 at 8–11 m, 5/10 at 11–13 m and 2/20 at 13–15 m contained at least one truth-strip ground return. The strip spans 0.30–2.35 m beyond the nominal field and extends 0.5 m outside the outer row centers. At yaw above 45°, 0/333 did. Counts describe correlated observations, including turns. They are not independent detection probabilities. Occlusion, projection, edge clipping, missing depth and crop gaps cannot be identified separately from these logs. The reconstructed camera center is near 0.20 m above the local ground. There is no controlled height comparison or ZED stereo noise calibration.

Using low-band points 0.05–0.36 m high within 0.18 m of a true nominal row, the median session displacement toward the observer was 9.5, 27.6 and 40.8 mm for depths 0–5, 5–10 and 10–15 m. Only 14 sessions contribute in the last band versus 31 in each closer band. Foliage, stem jitter, side selection and point density are confounded. Among bilaterally supported rows the mean absolute position error changed from 13.8 mm with the unbalanced estimate to 11.8 mm with the stored estimate. This paired diagnostic conditions on the fitted association.

![Perspective sensitivity](experiments/phase4a/figures/04_perspective.png)

Across 31 anchored sessions and 112 matched rows, median session MAE was 14.5 mm for row position at field x = 0, 9.8 mm for pitch, 9.7 mm for aisle centers, 116 mm for near ends and 205 mm for far ends. Median absolute heading error was 0.203°. Nominal boundary errors differ from physical stem residuals. Of 58 sessions with a nominal count, 52 matched. Six short 3B histories missed one row. Missing anchors preclude absolute comparisons and are excluded from these metric summaries.

Of ten 18 m histories, all reached the archived lateral readiness flag while the current endpoint gate was negative at that first ready prefix. Their median reconstructed length then was 14.961 m. Of 226 stable prefixes on this single field family, 179 lacked confirmation. The archived stability statistic checks adjacent fits and can fluctuate. The readiness flag also checks coverage and support. Neither establishes the far end. The present design cannot separate length from field identity well enough to fit a general rho failure curve.
