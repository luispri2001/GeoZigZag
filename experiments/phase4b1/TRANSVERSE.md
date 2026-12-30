# Transverse inference

The model operates on cached, associated survey-frame row summaries. It does
not read ground truth, clouds, ROS, or calibration datasets. Coordinates are
projected on the fixed deterministic fit axes, with longitudinal reference
zero. The returned angle is absolute; the covariance is over the small angle
correction and transverse offsets at that reference. This is a first-order
approximation, and large corrections require a new deterministic fit.

For observation i in row k, the design is
`v_obs = v_k + u_i*dtheta + side_i*(b0 + b1*r_i + db_k) + error`.
Each row has its own offset and a shrinkage prior on its bias deviation. The
joint Gaussian posterior retains cross-row and heading covariance. Within-view
noise includes common view error, projected pose covariance (including yaw
lever arms), and range-dependent independent noise. Unknown pose covariance
uses an explicit conservative fallback. Spatial novelty tempers information;
exact repeated poses and poses within 0.10 m and 0.04 rad of an accepted representative add none. A separate common translation/heading floor
is added to the reported covariance to represent persistent survey errors.
These floors and prior scales are provisional statistical assumptions, not
guaranteed bounds. They require prospective calibration.

The data-only design rank is reported separately from the regularized
posterior. Unilateral views cannot identify the stem center separately from
foliage bias without prior information. Even bilateral data cannot distinguish
a shared bias intercept from all row-specific bias deviations without priors.
A finite posterior is therefore not evidence of full identifiability.
The reduced residual is a heuristic model-check statistic, not a calibrated
chi-squared p-value. Its degrees of freedom use tempered observation counts.
A gross standardized residual check also examines downweighted views, so
contradictory correlated frames cannot be hidden by their low weight.

## Calibration

Compute one maximum standardized absolute error per independent world using
`world_max_score`. Use `group_conformal_scale` on independent DEV-CAL world
scores. Its finite-sample rank is ceil((n+1)*(1-alpha)); it returns None when
that rank is unavailable. At 95%, at least 19 worlds are needed for a finite
rank. Set the frozen multiplier in TransverseConfig only after prospective
calibration of the complete stopped policy. The returned covariance already includes the multiplier squared and an optional
lateral diagonal floor squared. Consumers must not apply them a second time.
No historical Phase 4A result calibrates this model, and fixed-prefix
coverage does not imply optional-stopping coverage. Calibration is marginal
under exchangeability, not a guarantee of mission safety.

## Limitations

Spatial tempering is a heuristic and not an exact temporal covariance model.
Pose covariance uses a first-order Jacobian and assumes the supplied covariance
is in survey x/y/yaw coordinates. Foliage priors, persistent floors, noise
scales and residual threshold are experimental defaults. Row association and
row count are conditioned on the deterministic fit and can be wrong.

The optional conservative_transverse_fallback preserves point geometry for inspection with broad illustrative covariance. It is explicitly uncalibrated and cannot authorize COMMIT.
