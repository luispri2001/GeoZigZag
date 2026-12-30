# Evidence, assumptions and limits

The detailed equations and limitations are in [transverse](experiments/phase4b1/TRANSVERSE.md),
[longitudinal](experiments/phase4b1/LONGITUDINAL.md) and [geometric risk](experiments/phase4b1/RISK.md).
Defaults are versioned dataclasses. All probabilities below are model quantities.

* The survey uses horizontal metres, counterclockwise radians and left-positive
  offsets. A fixed heading defines along and normal coordinates. Each row has
  an intercept. No global-pitch constraint is imposed. A change of basis requires
  reassociation and replay. A rigid translation must move the signed prior origin
  and grid together. Expanding storage alone must keep the physical prior fixed.
* The linear observation includes the common heading lever arm, an incidence
  weight clipped at ±0.25 m lateral displacement, global intercept and slope of
  foliage bias, and a row deviation. Head-on points can inform the center without
  supporting either lateral perspective. The shared intercept is the sum of
  row indicators in the bias design. Test rank against 2K+2. Even a full
  identifiable-subspace rank does not identify a hidden common bias physically.
  The optional inspection fallback cannot clear the decision gate.
* Repeated poses within 0.10 m and 0.04 rad add no information. Other weights
  use nearest spatial/yaw similarity without a positive minimum. Common floors
  persist. A fitted posterior can be wrong even with small residuals. Unknown
  pose covariance uses 20 mm and 0.007 rad as assumed scales. The adapter checks
  a leveled local plane and erodes the ground corridor using pose and reference
  yaw uncertainty. The default reference SD is provisional. No slope solution
  or measured per-pixel visibility is claimed.
* The signed endpoint prior is exponential from −35 m, leaving 0.25 after 70 m.
  The computational grid is ±35 m at 0.10 m spacing. Translation moves the
  prior origin too. A larger grid can be replayed explicitly. Open mass has no
  finite point surrogate. The crop statistic is a per-view 95th percentile,
  which can truncate sparse plants. Long, internally missing runs can still
  look like free headlands. A strip must span 1.40 m and leave 0.85 m range,
  or demonstrate at least 2 m of continuous soil. A shorter clipped strip
  supplies no negative likelihood. These provisional lengths cannot rule out
  longer within-row gaps. Effective support near the finite mode is descriptive
  only when the median is censored. Tail and width veto confirmation separately.
* Risk uses a circular surrogate (0.278 m body, 0.018 m stem, 0.08 m tracking
  reserve, 0.05 m clearance, zero additional geographic margin). These are
  explicit scenario assumptions. The independent archival scorer instead
  retains Phase 4A's 0.30 m disk and recorded stem radii. Neither computes swept
  physical robot contacts. Level 2 localization, Level 3 controller behavior
  and Level 4 field safety remain outside this result.
* Monte Carlo preserves joint heading and offsets, couples endpoint ranks
  across rows with assumed rho 0.70 and pairs early starts with late ends.
  Conditional independence between transverse and endpoint draws is a
  limitation. Independence is not uniformly worst-case. The analytical union
  bound can saturate. Missing permitted boundaries or unknown-space assessment
  forces rejection. Explicit external verification of an open headland can
  replace the rectangle, never the independent unknown-space check.
* A research COMMIT is a result record only. Prospective status requires a
  supplied policy attestation and calibrated model. There is no physical
  authorization path. The current histories supply neither attestation nor
  verified motion alternatives. Replays never act on decisions.
