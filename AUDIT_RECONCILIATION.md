# Reconciliation against frozen 0f67410

The external implementation review describes a dirty 9e40f57 checkout at
02:17 CET. Its script banner mentions 02:14. Neither identifies the released
tree. OB-R1 ran the external B reproductions against this branch before
implementation, then repeated them after adding the isolated alternative.
The wrapper changes only the three path assignments in temporary copies and
disables bytecode writes. The unchanged historical modules yield the same flags.

| Finding | Status at 0f67410 and test of the claim | Changes and regression evidence |
|---|---|---|
| B1, symmetric grid | Resolved. Both ±35 and ±100 give 0.2659 on the same input. | eabc64a, test_symmetric_horizon_expansion_leaves_physical_prior_fixed |
| B2, long open soil and short clipped gap | Both corrected. 7.6 m continuous soil at the clip confirms with effective support 3.40. The clipped 1.6 m gap remains unresolved with early-turn risk 0.9778. The reproduction is valid. | eeaa3d2, test_continuous_open_headland_to_clip_vs_short_censored_gap |
| B3, structural rank and creep | Rank alarm corrected for the redundant intercept. Rank 10 of 11 is expected here. The positive weight floor was removed. Twenty 11 cm steps contribute 1.27 views. This does not prove a universal dependence bound. | eeaa3d2 and c210212, test_stationary_microjitter_never_increases_effective_views and external B3 |
| B4, poisoned anchor | Active. One false early strip followed by three clean observations retains score 13.458 and contradiction. The original implementation deliberately latches. Counts near a finite mode are descriptive even if the median is open. | c210212 preserved this veto. c15b796 adds an opt-in alternative with recorded recovery after independent continuation and soil. test_false_strip_requires_independent_recovery and test_unsupported_far_weed_is_not_an_endpoint_bound |
| B5, boundary and numerical power | Partly addressed. Unspecified bounds still reject, deliberately. The script omits the open-headland attestation and analytically tests a fixed 800 draws, bypassing the optional screen. At true 1% and 800 iid draws, the reported 40.75% rejection risk under a 2% Wilson gate is meaningful. | eeaa3d2, test_verified_open_headland_and_precision_escalation and test_adv13_wilson_gate_reduces_false_acceptance |
| B6, exterior perspective | Corrected for a calibrated, independently closed, well constrained exterior. Synthetic wide aisle produces COMMIT under a supplied prospective flag. The historical sessions have no such attestation. | eeaa3d2, test_closed_wide_exterior_requires_calibration_and_low_confounding |
| B7, frontal evidence | False positive for dropping the row. The script equates side == 0 with a dropped observation. Actual refresh uses side_eff and reduces variance without manufacturing side support. The angular exclusion is a separate, real bottleneck. | eeaa3d2, test_head_on_returns_inform_center_without_inventing_a_side |

## Two different adversarial targets

The archived prototype bank recreated its JSON exactly. **10/16 pass**.
The six failures are ADV01 stationary leakage, ADV06 clipped gap, ADV07 grid
sensitivity, ADV10 persistent heading, ADV13 numerical threshold noise and
ADV16 outlier poisoning. The other ten cases are ADV02–05, 08–09, 11–12 and
14–15. Its runner calls mathematical prototypes, not the released B+ package.
Counting those results as a fresh 16/16 B+ certification would be invalid.
Independent module checks cover these mechanisms in test_audit_long,
test_audit_risk, test_audit_transverse and test_integration under
experiments/phase4b1. The recovery tests add the signed frontier, weed,
recovery, end asymmetry, unsupported and duplicate cases.

CE1–CE5 match the original JSON with timings excluded. In particular CE2
confirms at 5.6 m and CE4 retains 0.1251 modeled risk with damped evidence.
These synthetic examples cannot supply calibration. The statistical review
accepts neither zero correlation as a universal upper bound nor binomial
intervals for dependent randomized quasi-Monte Carlo points.
