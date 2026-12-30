# Phase 4B.1 · Offline review

**Decision: retain B+ as an isolated research implementation. Hold prospective
calibration and deployment.** The joint belief and abstention mechanism are
functional on constructed cases. The historical replay exposes a failure to
obtain usable individual endpoints. It provides no evidence of improved mission
validity or an advantage for any active selector.

The branch phase4b/probabilistic-reconstruction descends from 9e40f57. Core
replay revision eeaa3d2 leaves the deterministic application, GPS exporter,
ROS 2, Studio and previous experiments unchanged. Four GPS artifacts matched
5284751 byte for byte. All 681 previous regression cases passed across the
isolated run and HTTP rerun. The 81 additional checks passed independently.

## Findings

* 24 archived simulation histories yielded 481 prefixes and 750 deletion
  experiments. All 24 final decisions abstained. The original longitudinal
  assessment confirmed 17. These are different endpoints of assessment.
* Across 87 matched rows the median transverse absolute error was 10.95 mm
  versus 10.25 mm deterministic. Far ground evidence never formed a continuous
  strip. Every far median remained open. The median absolute start error was
  32.52 m. Missing evidence and prior sensitivity dominate the longitudinal result.
* Counterfactual GPS probes intersected stems in 17/24 B+ cases versus 5/24
  deterministic cases, under the same archival disk scorer. No probe was sent
  to a controller. This failure must be understood before considering a pilot.
* The 800-draw decision model is numerically uncertain near 2% and 5%.
  Calibration and independent open-space evidence are missing. No field safety
  or optional-stopping guarantee follows from these calculations.
* The measured cached cycle was 8.02 ms median on the workstation. Three
  cycles exceeded 60 ms. Unknown boundary evidence, correlated start/end
  ranks and a persistent contradiction after an isolated false strip remain
  explicit limitations.

## Review package

- [Implementation contract](PHASE4B1_IMPLEMENTATION_SPEC.md) and [assumptions](PHASE4B1_MODEL_ASSUMPTIONS.md)
- [Offline analysis](PHASE4B1_OFFLINE_VALIDATION.md) and [prefix results](PHASE4B1_EXPERIMENTAL_RESULTS.csv)
- [Adversarial tests and independent review](PHASE4B1_ADVERSARIAL_TESTS.md)
- [Runtime and numerical precision](PHASE4B1_PERFORMANCE.md)
- [Reproduction guide](PHASE4B1_REPRODUCIBILITY.md) and [evidence index](experiments/phase4b1/sources.csv)
- [Prospective design only](PHASE4B2_CALIBRATION_PLAN.md)

The next review should determine whether the observation model can discriminate
a terminal strip from an internal gap at the archived sampling density, and
whether support-based diagnostic envelopes should remain available when a
median is open. Do not tune on D06 or D11. No new acquisition, simulation,
robot access, advanced policy, Studio integration or merge was performed.
