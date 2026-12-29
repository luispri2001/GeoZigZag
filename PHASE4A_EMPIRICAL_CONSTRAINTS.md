# Empirical constraints for methodological review

P4A-29 is a retrospective characterization. Read [the protocol](experiments/phase4a/PROTOCOL.md), [session ledger](PHASE4A_EXPERIMENTAL_RESULTS.csv) and [input inventory](PHASE4A_DATASET_INVENTORY.csv) together. No result validates a real-robot risk guarantee. This note addresses the proposals in the independent review at `/home/robotica/.gemini/antigravity/scratch/geozigzag_scientific_review/`, especially documents 05–09 and 11–12. That research directory was read only.

## Constraints imposed by measurements

| Evidence | Consequence for a future model |
|---|---|
| The lateral bootstrap covers 55/87 rows, regression 21/73, and the angle bootstrap 14/24 surveys. Blocks of three also cover 55/87 rows. | Preserve row association uncertainty, common heading and rigid pose errors. Within-view scatter and a small fitted covariance cannot stand in for total error. |
| Median session displacement toward the observer increases from 9.5 to 40.8 mm across optical depth bands. Far support is selective. | Include viewpoint side, depth and support, with a bias term. Do not equate returns with independent samples of a symmetric stem. |
| At first transverse readiness all ten 18 m histories remain unconfirmed. One-view removal breaks 15/37 positive endpoints, block removal 32/37. | Track terminal crop, posterior ground and contradictions separately by acquisition, bearing and time block. Preserve censoring and missing observations. |
| The D06 shared estimate misses nominal length by 81 mm while two individual fits end more than 3 m before the final stems. | Represent row-specific ends, gap/continuation ambiguity and a shared component. Require evidence for each turn's neighboring rows. |
| At the same length and empirical maximum reach, D10b fixed and active have different outcomes. | Condition on remaining distance, visibility and pose. A scalar field-length ratio is an experimental stratum, not an online sufficient statistic. |
| Median simulated base-pose error is below 1 mm. A historical stationary bag has 11.84 mm radial p95 about its own center and strongly correlated IMU yaw. | Distinguish dynamic bias, timing and repeated noise from independent jitter. No physical absolute truth or in-motion calibration follows from this comparison. |
| A synthetic ±1° drift leaves 36–37/37 positive endpoint decisions intact, yet conditional row coverage falls to around 7%. | Separate evidence sufficiency from route loss. Include shared angular error and its increasing transverse effect with distance. |
| All 150 generated missions were accepted. 43 perturbed plans intersected at least one modeled stem. | Planner success is insufficient. Evaluate coverage and swept-gap loss independently of operational tracking, and preserve refusals. |
| Novelty ties or beats the mission proxy on all five acquired sequences. | A geometric alternative must remain a competing baseline. Selection conditioned on future poses or images cannot establish a prospective benefit. |

## Observable state and evaluation boundary

An observation supplies timestamped rays, valid-depth masks, local and survey clouds, viewpoint estimates, bilateral support and measurement provenance. The archive permits conditional reconstruction, signed sensitivities and evidence dependence. Missing depth has no free-space meaning. True endpoints behind an occluder, the cause of an absent return, an unvisited viewpoint's observation, complete physical headland clearance and deployment failure probabilities remain latent. Scene length, WGS84 truth origin, stem geometry and world poses belong in the scorer. Offline supervised calibration may use labeled training worlds with group exclusions fixed before scoring.

## Cost and design

Recorded wall times on this host include concurrent offline jobs. The median original full-sequence refit plus endpoint assessment was 246 ms across 59 sessions. Across all 2,560 controls and interventions the median was 254 ms, with 175–412 ms interquartile range and a maximum around 1.13 s. This excludes file loading, perturbation construction and fixed-fit evaluation. The view and block bootstrap each used 400 resamples at median 7.0 and 8.4 ms per row. The 150 mission generation and scoring calls totaled 4.11 s. A naive many-candidate full refit may dominate a decision cycle. Cache deterministic features, benchmark end-to-end latency on the intended computing platform and retain an exact offline reference.

## Questions to resolve before algorithm development

1. What is the target of an endpoint label for a missing final planting slot, a gap or a staggered row? Nominal length, last visible crop and last collision-relevant stem are different.
2. How is dependence represented across rows, observations, common calibration and decisions to acquire more data? Which exchangeability unit is credible?
3. What witnessed free-space region suffices for a turn, and how should one-sided bounds interact with unknown occupancy?
4. Which operational loss function values abstention, turn overlap, incomplete coverage and return travel? How will thresholds be set before evaluating held-out fields?
5. How should calibration survive optional stopping? Fixed-prefix marginal coverage does not answer this question.
6. How much prospective benefit remains over reachable pose novelty when travel and forced safety observations are charged?

No new likelihood, stopping rule, live policy or certification claim is introduced.
