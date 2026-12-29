# Information utility pilot

Question P4A-29 P asks how much archived evidence each score needs before the deterministic endpoint test becomes positive. This measures compression of recorded evidence. It does not evaluate motion or a realizable next-best-view policy.

## Design

Use all five consolidation surveys with an exterior action. Freeze the available prefix at the first exterior action (9 views on D10b, 14 on D11). End the retrospective candidate pool at the first observed positive endpoint. This introduces future knowledge of pool length and selects successful trajectories. No method is tested on an unobserved action. Refit each retained subset in chronological order using the frozen prefix heading for the crop-facing filter. Evaluate all five methods at each identical additional-view budget. Truth never determines a score or order.

Chronology appends the next recorded view. Novelty greedily maximizes minimum Euclidean pose-position distance to retained poses. Even novelty has access to future realized positions. Each other order ranks individual additions against the same starting prefix, breaking ties by time. It does not recompute the ranking after each selection. C is maximum fitted transverse scale plus observed length times the fit angular scale in radians. L is end spread in metres plus reciprocal support terms 1/(1+ground views) and 1/(1+weakest terminal count), each assigned a heuristic weight of one metre. The mission proxy is an unconfirmed indicator plus C/0.30 m plus end spread/0.85 m plus 1/(1+ground views). The two distances are existing clearance and exit parameters. These are diagnostic scores with arbitrary weighting, without calibrated risk interpretation. The outcome overlaps a score term, favoring a positive proxy result. The scores use future images and are explicitly retrospective. They are neither optimal oracles nor deployable policies.

| First positive after extra views | Chronology | Novelty | C | L | Mission |
|---|---:|---:|---:|---:|---:|
| D10b |8|1|8|1|1|
| D11 adaptive11 |13|9|13|13|13|
| D11 auto11 |14|1|11|4|3|
| D11 repeat11 |14|1|12|1|1|
| D11 shifted11 |14|8|6|13|13|

![Archived subset comparison](experiments/phase4a/figures/08_pilot.png)

The mission score ties novelty twice and requires more views three times. It beats L once, by one image. At a fixed four additions, novelty, L and mission each confirm three sequences. Chronology and C confirm zero. D10b's first mission-proxy positive is 13.206 m versus 13.459 m chronologically on a 13.5 m field. The first auto11 novelty positive is 17.685 m versus 17.797 m chronologically. Early confirmation can sacrifice accuracy. Observations skipped in replay may be indispensable for moving safely, returning and reaching the proposed positions. The candidate pool size and geometry differ by run. Four sequences share the same 18 m field. A median over sequences is not a field-level effect.

The data motivate testing endpoint-aware selection against a strong geometric baseline. They provide no evidence for superiority of this mission score. A future paired design needs common attainable actions, outcomes hidden until selection, failed surveys, travel and return budgets, and an independent mission-loss measure. See [retained subsets](experiments/phase4a/data/pilot.csv) and [implementation](experiments/phase4a/pilot.py). The added column is one-based. The first row of each order contains the common prefix.
