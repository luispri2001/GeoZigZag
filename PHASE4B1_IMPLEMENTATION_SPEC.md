# B+ implementation contract and preflight

The review covered the methodology series 01–14, executive summary, five prototype sources and final Phase 4A evidence. 9e40f57 adds documentation and checksums to b4efad4 with unchanged inference and data. Its history includes 5284751. The isolated rerun reproduced the five JSON counterexamples exactly excluding benchmark time. CE2 first confirms at 5.6 m, later than the last pose printed by the short console summary.

* Physical inputs include tagged FLU points, ENU yaw, WGS84 anchor, horizontal metric distances, instrument depth limit and footprint assumptions. Reuse recorded Phase 3D fits and valid returns. Archive pose covariance is unknown. Verify local to survey and anchor to fix separately. No labels enter the model.
* Statistical assumptions include a common heading, correlated Gaussian random effects, tempered endpoint likelihoods, an explicit outside bin, and conditional geometry sampling. The 4A unilateral errors and poor interval coverage motivate retaining bias uncertainty. Repetition cannot identify a common shift. Heading couples every aisle. Keep full joint covariance and report extrapolation. Coupling of endpoint errors is a sensitivity assumption.
* Heuristics include the row support band, plane gate, association reference, spatial scales, terminal gap rule, diversity, edge and return gates. Ground beyond 45 degrees had zero hits in 333 views. Missing returns carry no negative evidence. Use both signed directions with a wider grid around zero to accommodate start coordinates. Derive a common diagnostic planner envelope only after retaining individual endpoints.
* Pending prospective calibration are all statistical scales, pose fallback, horizon prior, observation likelihood, interval inflation, endpoint dependence, omission model, decision thresholds and tolerances. The provisional 5% joint and 2% component limits do not establish field safety. Independent worlds must include stopping and non-decisions. Historical sessions and synthetic checks cannot calibrate these gates.
* Deviations from the prototypes include bounded repetition, no finite surrogate for unknown tail in risk, recorded path geometry, separate conditional and unknown-space diagnostics, explicit two-ended evidence and fail-closed calibration. No forward rollouts. No Studio or ROS import path changes. The observer consumes candidate proposals only with externally verified return evidence. Offline replays do not infer safe alternatives from paths actually taken.

## Integrated data flow

1. The existing active fit expects current-base FLU points. The tagged adapter
   accepts the corresponding survey points and verifies their rigid transform
   before projecting once. A sensor range bound does not certify observability.
   Invalid depth cannot supply ground, crop or motion evidence. Interpreting
   high returns as potential occluders is a heuristic, not ray tracing.
2. Belief.append updates two independent signed distributions per row and
   caches per-view evidence. Refresh solves the shared Gaussian system from
   compact summaries. Reset and replay if row count changes or the first
   reliable basis arrives. Stable count with a changed identity is a remaining
   association risk. Versioned JSON stores observations, configuration and
   reference fit for deterministic reconstruction.
3. The offline bridge uses the 4A planner input builder and original coverage
   generator. The matched SW start avoids passing the high-level auto-corner
   sentinel to the low-level generator. It evaluates proposed paths even on
   abstention for falsification. No new planning or export API is registered.
4. Conditional risk excludes the three unsupported external events. The full
   gate requires boundary and unknown-space evidence. Exact Gaussian marginal
   checks, endpoint integration and seeded Monte Carlo inspect the actual
   segments. The decision checks joint and component numerical upper bounds,
   individual tails, support, calibration, residuals, closed edges and diversity.
5. B_CalibSimple ranks supplied checked actions by the first unmet target,
   then deficit count and travel. Targets include transverse, perspective/j,
   horizon/j/d, ground/j/d, terminal/j/d and edges. A caller supplies time,
   travel, return reserve and the existing motion shield. No unchecked motion
   or command is emitted. RETURN requires a separately verified route. An
   unknown historical budget cannot be treated as a measured exhaustion.
6. Review amendments include the independent prior origin, continuous side
   weighting, full covariance inflation, checks of the identifiable subspace,
   a separate open-headland attestation, clipped-gap likelihood suppression
   and adaptive numerical screening. The detailed evidence is in the
   adversarial report. The integration remains opt-in via the offline bridge
   and generated figures. Studio stays unchanged.
