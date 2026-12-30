"""Stopped-policy research gate. No dispatch capability."""
from dataclasses import dataclass
import math
from .policy import select
from .mission_risk import RiskConfig, _wilson


@dataclass(frozen=True)
class DecisionRecord:
    action: str
    reason: str
    deficits: tuple
    mode: str
    action_id: str | None = None

    @property
    def hardware_authorized(self):
        return False


def decide(transverse, endpoints, risk, *, ready, edges_closed, alignment_m,
           terrain_ok, candidates=(), remaining_m=None, remaining_s=None,
           safe_return=False, prospective=False, provisional=False,
           cfg=RiskConfig(), max_tail=.05, outer_omission=None, max_outer=.03):
    diag = transverse.diagnostics
    flags = diag["flags"]
    calibrated = prospective and diag["calibrated"]
    mode = "prospective" if calibrated else "experimental_uncalibrated"
    missing = []
    if (not ready or not diag.get("commit_allowed", True) or diag["effective_views"] < 1.65 or
            not math.isfinite(diag["precision_condition"]) or
            diag["precision_condition"] > 1e12):
        missing.append("transverse")
    k = len(transverse.y_hat_m)
    if k < 2 or len(transverse.sides_seen_per_row) != k:
        missing.append("transverse")
    bilateral = sum(min(pair) > 0 for pair in transverse.sides_seen_per_row)
    for j, sides in enumerate(transverse.sides_seen_per_row):
        # Only prospectively calibrated exterior rows may rely on a verified
        # closed boundary and an adequately constrained adjacent aisle.
        exterior_exception = (
            calibrated and edges_closed and j in (0, k-1) and max(sides) > 0
            and bilateral >= max(1, k-2) and risk and risk.evidence_complete
            and len(risk.per_aisle_fail_prob) == k-1
            and risk.per_aisle_fail_prob[0 if j == 0 else -1] <= cfg.alpha_part
            and abs(diag.get("theta_bias_slope_correlation", 1.)) <= .5)
        if min(sides) < 1 and not exterior_exception:
            missing.append(f"perspective/{j}")
    contradiction = False
    if {(b.row_id, b.direction) for b in endpoints} != {
            (i, d) for i in range(k) for d in (-1, 1)} or len(endpoints) != 2*k:
        missing.append("longitudinal")
    for b in endpoints:
        key = f"{b.row_id}/{b.direction}"
        contradiction |= b.epistemic_state == "CONTRADICTORY"
        if not math.exp(b.log_tail) <= max_tail:
            missing.append("horizon/"+key)
        if b.n_eff_ground_views < b.config.min_ground_views:
            missing.append("ground/"+key)
        if b.epistemic_state != "OBSERVED_CONFIRMED":
            missing.append("terminal/"+key)
    if not edges_closed or outer_omission is None or not 0 <= outer_omission <= max_outer:
        missing.append("edges")
    if not (risk and risk.evidence_complete and
            0 <= risk.mc_interval_95[1] <= cfg.alpha_plan and
            len(risk.per_aisle_fail_prob) == k-1 and len(risk.per_row_early_turn_prob) == k and
            all(0 <= p <= 1 and _wilson(round(p*risk.n_mc), risk.n_mc)[1] <= cfg.alpha_part
                for p in risk.hazard_prob_mc.values()) and
            all(0 <= p <= cfg.alpha_part for p in
                (*risk.per_aisle_fail_prob, *risk.per_row_early_turn_prob))):
        missing.append("geometry")
    def result(action, reason, target=None):
        return DecisionRecord(action, reason, tuple(missing), mode, target)
    def stop(code):
        return result("RETURN" if safe_return is True else "ABSTAIN", "ABSTAIN_"+code)
    if contradiction:
        return stop("CONTRADICTION")
    if (alignment_m is None or not 0 <= alignment_m <= .01 or not terrain_ok or
            "UNCALIBRATED_RESIDUAL" in flags):
        return stop("UNCALIBRATED")
    if not missing:
        if calibrated or provisional:
            return result("COMMIT", mode)
        return stop("UNCALIBRATED")
    if remaining_m is None or remaining_s is None:
        return stop("INSUFFICIENT_EVIDENCE")
    if remaining_m <= 0 or remaining_s <= 0:
        return stop("BUDGET_EXHAUSTED")
    action = select(missing, candidates, remaining_m, remaining_s)
    if action is None:
        return stop("NO_SAFE_ACTION")
    return result("CONTINUE_RECONNAISSANCE", "information_deficit", action.action_id)
