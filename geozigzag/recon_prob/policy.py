"""B_CalibSimple ranks externally shielded reconnaissance actions, without rollout."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CandidatePose:
    action_id: str
    targets: tuple[str, ...]
    incidence_rad: float
    travel_cost_m: float
    return_cost_m: float
    travel_s: float
    return_s: float
    safety_checked: bool = False
    return_checked: bool = False


def checked_forward(candidate, local, check):
    """Pass the existing active_safety.check as check. The return is independent."""
    from dataclasses import replace
    return replace(candidate, safety_checked=check(local, candidate.travel_cost_m)["safe"] is True)


def select(deficits, candidates, remaining_m, remaining_s):
    if not all(math.isfinite(x) and x >= 0 for x in (remaining_m, remaining_s)):
        return None
    ranked = []
    for c in candidates:
        costs = c.travel_cost_m, c.return_cost_m, c.travel_s, c.return_s
        if not (c.safety_checked is True and c.return_checked is True and
                all(math.isfinite(x) and x >= 0 for x in costs) and
                c.travel_cost_m+c.return_cost_m <= remaining_m and
                c.travel_s+c.return_s <= remaining_s and
                abs(c.incidence_rad) <= math.radians(40)):
            continue
        hits = [i for i, d in enumerate(deficits) if d in c.targets]
        if hits:
            ranked.append(((min(hits), -len(hits), c.travel_cost_m, c.action_id), c))
    return min(ranked, key=lambda x: x[0])[1] if ranked else None
