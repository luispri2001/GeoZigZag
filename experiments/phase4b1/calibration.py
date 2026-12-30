"""Offline-only scoring of frozen, stopped, world-grouped predictions."""
import json
from pathlib import Path
import math
from geozigzag.recon_prob.transverse import group_conformal_scale, world_max_score

DESIGN = json.loads(Path(__file__).with_name("calibration.json").read_text())


def stopped_scale(records, policy_hash):
    """Refuse cherry-picked subsets, duplicate outcomes and policy changes.

    Each record contains vectors of standardized-error inputs for every
    required coordinate at the declared stopping point, including abstentions.
    A world with missing required geometry has infinite nonconformity.
    """
    lo, hi = DESIGN["calibration"]
    missing, scores, seen = 0, [], set()
    for r in records:
        seed = r["seed"]
        if (seed in seen or not lo <= seed <= hi or not policy_hash or
                r["policy_hash"] != policy_hash or r["terminal"] is not True):
            raise ValueError("Invalid split, duplicate, nonterminal or changed policy")
        seen.add(seed)
        if r["complete"] is not True:
            missing += 1
        else:
            scores.append(world_max_score(r["target"], r["mean"], r["sd"]))
    if seen != set(range(lo, hi+1)):
        raise ValueError("All prespecified calibration worlds are required")
    alpha = DESIGN["alpha_world"]
    rank = math.ceil((len(seen)+1)*(1-alpha))
    if rank > len(scores):
        return None
    if missing:
        return sorted(scores)[rank-1]
    return group_conformal_scale(scores, alpha)
