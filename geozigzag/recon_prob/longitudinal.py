"""Per-row censored endpoint beliefs. Coordinates are projected survey row metres.

For the near end, direction=-1 reverses the signed coordinate. The single
open bin represents all endpoints beyond the signed grid, not a point at its
boundary. All thresholds are provisional, uncalibrated research defaults.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
import numpy as np


@dataclass(frozen=True)
class LongitudinalConfig:
    u_min: float = -35.0
    u_max: float = 35.0
    du: float = 0.10
    prior_tail_mass: float = 0.25  # survival at prior_reference_span_m
    prior_origin_m: float = -35.0  # signed physical prior, independent of storage bounds
    prior_reference_span_m: float = 70.0
    decor_xy_m: float = 0.65
    decor_yaw_rad: float = 0.25
    min_crop_points: int = 2
    min_ground_points: int = 3
    max_ground_gap_m: float = 0.35
    ground_span_m: float = 0.90
    gap_scale_m: float = 0.25
    gap_decay_m: float = 0.32
    crop_margin_m: float = 0.15
    p_weed: float = 0.04
    p_ground_fp: float = 0.03
    max_pos_llr: float = 3.5
    max_neg_llr: float = 4.2
    min_ground_views: float = 1.65
    min_terminal_views: float = 1.50
    max_tail: float = 0.05
    max_width_m: float = 1.50
    max_incidence_rad: float = math.pi / 4
    max_ground_residual_m: float = 0.055
    open_span_m: float = 2.0
    min_confirmation_span_m: float = 1.40
    visibility_guard_m: float = 0.85  # Phase 3D horizon margin, provisional
    contradiction_threshold: float = 3.0
    contradiction_margin_m: float = 0.60
    reset_fraction: float = 0.35

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError("Nonfinite configuration")
        if (self.u_max <= self.u_min or self.du <= 0 or self.du > self.u_max - self.u_min
                or self.prior_reference_span_m <= 0 or not 0 < self.prior_tail_mass < 1):
            raise ValueError("Invalid grid or tail prior")
        if any(v <= 0 for v in (self.decor_xy_m, self.decor_yaw_rad, self.max_ground_gap_m,
                                self.ground_span_m, self.gap_scale_m, self.gap_decay_m,
                                self.max_pos_llr, self.max_neg_llr, self.max_width_m,
                                self.contradiction_threshold)):
            raise ValueError("Scales must be positive")
        if not (0 <= self.p_weed < 1 and 0 <= self.p_ground_fp < 1
                and 0 < self.reset_fraction < 1 and 0 < self.max_tail < 1):
            raise ValueError("Invalid probability")
        if (self.open_span_m < self.min_confirmation_span_m or self.min_confirmation_span_m <= 0 or self.visibility_guard_m < 0
                or min(self.min_ground_views, self.min_terminal_views) <= 0):
            raise ValueError("Invalid confirmation support")
        if self.min_crop_points < 2 or self.min_ground_points < 3:
            raise ValueError("Insufficient point count")


@dataclass(frozen=True)
class RowEvidence:
    row_id: int
    view_id: int
    pose_xy_yaw: tuple[float, float, float]
    u_crop_pts: np.ndarray
    u_ground_pts: np.ndarray
    u_vis_min: float
    u_vis_max: float
    direction: int = 1
    incidence_rad: float = 0.0
    ground_plane_residual_m: float | None = None
    frame_id: str = "survey"
    possible_occlusion_bins: tuple = ()


@dataclass
class RowLongitudinalBelief:
    row_id: int
    direction: int
    grid_signed_m: np.ndarray
    log_post: np.ndarray
    log_tail: float
    config: LongitudinalConfig
    # History entries carry signed coordinates and view-level effective weights.
    history: list[dict] = field(default_factory=list)
    contradiction_score: float = 0.0
    contradiction_events: list[str] = field(default_factory=list)

    @property
    def u_grid_m(self):
        return self.direction * self.grid_signed_m

    @property
    def contributing_view_ids(self):
        return [v["view_id"] for v in self.history]

    def probabilities(self):
        return np.exp(self.log_post), math.exp(self.log_tail)

    def signed_quantile(self, q):
        if not 0 < q < 1:
            raise ValueError("Quantile must be in (0, 1)")
        p, tail = self.probabilities()
        if q >= 1 - tail:
            return math.inf
        idx = min(int(np.searchsorted(np.cumsum(p), q)), len(p) - 1)
        return float(self.grid_signed_m[idx])

    def quantile(self, q):
        """Physical row coordinate quantile, including the directed open tail."""
        return (self.signed_quantile(q) if self.direction == 1
                else -self.signed_quantile(1 - q))

    def _support(self):
        # Only count evidence near the current endpoint, so older gaps cannot
        # supply support for a newly observed continuation.
        # Support is local to the posterior mode. A broad early posterior may
        # have a median far from the observed terminal band. Width and tail
        # gates independently prevent confirmation of such a belief.
        end = float(self.grid_signed_m[int(np.argmax(self.log_post))])
        ground = sum(v["weight"] for v in self.history
                     if v["ground_start"] is not None and v.get("ground_confirmable", True)
                     and v["ground_start"] - 2.0 <= end <= v["ground_end"] + 0.3)
        terminal = sum(v["weight"] for v in self.history
                       if v["crop"] is not None and abs(v["crop"] - end) <= 1.5)
        return ground, terminal

    @property
    def n_eff_ground_views(self):
        return self._support()[0]

    @property
    def n_eff_terminal_views(self):
        return self._support()[1]

    @property
    def max_crop_u_seen_m(self):
        vals = [v["crop"] for v in self.history if v["crop"] is not None]
        return self.direction * max(vals) if vals else None

    @property
    def min_ground_beyond_u_m(self):
        vals = [v["ground_start"] for v in self.history if v["ground_start"] is not None]
        return self.direction * min(vals) if vals else None

    @property
    def epistemic_state(self):
        cfg = self.config
        if self.contradiction_score >= cfg.contradiction_threshold:
            return "CONTRADICTORY"
        _, tail = self.probabilities()
        ng, nt = self._support()
        lo, hi = self.signed_quantile(0.025), self.signed_quantile(0.975)
        if tail <= cfg.max_tail and ng >= cfg.min_ground_views and nt >= cfg.min_terminal_views:
            if math.isfinite(hi) and hi - lo <= cfg.max_width_m:
                return "OBSERVED_CONFIRMED"
        if ng > 0:
            return "SINGLE_VIEW_FRAGILE" if ng < cfg.min_ground_views or nt < cfg.min_terminal_views else "PARTIALLY_OBSERVED"
        if any(v["crop"] is not None and v["vis_end"] - v["crop"] <= 0.5
               for v in self.history):
            return "TRUNCATED_BY_RANGE"
        crop = self.max_crop_u_seen_m
        if crop is not None and any(self.direction*(i*.1-crop) > .25
                                    for v in self.history for i in v.get("occlusion_bins", ())):
            return "OCCLUDED"
        return "UNKNOWN_REGION"

    def early_turn_risk(self, u_turn, clearance_m=0.35):
        """Conservative probability that the end extends into the turn envelope."""
        p, tail = self.probabilities()
        # In signed coordinates clearance precedes the turn for either end.
        threshold = self.direction * u_turn - clearance_m
        if threshold > self.grid_signed_m[-1]:
            return float(tail)  # unknown within tail, conservatively all of it
        return float(min(1.0, p[self.grid_signed_m > threshold].sum() + tail))

    def to_dict(self):
        return dict(row_id=self.row_id, direction=self.direction,
                    grid_signed_m=self.grid_signed_m.tolist(), log_post=self.log_post.tolist(),
                    log_tail=self.log_tail, config=asdict(self.config), history=self.history,
                    contradiction_score=self.contradiction_score,
                    contradiction_events=self.contradiction_events)

    @classmethod
    def from_dict(cls, data):
        data = dict(data)
        data["config"] = LongitudinalConfig(**data["config"])
        for key in ("grid_signed_m", "log_post"):
            data[key] = np.asarray(data[key], dtype=float)
        return cls(**data)


def _prior(grid, cfg):
    """Exponential survival from the signed lower bound, with exact open tail.

    The reference span sets a fixed scale independent of the chosen upper
    grid bound. Grid cells use midpoint edges and the final edge is u_max.
    """
    rate = -math.log(cfg.prior_tail_mass) / cfg.prior_reference_span_m
    edges = np.concatenate(([grid[0]], (grid[:-1] + grid[1:]) / 2, [grid[-1]]))
    # Condition on the represented lower limit when the interval is cropped.
    # Extending storage below the physical prior does not create new evidence.
    start = max(grid[0], cfg.prior_origin_m)
    if start >= grid[-1]:
        raise ValueError("Grid does not intersect the endpoint prior")
    log_survival = -rate * np.maximum(0., edges - start)
    cell = -np.expm1(np.diff(log_survival))
    log_mass = log_survival[:-1] + np.log(np.maximum(cell, np.finfo(float).tiny))
    return log_mass, float(log_survival[-1])


def init_belief(row_id, cfg=None, direction=1):
    cfg = cfg or LongitudinalConfig()
    if direction not in (-1, 1):
        raise ValueError("Direction must be -1 or +1")
    n = int(math.floor((cfg.u_max - cfg.u_min) / cfg.du + 1e-9)) + 1
    grid = cfg.u_min + np.arange(n) * cfg.du
    lp, tail = _prior(grid, cfg)
    return RowLongitudinalBelief(row_id, direction, grid, lp, tail, cfg)


def _novelty(pose, history, cfg):
    similarity = 0.0
    for v in history:
        # A clipped/empty acquisition must not suppress a later usable view.
        if v["crop"] is None and v["ground_start"] is None:
            continue
        x, y, yaw = v["pose"]
        dyaw = math.atan2(math.sin(pose[2] - yaw), math.cos(pose[2] - yaw))
        if math.hypot(pose[0]-x, pose[1]-y) <= .10 and abs(dyaw) <= .04:
            return 0.
        k = math.exp(-0.5 * ((pose[0]-x)**2 + (pose[1]-y)**2) / cfg.decor_xy_m**2
                     -0.5 * (dyaw / cfg.decor_yaw_rad)**2)
        similarity = max(similarity, k)
    return 1.0 - similarity


def _longest_band(points, cfg):
    if len(points) < cfg.min_ground_points:
        return None
    points = np.sort(points)
    bands = np.split(points, np.flatnonzero(np.diff(points) > cfg.max_ground_gap_m) + 1)
    bands = [b for b in bands if len(b) >= cfg.min_ground_points
             and b[-1] - b[0] >= cfg.ground_span_m]
    return max(bands, key=lambda b: b[-1] - b[0]) if bands else None


def update_belief(belief, evidence, cfg=None):
    """Return a new belief. Duplicate view IDs have no effect.

    Input windows and points use physical u in the same survey row frame.
    Ground points must be positively plane-verified. Missing residuals and
    oblique views cannot contribute free-space evidence.
    """
    cfg = cfg or belief.config
    if cfg != belief.config:
        raise ValueError("Cannot change configuration during an update")
    if evidence.frame_id != "survey" or evidence.row_id != belief.row_id or evidence.direction != belief.direction:
        raise ValueError("Evidence frame, row or direction mismatch")
    if evidence.view_id in belief.contributing_view_ids:
        return belief
    pose = tuple(float(x) for x in evidence.pose_xy_yaw)
    if len(pose) != 3 or not all(math.isfinite(x) for x in pose):
        raise ValueError("Invalid pose")
    if not all(math.isfinite(x) for x in (evidence.u_vis_min, evidence.u_vis_max, evidence.incidence_rad)):
        raise ValueError("Invalid visibility")
    if evidence.u_vis_max < evidence.u_vis_min:
        raise ValueError("Inverted visibility window")
    d = belief.direction
    low, high = sorted((d * evidence.u_vis_min, d * evidence.u_vis_max))
    def visible(points):
        a = np.asarray(points, dtype=float).reshape(-1) * d
        return a[np.isfinite(a) & (a >= low) & (a <= high)]
    crop_pts = visible(evidence.u_crop_pts)
    crop = float(np.quantile(crop_pts, .95)) if len(crop_pts) >= cfg.min_crop_points else None
    residual = evidence.ground_plane_residual_m
    # Row incidence is axial. A view looking along the reverse row direction
    # is as valid as a forward view; perpendicular views remain oblique.
    axial_angle = 0.5 * math.atan2(math.sin(2 * evidence.incidence_rad),
                                  math.cos(2 * evidence.incidence_rad))
    oblique = abs(axial_angle) > cfg.max_incidence_rad
    valid_ground = (residual is not None and math.isfinite(residual)
                    and 0 <= residual <= cfg.max_ground_residual_m and not oblique)
    previous_crops = [v["crop"] for v in belief.history if v["crop"] is not None]
    # A single distant weed must not suppress all subsequent ground bands.
    # Prefer the current acquisition; use a robust fallback when crop is absent.
    ref = crop if crop is not None else (float(np.median(previous_crops)) if previous_crops else -math.inf)
    ground_pts = visible(evidence.u_ground_pts) if valid_ground else np.empty(0)
    # Verify a continuous strip; disconnected patches cannot be joined.
    ground_pts = ground_pts[ground_pts > ref + 0.25]
    # The tail is an aggregate bin. Never use ground beyond the grid to
    # penalize it because an endpoint may still lie between grid and ground.
    ground_pts = ground_pts[ground_pts <= belief.grid_signed_m[-1]]
    band = _longest_band(ground_pts, cfg)
    weight = _novelty(pose, belief.history, cfg)
    u = belief.grid_signed_m
    ll = np.zeros_like(u)
    lt = 0.0
    if crop is not None:
        strength = min(cfg.max_pos_llr, 1.45 * math.log1p(len(crop_pts))) * (1 - cfg.p_weed)
        ll -= weight * strength * (-np.expm1(-np.maximum(0, crop - cfg.crop_margin_m - u) / .25))
    gs = ge = None
    if band is not None:
        gs, ge = float(band[0]), float(band[-1])
        span = ge - gs
        gamma = 1 / (1 + math.exp(-(span - cfg.ground_span_m) / cfg.gap_scale_m))
        strength = min(cfg.max_neg_llr, 1.45 * math.log1p(len(band))) * gamma * (1 - cfg.p_ground_fp)
        # A clipped gap cannot exclude continuation. Retain the observation
        # but apply no negative likelihood until the required strip is seen.
        if high - ge < cfg.visibility_guard_m and span < cfg.open_span_m:
            strength = 0.
        ll -= weight * strength * (-np.expm1(-np.minimum(np.maximum(0, u-gs), span+.30) / cfg.gap_decay_m))
        lt = -weight * strength * (-math.expm1(-(span+.30) / cfg.gap_decay_m))
    score = belief.contradiction_score
    events = list(belief.contradiction_events)
    prior_anchors = [v["ground_start"] for v in belief.history
                     if v["ground_start"] is not None and v["weight"] > 0]
    if crop is not None and prior_anchors:
        anchor = min(prior_anchors)
        if crop > anchor + cfg.contradiction_margin_m:
            severity = min(4.5, 1.5 + 1.2 * (crop-anchor))
            # Even a correlated view can falsify an earlier clear-ground claim.
            # Repeated correlated contradictions do not accumulate without bound.
            score = max(score, severity) if weight < 0.1 else score + weight * severity
            events.append(f"view {evidence.view_id}: crop {crop:.3f} beyond ground {anchor:.3f}")
    lp, tail = belief.log_post + ll, belief.log_tail + lt
    m = max(float(lp.max()), tail)
    z = float(np.exp(lp-m).sum()) + math.exp(tail-m)
    lp, tail = lp-m-math.log(z), tail-m-math.log(z)
    if score > belief.contradiction_score:
        f = cfg.reset_fraction
        prior_lp, prior_tail = _prior(u, cfg)
        lp = np.logaddexp(lp + math.log(1-f), prior_lp + math.log(f))
        tail = float(np.logaddexp(tail + math.log(1-f), prior_tail + math.log(f)))
    # A strip clipped by the visibility limit may be an internal planting gap.
    # Keep its likelihood and provenance, but do not count it as confirmation
    # support without the inherited horizon guard beyond the strip.
    confirmable = (ge is not None and (high - ge >= cfg.visibility_guard_m
                                      or ge - gs >= cfg.open_span_m)
                   and ge - gs >= cfg.min_confirmation_span_m)
    record = dict(view_id=int(evidence.view_id), pose=list(pose), weight=weight, crop=crop,
                  ground_start=gs, ground_end=ge, ground_confirmable=bool(confirmable),
                  vis_end=high, oblique=bool(oblique),
                  occlusion_bins=list(evidence.possible_occlusion_bins))
    return RowLongitudinalBelief(belief.row_id, d, u.copy(), lp, tail, cfg,
                                 belief.history + [record], score, events)
