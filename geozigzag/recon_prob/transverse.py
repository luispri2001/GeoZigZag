"""Joint, bias-aware transverse inference from cached survey-frame features.

The model is linearized in the deterministic fit's fixed coordinate basis.
Covariance describes [dtheta, v_1, ..., v_K] at u_ref=0. No calibration
is inferred from the current survey. See TRANSVERSE.md for assumptions.
"""
from dataclasses import dataclass, field
import math
import numpy as np


@dataclass(frozen=True)
class TransverseConfig:
    b0_mean: float = .008
    b0_sd: float = .020
    b1_mean: float = .0024
    b1_sd: float = .002
    row_bias_sd: float = .012
    view_sd: float = .015
    ale_sd: float = .020
    range_sd_per_m: float = .0025
    pose_v_fallback: float = .020
    pose_yaw_fallback: float = .007
    persistent_v_sd: float = .012
    persistent_yaw_sd: float = .007
    xy_scale: float = .65
    yaw_scale: float = .25
    min_weight: float = 0.
    stationary_xy_m: float = .10
    stationary_yaw_rad: float = .04
    gross_residual_z: float = 4.5
    conformal_scale_kappa: float | None = None
    conformal_floor_m: float = 0.
    residual_alarm: float = 3.


@dataclass
class TransverseBelief:
    theta_hat_rad: float
    y_hat_m: np.ndarray
    u_ref_m: float
    b0_hat_m: float
    b1_hat_m_per_m: float
    cov_theta_y: np.ndarray
    conformal_scale_kappa: float | None
    conformal_floor_m: float
    sides_seen_per_row: list
    chi2_reduced: float
    diagnostics: dict = field(default_factory=dict)


def world_max_score(truth, mean, sd):
    """One maximum standardized absolute error per independent world."""
    a, b, s = (np.asarray(x, dtype=float) for x in (truth, mean, sd))
    if a.shape != b.shape or a.shape != s.shape or not a.size:
        raise ValueError("Expected matching, nonempty arrays")
    if not all(np.isfinite(x).all() for x in (a, b, s)) or np.any(s <= 0):
        raise ValueError("Finite values and positive standard deviations required")
    return float(np.max(np.abs(a - b) / s))


def group_conformal_scale(world_scores, alpha=.05):
    """Finite-sample split-conformal order statistic, or None if unavailable."""
    if not 0 < alpha < 1:
        raise ValueError("alpha must lie in (0, 1)")
    scores = np.asarray(world_scores, dtype=float)
    if scores.ndim != 1 or not np.isfinite(scores).all() or np.any(scores < 0):
        raise ValueError("Expected finite nonnegative world scores")
    rank = math.ceil((len(scores) + 1) * (1 - alpha))
    if rank > len(scores):
        return None
    return float(np.sort(scores)[rank - 1])


def _pose_cov(pose, normal, cfg):
    cov = pose.cov_xy_yaw
    if cov is None:
        return np.diag([cfg.pose_v_fallback**2, cfg.pose_v_fallback**2,
                        cfg.pose_yaw_fallback**2])
    cov = np.asarray(cov, dtype=float)
    if cov.shape == (3,):
        cov = np.diag(cov)
    if (cov.shape != (3, 3) or not np.isfinite(cov).all()
            or not np.allclose(cov, cov.T) or np.linalg.eigvalsh(cov).min() < -1e-12):
        raise ValueError("Pose covariance must be finite symmetric PSD (3,3) or variances")
    return cov


def _distance(a, b, cfg):
    dyaw = math.atan2(math.sin(a.yaw_rad-b.yaw_rad), math.cos(a.yaw_rad-b.yaw_rad))
    return math.hypot(math.hypot(a.x_m-b.x_m, a.y_m-b.y_m)/cfg.xy_scale,
                      dyaw/cfg.yaw_scale)


def update_transverse_belief(views, det_fit, cfg=None):
    """Recompute a tempered posterior from cached views in acquisition order.

    det_fit is the Phase 3D fit dictionary plus optional u_ref_m (must be 0).
    View row IDs must index offsets_m. Duplicate poses contribute no information.
    """
    cfg = cfg or TransverseConfig()
    if any(not math.isfinite(x) or x <= 0 for x in
           (cfg.b0_sd, cfg.b1_sd, cfg.row_bias_sd, cfg.ale_sd, cfg.view_sd,
            cfg.xy_scale, cfg.yaw_scale, cfg.pose_v_fallback, cfg.pose_yaw_fallback,
            cfg.persistent_v_sd, cfg.persistent_yaw_sd, cfg.stationary_xy_m,
            cfg.stationary_yaw_rad, cfg.gross_residual_z, cfg.residual_alarm)):
        raise ValueError("Positive finite model scales required")
    if (not 0 <= cfg.min_weight <= 1 or not math.isfinite(cfg.range_sd_per_m)
            or cfg.range_sd_per_m < 0 or not math.isfinite(cfg.b0_mean)
            or not math.isfinite(cfg.b1_mean)):
        raise ValueError("Invalid weight or range noise")
    if cfg.conformal_scale_kappa is not None and (
            not math.isfinite(cfg.conformal_scale_kappa) or cfg.conformal_scale_kappa <= 0):
        raise ValueError("Invalid conformal multiplier")
    if not math.isfinite(cfg.conformal_floor_m) or cfg.conformal_floor_m < 0:
        raise ValueError("Invalid conformal floor")
    theta = float(det_fit["angle_rad"])
    offsets = np.asarray(det_fit["offsets_m"], dtype=float)
    if (not math.isfinite(theta) or offsets.ndim != 1 or len(offsets) < 2
            or not np.isfinite(offsets).all() or np.any(np.diff(offsets) <= 0)
            or float(det_fit.get("u_ref_m", 0.)) != 0.):
        raise ValueError("Expected ordered finite offsets and zero reference")
    views = list(views)
    if not views:
        raise ValueError("No views")
    k = len(offsets)
    # phi = [dtheta, v[0:k], b0, b1, db[0:k]]
    p = 2*k + 3
    mu0 = np.zeros(p)
    mu0[1:1+k] = offsets
    mu0[1+k:3+k] = [cfg.b0_mean, cfg.b1_mean]
    sd = np.r_[math.pi/4, np.full(k, 10.), cfg.b0_sd, cfg.b1_sd,
               np.full(k, cfg.row_bias_sd)]
    precision = np.diag(1 / sd**2)
    rhs = precision @ mu0
    normal = np.array([-math.sin(theta), math.cos(theta)])
    direction = np.array([math.cos(theta), math.sin(theta)])
    sides = np.zeros((k, 2), dtype=int)
    seen_poses = []
    ids = set()
    blocks = []
    checks = []
    weights = []
    data_h = []
    for view in views:
        if view.view_id in ids:
            raise ValueError("Duplicate view ID")
        ids.add(view.view_id)
        pose = view.pose
        if not np.isfinite([pose.x_m, pose.y_m, pose.yaw_rad]).all():
            raise ValueError("Nonfinite pose")
        pose_cov = _pose_cov(pose, normal, cfg)
        rows = list(view.row_summaries)
        if not rows:
            weights.append(0.)
            continue
        dist = min((_distance(pose, old, cfg) for old in seen_poses), default=float("inf"))
        # Treat stationary localization jitter as one viewpoint. Compare with
        # accepted representatives so repeated jitter cannot accumulate weight.
        def stationary(old):
            dyaw = math.atan2(math.sin(pose.yaw_rad-old.yaw_rad),
                              math.cos(pose.yaw_rad-old.yaw_rad))
            return (math.hypot(pose.x_m-old.x_m, pose.y_m-old.y_m) <= cfg.stationary_xy_m
                    and abs(dyaw) <= cfg.stationary_yaw_rad)
        w = 0. if any(stationary(old) for old in seen_poses) else max(
            cfg.min_weight, -math.expm1(-.5 * dist**2))
        weights.append(w)
        if w > 0:
            seen_poses.append(pose)
        H = np.zeros((len(rows), p))
        y = np.zeros(len(rows))
        J = np.zeros((len(rows), 3))
        noise = np.zeros(len(rows))
        row_ids = set()
        for i, row in enumerate(rows):
            j, side, r = row.row_id, row.side, row.median_range_m
            if getattr(row, "side_eff", None) is not None:
                side = row.side_eff
            elif side not in (-1, 1):
                raise ValueError("Missing incidence weight for ambiguous side")
            u, v = row.median_u_m, row.median_v_m
            if (not isinstance(j, (int, np.integer)) or not 0 <= j < k or j in row_ids
                    or not -1 <= side <= 1 or not np.isfinite([r, u, v]).all()
                    or r < 0 or row.n_lowband_pts <= 0):
                raise ValueError("Invalid transverse row summary")
            row_ids.add(j)
            if w > 0 and abs(side) >= .5:
                sides[j, int(side > 0)] += 1
            H[i, 0] = u
            H[i, 1+j] = 1.
            H[i, 1+k:3+k] = [side, side*r]
            H[i, 3+k+j] = side
            y[i] = v
            # Pose yaw lever is signed longitudinal displacement from the pose.
            lever = u - np.dot(direction, [pose.x_m, pose.y_m])
            J[i] = [normal[0], normal[1], lever]
            noise[i] = cfg.ale_sd**2 + (cfg.range_sd_per_m*r)**2
        R = np.diag(noise) + cfg.view_sd**2 * np.ones((len(rows), len(rows))) + J @ pose_cov @ J.T
        checks.append((H, y, np.sqrt(np.diag(R))))
        if w == 0:
            continue
        inv_r = np.linalg.solve(R, np.eye(len(rows)))
        precision += w * H.T @ inv_r @ H
        rhs += w * H.T @ inv_r @ y
        blocks.append((H, y, inv_r, w))
        data_h.append(H)
    if not blocks:
        raise ValueError("No usable transverse evidence")
    cov = np.linalg.solve(precision, np.eye(p))
    mu = np.linalg.solve(precision, rhs)
    # Persistent survey/heading error is common to all views and cannot average out.
    joint = cov[:k+1, :k+1].copy()
    joint[0, 0] += cfg.persistent_yaw_sd**2
    joint[1:, 1:] += cfg.persistent_v_sd**2
    joint = (joint + joint.T) / 2
    n = sum(w * len(y) for H, y, inv_r, w in blocks)
    residual = sum(w * float((y-H@mu) @ inv_r @ (y-H@mu))
                   for H, y, inv_r, w in blocks)
    # Effective degrees of freedom of the regularized linear smoother.
    information = precision - np.diag(1 / sd**2)
    dof = max(1., n - float(np.trace(cov @ information)))
    chi2 = residual / dof
    # Correlated views do not add degrees of freedom, but their disagreement
    # remains a useful alarm even when their information weight is zero.
    max_residual_z = max(float(np.max(np.abs(y-H@mu) / sd_obs))
                         for H, y, sd_obs in checks)
    rank = int(np.linalg.matrix_rank(np.vstack(data_h)))
    flags = []
    # The shared bias column equals the sum of row-bias columns.
    if rank < p-1:
        flags.append("DATA_NONIDENTIFIABLE")
    unilateral = [j for j in range(k) if not np.all(sides[j] > 0)]
    if unilateral:
        flags.append("UNILATERAL_ROWS")
    theta_bias_corr = float(cov[0, 2+k] / math.sqrt(cov[0, 0] * cov[2+k, 2+k]))
    if chi2 > cfg.residual_alarm or max_residual_z > cfg.gross_residual_z:
        flags.append("UNCALIBRATED_RESIDUAL")
    if cfg.conformal_scale_kappa is None:
        flags.append("UNCALIBRATED")
    # Conformal scaling must reach downstream geometry and risk consumers.
    # The metric floor applies to lateral offsets, not to the angle in radians.
    if cfg.conformal_scale_kappa is not None:
        joint *= cfg.conformal_scale_kappa**2
    joint[1:, 1:] += np.eye(k) * cfg.conformal_floor_m**2
    diagnostics = dict(calibrated=cfg.conformal_scale_kappa is not None,
                       flags=flags, data_rank=rank, parameter_count=p,
                       precision_condition=float(np.linalg.cond(precision)),
                       view_weights=weights, effective_views=float(sum(weights)),
                       residual_dof=dof, unilateral_rows=unilateral,
                       theta_bias_slope_correlation=theta_bias_corr,
                       max_residual_z=max_residual_z)
    return TransverseBelief(
        math.atan2(math.sin(theta+mu[0]), math.cos(theta+mu[0])),
        mu[1:1+k].copy(), 0., float(mu[1+k]), float(mu[2+k]), joint,
        cfg.conformal_scale_kappa, cfg.conformal_floor_m,
        [tuple(map(int, x)) for x in sides], float(chi2), diagnostics)


def conservative_transverse_fallback(det_fit, *, reason="NONIDENTIFIABLE",
                                     angle_sd_rad=math.radians(3),
                                     row_sd_m=.10, shared_sd_m=.05):
    """Return a diagnostic-only broad belief for an unusable fit.

    These illustrative scales are not calibrated bounds. The result explicitly
    has no conformal calibration and must never authorize COMMIT. It preserves
    the deterministic geometry only for inspection.
    """
    theta = float(det_fit["angle_rad"])
    offsets = np.asarray(det_fit["offsets_m"], dtype=float)
    if (not math.isfinite(theta) or offsets.ndim != 1 or len(offsets) < 2
            or not np.isfinite(offsets).all() or np.any(np.diff(offsets) <= 0)
            or float(det_fit.get("u_ref_m", 0.)) != 0.
            or not all(math.isfinite(x) and x > 0 for x in
                       (angle_sd_rad, row_sd_m, shared_sd_m))):
        raise ValueError("Invalid fallback geometry or uncertainty")
    k = len(offsets)
    covariance = np.zeros((k+1, k+1))
    covariance[0, 0] = angle_sd_rad**2
    covariance[1:, 1:] = np.eye(k) * row_sd_m**2 + shared_sd_m**2
    return TransverseBelief(
        theta, offsets.copy(), 0., float("nan"), float("nan"), covariance,
        None, 0., [(0, 0)] * k, float("inf"),
        {"calibrated": False, "commit_allowed": False,
         "flags": ["FALLBACK_UNCALIBRATED", str(reason)]})
