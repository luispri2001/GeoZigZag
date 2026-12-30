"""Dry-run GPS coverage. No export or dispatch. Inputs are inference only."""
import numpy as np
from geozigzag.geometry import ll_to_xy
from geozigzag.robot_coverage import generate_robot_coverage
from geozigzag.recon_prob.obs_adapter import rotate
from geozigzag.recon_prob.mission_risk import MissionGeometry
from experiments.phase4a.mission_sensitivity import planner_input

OPTIONS = dict(headland_m=1.15, clearance_m=.30, row_exit_margin_m=.85,
               point_spacing_m=.50, start_corner="sw", robot_kind="skid_steer")


def diagnostic_plan(anchor, fit, basis):
    """Score the original fit envelope, including when its endpoints remain censored."""
    lo, hi = np.array(fit["spans_m"]).T
    y = np.array(fit["offsets_m"])
    psi = anchor["origin_yaw_enu_rad"] + fit["angle_rad"]
    geo = dict(geographic_anchor=anchor, row_psi_enu_rad=psi,
               s_start_m=min(lo), s_end_m=max(hi), row_offsets_m=y,
               aisles=[dict(aisle_index=i, enabled=True) for i in range(len(y)-1)])
    plan = generate_robot_coverage(**planner_input(geo, OPTIONS))
    wp = plan["waypoints"]
    xy = np.array([ll_to_xy(w["latitude"], w["longitude"], *anchor["origin_wgs84"]) for w in wp])
    sq = rotate(xy, -psi)
    pairs, kinds = [], []
    for i, (s, q) in enumerate((sq[:-1]+sq[1:])/2):
        aisle = wp[i]["phase"] == wp[i+1]["phase"] == "row"
        kinds.append("aisle" if aisle else "headland_end" if s > (min(lo)+max(hi))/2
                     else "headland_start")
        pairs.append(int(np.argmin(abs((y[1:]+y[:-1])/2-q))) if aisle else None)
    return MissionGeometry(rotate(xy, -anchor["origin_yaw_enu_rad"]-basis),
                           tuple(kinds), tuple(pairs)), plan


def posterior_fit(belief):
    """Planner envelope. Use observed support when a row is censored."""
    t = belief.transverse
    angle = t.theta_hat_rad - belief.fit["angle_rad"]
    c, s = np.cos(angle), np.sin(angle)
    if abs(angle) >= np.pi/3 or np.any(np.diff(t.y_hat_m) <= 0):
        raise ValueError("Unresolved transverse geometry")
    spans = []
    k = len(t.y_hat_m)
    for j, y in enumerate(t.y_hat_m):
        limits = []
        for e in (belief.ends[k+j], belief.ends[j]):
            u = (e.direction * e.signed_quantile(.90) if e.epistemic_state == "OBSERVED_CONFIRMED"
                 else e.max_crop_u_seen_m)
            if u is None or not np.isfinite(u):
                raise ValueError("No row support")
            limits.append(u/c + y*s)
        if limits[0] >= limits[1]:
            raise ValueError("No positive observed span")
        spans.append(limits)
    return dict(angle_rad=t.theta_hat_rad, offsets_m=t.y_hat_m*c, spans_m=spans)
