"""Blind, tagged FLU returns to compact observations in a fixed row basis."""
from dataclasses import dataclass, asdict
import math
import numpy as np
from geozigzag.auto_recon import survey_xy_to_enu
from geozigzag.geometry import ll_to_xy

LOCAL = "current_base_link_FLU_ground_relative"
SURVEY = "first_observation_base_link_FLU_ground_relative"


@dataclass(frozen=True)
class PoseEstimate:
    x_m: float
    y_m: float
    yaw_rad: float
    timestamp_s: float
    frame_id: str = "survey"
    pose_source: str = "gnss_imu"
    cov_xy_yaw: object = None


@dataclass(frozen=True)
class RowViewSummary:
    row_id: int
    side: int
    median_range_m: float
    median_u_m: float
    median_v_m: float
    n_lowband_pts: int
    u_crop_pts: tuple
    u_ground_pts: tuple
    u_vis_min_m: float
    u_vis_max_m: float
    # Sparse map. Unlisted cells inside the range are unknown.
    possible_occlusion_bins: tuple
    range_interval_m: tuple | None
    side_eff: float | None = None

    @property
    def last_crop_m(self):
        return max(self.u_crop_pts, default=None)


@dataclass(frozen=True)
class ViewRecord:
    view_id: int
    pose: PoseEstimate
    row_summaries: tuple
    incidence_yaw_offset_rad: float
    valid_depth_fraction: float
    ground_plane_residual_m: float | None
    frame_alignment_residual_m: float | None
    basis_rad: float

    def to_dict(self):
        return asdict(self, dict_factory=lambda items: {
            k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in items})

    @classmethod
    def from_dict(cls, data):
        return cls(**{**data, "pose": PoseEstimate(**data["pose"]),
                      "row_summaries": tuple(RowViewSummary(**r) for r in data["row_summaries"])})


def rotate(xy, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]])


def alignment(pose, anchor, fix, yaw):
    if anchor["datum"] != "WGS84" or anchor["frame"] != "ENU":
        raise ValueError("Invalid geographic frame")
    angle = anchor["origin_yaw_enu_rad"]
    enu = survey_xy_to_enu(pose.x_m, pose.y_m, angle)
    residual = float(np.linalg.norm(np.subtract(ll_to_xy(*fix, *anchor["origin_wgs84"]), enu)))
    dyaw = math.remainder(yaw-angle-pose.yaw_rad, math.tau)
    if not np.isfinite([residual, dyaw]).all() or abs(dyaw) > .001:
        raise ValueError("Invalid pose or yaw mismatch")
    return residual


def ground(points):
    """Check a local plane using near-zero returns in the leveled base frame."""
    xyz = points[np.abs(points[:, 2]) <= .12]
    mask = np.zeros(len(points), bool)
    if len(xyz) < 30:
        return mask, None
    a = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    coef, _, rank, _ = np.linalg.lstsq(a, xyz[:, 2], rcond=None)
    rms = float(np.sqrt(np.mean((a @ coef - xyz[:, 2])**2)))
    if rank < 3 or abs(coef[2]) > .055 or np.linalg.norm(coef[:2]) > .05:
        return mask, None
    if rms <= .055:
        mask = (np.abs(points[:, 2]) < .05) & (
            np.abs(points[:, 2] - points[:, :2] @ coef[:2] - coef[2]) <= .035)
    return mask, rms


def adapt(view_id, pose, local, points, basis_rad, offsets_m, *, local_frame,
          points_frame, valid_depth, residual_m=None, depth_limit_m=15., heading_sd_rad=.007):
    if (str(local_frame), str(points_frame), pose.frame_id) != (LOCAL, SURVEY, "survey"):
        raise ValueError("Unexpected cloud or pose frame")
    local, points = np.asarray(local, float), np.asarray(points, float)
    valid = np.asarray(valid_depth)
    loc = np.array([pose.x_m, pose.y_m])
    if (local.ndim != 2 or local.shape[1] != 3 or points.shape != local.shape or
            valid.dtype != bool or not valid.size or valid.sum() != len(local) or
            not np.isfinite([*loc, pose.yaw_rad, pose.timestamp_s, basis_rad, depth_limit_m,
                             *offsets_m]).all() or depth_limit_m <= 0 or
            not np.isfinite(local).all() or not np.isfinite(points).all() or
            not np.allclose(rotate(local[:, :2], pose.yaw_rad)+loc, points[:, :2],
                            rtol=0, atol=1e-4) or
            not np.allclose(local[:, 2], points[:, 2], rtol=0, atol=1e-4)):
        raise ValueError("Inconsistent local, survey or valid-depth records")
    if not math.isfinite(heading_sd_rad) or heading_sd_rad < 0:
        raise ValueError("Invalid heading uncertainty")
    yaw_sd = .007
    if pose.cov_xy_yaw is not None:
        cov = np.asarray(pose.cov_xy_yaw)
        yaw_sd = math.sqrt(float(cov[2] if cov.ndim == 1 else cov[2, 2]))
    camera = rotate(loc, -basis_rad)
    incidence = math.remainder(pose.yaw_rad-basis_rad, math.tau)
    distance = np.linalg.norm(local[:, :2], axis=1)
    keep = (distance < depth_limit_m) & (local[:, 0] > 0)
    distance = distance[keep]
    u, q = rotate(points[keep, :2], -basis_rad).T
    z = local[keep, 2]
    soil, rms = ground(local[keep])
    band = (z >= .05) & (z <= .36)
    summaries = []
    if np.any(np.diff(offsets_m) <= .36):
        raise ValueError("Ambiguous row association")
    for i, y in enumerate(offsets_m):
        near = abs(q-y) < .18
        crop = band & near
        # Reject isolated hits. Retain the actual positions across separated runs.
        bins, index, count = np.unique(np.floor(u[crop]*10), return_inverse=True,
                                       return_counts=True)
        support = np.flatnonzero(crop)[count[index] >= 2]
        observed = u[support]
        # A yaw error can shift the row corridor into bare aisle soil.
        drift = 2*abs(u-camera[0])*math.hypot(yaw_sd, heading_sd_rad)
        floor = u[soil & (abs(q-y) < .12) & (abs(q-y)+drift < .18)
                  & ~np.isin(np.floor(u*10), bins)]
        occluded = np.unique(np.floor(u[near & (z > .36)]*10)).astype(int)
        delta = depth_limit_m**2 - (camera[1]-y)**2
        span = tuple(map(float, camera[0]+np.array([-1, 1])*math.sqrt(delta))) if delta > 0 else None
        # Range is a necessary visibility condition, never a free-space mask.
        bounds = list(span or (float(camera[0]), float(camera[0])))
        c = math.cos(incidence)
        if abs(c) > 1e-8:
            edge = camera[0] - (y-camera[1])*math.tan(incidence)
            if c > 0:
                bounds[0] = max(bounds[0], float(edge))
            else:
                bounds[1] = min(bounds[1], float(edge))
        if bounds[0] > bounds[1]:
            bounds = [float(camera[0])]*2
        returns = np.concatenate((observed, floor))
        def median(values):
            return float(np.median(values[support])) if len(support) else 0.
        summaries.append(RowViewSummary(
            i, int(np.sign(camera[1]-y)), median(distance), median(u), median(q),
            len(support), tuple(map(float, observed)), tuple(map(float, floor)),
            min(bounds[0], float(returns.min())) if len(returns) else bounds[0],
            max(bounds[1], float(returns.max())) if len(returns) else bounds[1],
            tuple(map(int, occluded)), span, float(np.clip((camera[1]-y)/.25, -1., 1.))))
    return ViewRecord(view_id, pose, tuple(summaries), incidence, float(valid.mean()),
                      rms, residual_m, basis_rad)
