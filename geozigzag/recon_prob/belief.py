"""Incremental endpoint updates and cached sufficient observations for shared fit."""
from dataclasses import replace
import math
import numpy as np
from .obs_adapter import ViewRecord
from .transverse import update_transverse_belief, TransverseConfig
from .longitudinal import RowEvidence, init_belief, update_belief, LongitudinalConfig
from .mission_risk import RiskGeometry


class Belief:
    def __init__(self, fit, transverse=TransverseConfig(), longitudinal=LongitudinalConfig()):
        self.fit = dict(angle_rad=float(fit["angle_rad"]), offsets_m=list(fit["offsets_m"]))
        self.records = []
        self.transverse = None
        self.t_config = transverse
        self.l_config = longitudinal
        self.ends = [init_belief(i, longitudinal, direction=d) for d in (1, -1)
                     for i in range(len(self.fit["offsets_m"]))]

    def append(self, view, refresh=True):
        if (view.basis_rad != self.fit["angle_rad"] or view.pose.frame_id != "survey" or
                [r.row_id for r in view.row_summaries] != list(range(len(self.ends)//2)) or
                (self.records and (view.view_id <= self.records[-1].view_id or
                 view.pose.timestamp_s < self.records[-1].pose.timestamp_s))):
            raise ValueError("Row, frame or chronological mismatch")
        p = view.pose
        updated = []
        for b in self.ends:
            r = view.row_summaries[b.row_id]
            e = RowEvidence(b.row_id, view.view_id, (p.x_m, p.y_m, p.yaw_rad),
                            r.u_crop_pts, r.u_ground_pts, r.u_vis_min_m, r.u_vis_max_m,
                            b.direction, view.incidence_yaw_offset_rad,
                            view.ground_plane_residual_m,
                            possible_occlusion_bins=r.possible_occlusion_bins)
            updated.append(update_belief(b, e))
        self.ends = updated
        self.records.append(view)
        self.transverse = None
        if refresh:
            self.refresh()

    def refresh(self):
        views = [replace(v, row_summaries=tuple(
            r for r in v.row_summaries if r.side and r.n_lowband_pts >= 3))
            for v in self.records]
        if any(v.row_summaries for v in views):
            self.transverse = update_transverse_belief(views, self.fit, self.t_config)
        return self.transverse

    def geometry(self, omission=0.):
        t = self.transverse
        k = len(self.ends)//2
        def pmfs(group, step):
            return (tuple(b.u_grid_m[::step] for b in group),
                    tuple(np.exp(b.log_post[::step]) for b in group),
                    np.array([math.exp(b.log_tail) for b in group]))
        return RiskGeometry(t.theta_hat_rad-self.fit["angle_rad"], 0., t.y_hat_m,
                            t.cov_theta_y, *pmfs(self.ends[:k], 1),
                            *pmfs(self.ends[k:], -1), omission)

    def to_dict(self):
        from dataclasses import asdict
        return dict(version=1, fit=self.fit, observations=[v.to_dict() for v in self.records],
                    transverse=asdict(self.t_config), longitudinal=asdict(self.l_config))

    @classmethod
    def from_dict(cls, state):
        if state["version"] != 1:
            raise ValueError("Unknown schema")
        obj = cls(state["fit"], TransverseConfig(**state["transverse"]),
                  LongitudinalConfig(**state["longitudinal"]))
        for v in state["observations"]:
            obj.append(ViewRecord.from_dict(v), refresh=False)
        obj.refresh()
        return obj
