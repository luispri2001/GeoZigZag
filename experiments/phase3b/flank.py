"""Sensor-driven exterior observation decisions for the simulation survey."""

import math
from dataclasses import dataclass

from .active_safety import SWEPT_RADIUS_M, check


@dataclass
class Flank:
    heading: float
    edge: float
    side: int
    home: float
    rows: int
    phase: str = "seek_exterior"

    @classmethod
    def begin(cls, fit, pose):
        a = fit["angle_rad"]
        x, y = pose[:2]
        q = y * math.cos(a) - x * math.sin(a)
        offsets = fit["offsets_m"]
        side = -1 if abs(q - offsets[0]) < abs(q - offsets[-1]) else 1
        return cls(a, offsets[0 if side < 0 else -1], side,
                   x * math.cos(a) + y * math.sin(a), len(offsets))

    def action(self, view, fit, endpoint, remaining, *, gate=check, **limits):
        x, y, yaw = view["pose"]
        c, s = math.cos(self.heading), math.sin(self.heading)
        progress = x * c + y * s - self.home
        clearance = self.side * (y * c - x * s - self.edge)
        if (len(fit.get("offsets_m", [])) != self.rows or not fit.get("reliable")
                or abs(math.remainder(fit["angle_rad"] - self.heading, math.tau)) > math.radians(3)):
            return dict(reason="unstable_exterior_geometry")
        if self.phase == "seek_exterior":
            if min(span[0] for span in fit["spans_m"]) - self.home < SWEPT_RADIUS_M + .3:
                return dict(reason="insufficient_near_headland")
            if clearance >= .85:
                self.phase = "inspect"
        if self.phase == "inspect" and endpoint["status"] == "confirmed_observed":
            self.phase = "return"
        if self.phase == "return" and progress <= .18:
            return dict(reason="returned", complete=True)
        if self.phase != "seek_exterior" and clearance < SWEPT_RADIUS_M + .25:
            return dict(reason="lost_exterior_margin")
        if self.phase == "seek_exterior":
            target = self.heading + self.side * math.pi / 2
            distance = min(.85, 1.12 - clearance)
        elif self.phase == "inspect":
            target = self.heading
            distance = min(.85, (remaining - max(progress, 0) - .6) / 2)
        else:
            target = self.heading + math.pi
            distance = min(.85, progress)
        if distance < .17 or distance > remaining:
            return dict(reason="insufficient_round_trip_budget")
        delta = math.remainder(target - yaw, math.tau)
        if abs(delta) > .065:
            return dict(turn_rad=delta, step_m=0., reason=self.phase)
        safety = gate(view["local"], distance, **limits)
        if not safety["safe"]:
            return dict(reason="unobservable_exterior_path", safety=safety)
        return dict(turn_rad=0., step_m=distance, safety=safety, reason=self.phase)
