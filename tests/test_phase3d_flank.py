import math
from experiments.phase3b.flank import Flank

FIT = dict(angle_rad=0, offsets_m=[-1, 0, 1], spans_m=[[2, 16]]*3, reliable=True)


def test_progress_depends_on_new_observations_and_safe_return():
    path = Flank.begin(FIT, [0, -.8, 0])
    def act(pose, confirmed=False, safe=True, budget=20):
        return path.action(dict(pose=pose, local=[]), FIT,
                           dict(status="confirmed_observed" if confirmed else "indeterminate"),
                           budget, gate=lambda pts, d: dict(safe=safe))
    assert act([0, -.8, 0])["turn_rad"] == -math.pi / 2
    assert act([0, -.8, -math.pi / 2])["step_m"] == .85
    assert act([0, -2, 0], safe=False)["reason"] == "unobservable_exterior_path"
    assert act([0, -2, 0])["step_m"] == .85
    assert act([6, -2, 0], budget=6)["reason"] == "insufficient_round_trip_budget"
    assert act([6, -2, 0], True)["turn_rad"] == math.pi
    assert act([6, -2, math.pi], True)["step_m"] == .85
    assert act([.1, -2, math.pi], True)["complete"]
