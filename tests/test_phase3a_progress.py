import numpy as np
from experiments.phase3a.evaluation.progress import aisle_metrics


def test_second_unvisited_aisle_counts_as_zero():
    mission = [{"phase": phase, "action": action} for phase, action in
               [("row","rotate"), ("row","drive"), ("headland","rotate"), ("row","drive")]]
    events = [dict(event="waypoint_started", sim_stamp_ns=0, waypoint_sequence=1),
              dict(event="mission_failed", sim_stamp_ns=2)]
    result = aisle_metrics(mission, [[-2,0,0],[2,0,0],[2,1,3.14],[-2,1,3.14]],
                           events, np.arange(3), np.array([[-2,0,0],[0,0,0],[2,0,0]]), (-1,1))
    assert result["fractions"] == [1,0]
    assert result["mean"] == .5
    assert result["drive_heading_rmse_deg"] == 0
