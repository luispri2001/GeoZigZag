"""Pure offline checks for the Goal 0 diagnostic."""
import math

import numpy as np
import pytest

from .goal_zero import command_summary, compare_pose, log_events, nearest_indices, wall_to_sim


def test_nearest_and_wrap():
    assert nearest_indices([0, 10, 20], [1, 5, 6, 25]).tolist() == [0, 0, 1, 2]
    result = compare_pose([(100, 1, 2, math.pi - 0.01)],
                          [(100, 0, 0, -math.pi + 0.01)], [1, 2], [1, 2, math.pi])
    assert result["matched"] == 1
    assert result["localization_distance_m"]["max"] == 0
    assert result["localization_yaw_abs_deg"]["max"] == pytest.approx(math.degrees(0.02))
    assert result["truth_goal_distance_m"]["min"] == 0


def test_no_false_truth_match():
    result = compare_pose([(30_000_000, 0, 0, 0)], [(0, 0, 0, 0)], [0, 0], [0, 0, 0])
    assert result == {"matched": 0, "unmatched": 1}


def test_clock_mapping_and_events():
    assert wall_to_sim(15, 10, 20, 100, 200) == 150
    with pytest.raises(ValueError):
        wall_to_sim(15, 20, 10, 100, 200)
    log = """[INFO] [10.000] Begin navigating from current location
[INFO] [11.000] Received request to clear entirely the local_costmap
[WARN] [12.000] [follow_path] [ActionServer] Aborting handle.
[ERROR] [13.000] Failed to get result for follow_path
[INFO] [14.000] Client requested to cancel"""
    assert [label for _, label in log_events(log)] == [
        "navigate_begin", "local_clear", "follow_path_abort", "follow_path_result_error", "cancel"
    ]


def test_commands_are_counted_after_clear_only():
    rows = [(10, 1, 0, 0), (20, 0, 0, 0), (30, 0, 0, -0.5)]
    assert command_summary(rows, 20)["nonzero_after_clear"] == 1
    assert command_summary(rows, 20)["max_angular_after_clear_rps"] == 0.5
    assert command_summary(rows, None)["after_clear"] is None
