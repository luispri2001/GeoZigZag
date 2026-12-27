from copy import deepcopy

import pytest

from .voxel_arm import CLOUD_FRAME, CLOUD_TOPIC, make_config


def baseline():
    return {side: {side: {"ros__parameters": {
        "use_sim_time": True, "robot_base_frame": "base_link",
        "plugins": ["inflation_layer"], "inflation_layer": {"plugin": "inflation"},
    }}} for side in ("local_costmap", "global_costmap")}


def test_copy_and_layer_parameters():
    original = baseline()
    saved = deepcopy(original)
    out = make_config(original)
    assert original == saved
    for side in original:
        params = out[side][side]["ros__parameters"]
        assert params["plugins"] == ["voxel_layer", "inflation_layer"]
        source = params["voxel_layer"]["depth"]
        assert source["topic"] == CLOUD_TOPIC and source["sensor_frame"] == CLOUD_FRAME
        assert source["marking"] and source["clearing"]
        assert source["raytrace_max_range"] > source["obstacle_max_range"]


@pytest.mark.parametrize("change", ["real_time", "other_base", "other_plugins"])
def test_rejects_unexpected_baseline(change):
    data = baseline()
    p = data["local_costmap"]["local_costmap"]["ros__parameters"]
    if change == "real_time":
        p["use_sim_time"] = False
    elif change == "other_base":
        p["robot_base_frame"] = "other"
    else:
        p["plugins"].append("obstacle_layer")
    with pytest.raises(ValueError):
        make_config(data)
