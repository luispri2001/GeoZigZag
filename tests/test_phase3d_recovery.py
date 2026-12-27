import xml.etree.ElementTree as ET
import pytest
from experiments.phase3d.recovery import recovery_tree


def test_recovery_keeps_global_clear_and_progress_retries():
    local = '<ClearEntireCostmap service_name="local_costmap/clear_entirely_local_costmap"/>'
    xml = f'<root><RateController hz="1.0"><ComputePathToPose/></RateController>{local}<RecoveryNode number_of_retries="1"><FollowPath/>{local}</RecoveryNode><ClearEntireCostmap service_name="global"/></root>'
    for distance in (False, True):
        tree = ET.fromstring(recovery_tree(xml, distance))
        assert len(tree.findall(".//Wait")) == 2
        assert tree.find(".//ClearEntireCostmap").get("service_name") == "global"
        assert tree.find("./RecoveryNode/FollowPath") is not None
        assert tree.find("./DistanceController/ComputePathToPose" if distance else "./RateController/ComputePathToPose") is not None
    with pytest.raises(ValueError):
        recovery_tree("<root/>")
