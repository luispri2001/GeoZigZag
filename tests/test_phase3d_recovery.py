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


def test_empty_global_arm_preserves_retries():
    local = '<ClearEntireCostmap service_name="local_costmap/clear_entirely_local_costmap"/>'
    glob = '<ClearEntireCostmap service_name="global_costmap/clear_entirely_global_costmap"/>'
    xml = f'<root><RateController hz="1.0"/>{local}{local}{glob}{glob}</root>'
    tree = ET.fromstring(recovery_tree(xml, empty_global=True))
    assert len(tree.findall("Wait")) == 4
    assert tree.find("RateController").get("hz") == "1.0"
