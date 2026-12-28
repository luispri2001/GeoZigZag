"""Inject faults through Humble message types. No DDS context or live nodes."""

from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import rclpy
import rclpy.node
from rclpy.time import Time
from nav2_simple_commander import robot_navigator as commander
from sensor_msgs.msg import NavSatFix
from geozigzag import nav2_gps_executor as nav


@pytest.mark.parametrize(
    "fault",
    ["ok", "rejection", "missed", "loss", "transient", "stale", "exception", "cancel", "wrong_axes"],
)
def test_humble_mission(monkeypatch, tmp_path, fault):
    helper, navigator = Mock(), Mock()
    monkeypatch.setattr(rclpy, "init", Mock())
    monkeypatch.setattr(rclpy, "try_shutdown", Mock())
    monkeypatch.setattr(rclpy.node, "Node", Mock(return_value=helper))
    monkeypatch.setattr(commander, "BasicNavigator", Mock(return_value=navigator))
    clock = helper.get_clock.return_value
    clock.now.return_value = Time(seconds=10)
    response = NS(current_state=NS(label="active"), map_point=NS(x=1.0, y=2.0))
    future = helper.create_client.return_value.call_async.return_value
    future.done.return_value = True
    def convert(request):
        if hasattr(request, "ll_point") and fault != "wrong_axes":
            ll = request.ll_point
            x, y = nav.ll_to_xy(ll.latitude, ll.longitude, 42., -5.)
            return NS(map_point=NS(x=1. + x, y=2. + y))
        return response

    future.result.side_effect = lambda: convert(helper.create_client.return_value.call_async.call_args.args[0])
    navigator.getFeedback.return_value = None
    navigator.followWaypoints.return_value = fault != "rejection"
    navigator.isTaskComplete.side_effect = (
        [True] if fault in ("ok", "missed") else [False, True]
    )
    navigator.getResult.return_value = (
        commander.TaskResult.SUCCEEDED
        if fault in ("ok", "missed")
        else commander.TaskResult.CANCELED
    )
    navigator.result_future.result.return_value.result.missed_waypoints = (
        [0] if fault == "missed" else []
    )
    injected = False

    def spin(*args, **kwargs):
        nonlocal injected
        msg = NavSatFix()
        msg.header.stamp = Time(seconds=10).to_msg()
        if navigator.followWaypoints.called:
            if fault == "loss" or (fault == "transient" and not injected):
                msg.status.status = -1
            if fault == "stale":
                msg.header.stamp = Time(seconds=8).to_msg()
            if fault == "exception":
                raise OSError("injected callback error")
            if fault == "cancel":
                nav.signal.getsignal(nav.signal.SIGTERM)(None, None)
            injected = True
        helper.create_subscription.call_args.args[2](msg)

    monkeypatch.setattr(rclpy, "spin_once", spin)
    path = tmp_path / "waypoints.yaml"
    path.write_text("waypoints: [{latitude: 42, longitude: -5, yaw: 0}]")
    result = nav.execute_nav2_gps_mission(path, tmp_path, use_sim_time=False)
    if fault == "wrong_axes":
        assert result["status"] == "FAILED" and "ENU" in result["reason"]
        navigator.followWaypoints.assert_not_called()
        helper.destroy_node.assert_called_once()
        return
    if fault in ("loss", "transient", "stale"):
        assert "GNSS" in result["reason"]
    assert result["status"] == {"ok": "MISSION_COMPLETE", "cancel": "CANCELLED"}.get(
        fault, "FAILED"
    )
    assert result["completed_goals"] == int(fault == "ok")
    assert navigator.cancelTask.call_count == int(
        fault in ("loss", "transient", "stale", "exception", "cancel")
    )
    assert result["goals_map"][0]["source_indices"] == [0]
    assert result["dispatch_ns"] == 10_000_000_000
    assert result["accepted"] is (fault != "rejection")
    assert result["goals_map"][0]["quaternion_xyzw"] == [0.0, 0.0, 0.0, 1.0]
    helper.destroy_node.assert_called_once()
