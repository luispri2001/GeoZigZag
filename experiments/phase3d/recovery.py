"""Generate isolated simulation variants of the installed Humble recovery tree."""

from pathlib import Path
import xml.etree.ElementTree as ET

TREE = Path("/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml")


def recovery_tree(source, distance_replan=False, empty_global=False):
    root = ET.fromstring(source)
    local = [n for n in root.iter("ClearEntireCostmap")
             if n.get("service_name") == "local_costmap/clear_entirely_local_costmap"]
    if len(local) != 2:
        raise ValueError("Unexpected local clear structure")
    # Inflation-only costmaps have no observations to clear. Preserve both
    # recovery branches, retry budgets and all collision/progress checks.
    if empty_global:
        global_nodes = [n for n in root.iter("ClearEntireCostmap")
                        if n.get("service_name") == "global_costmap/clear_entirely_global_costmap"]
        if len(global_nodes) != 2:
            raise ValueError("Unexpected global clear structure")
        local.extend(global_nodes)
    for node in local:
        node.clear()
        node.tag = "Wait"
        node.set("wait_duration", "1")
    if distance_replan:
        (rate,) = root.iter("RateController")
        rate.tag = "DistanceController"
        rate.attrib = {"distance": "0.15"}
    return ET.tostring(root, encoding="unicode")


def configure(config, run, arm):
    import yaml
    params = yaml.safe_load(config)
    for name in ("local_costmap", "global_costmap"):
        if params[name][name]["ros__parameters"]["plugins"] != ["inflation_layer"]:
            raise ValueError("Empty-map diagnostic requires inflation-only maps")
    path = run / "recovery.xml"
    source = TREE.read_bytes()
    (run / "installed_tree.xml").write_bytes(source)
    path.write_text(recovery_tree(source, arm.startswith("distance"), arm.endswith("-both")))
    marker = "\nbt_navigator:\n  ros__parameters:\n"
    if config.count(marker) != 1:
        raise ValueError("Unexpected BT configuration")
    return config.replace(marker, marker + f'    default_nav_to_pose_bt_xml: "{path}"\n')
