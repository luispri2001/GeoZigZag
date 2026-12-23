import numpy as np
import pytest
from experiments.phase3d.footprint import gaps, model


def test_offset_and_rotated_footprint(tmp_path):
    xml = b"""<robot><link name="base_link"/><link name="body"/>
    <joint type="fixed"><parent link="base_link"/><child link="body"/>
    <origin xyz=".1 0 0"/></joint><link name="dummy"/></robot>"""
    body = b'<link name="body"><collision><geometry><box size=".4 .2 .1"/></geometry></collision></link>'
    fp = model(xml.replace(b'<link name="body"/>', body), tmp_path)
    gap, idx = gaps(
        np.array([[0, 0, 0], [0, 0, np.pi / 2]]),
        np.array([[0, 0.29]]),
        np.array([0.01]),
        fp["xy"],
    )
    assert gap == pytest.approx([0.18, -0.02])
    assert list(idx) == [0, 0]


def test_record_contract():
    from experiments.phase3d.navigation import record_args, TOPICS

    args = record_args("bag")
    assert "--use-sim-time" in args and "-a" not in args
    assert {
        "/plan",
        "/received_global_plan",
        "/lookahead_collision_arc",
        "/global_odom",
        "/wildboar_sim/odom",
        "/cmd_vel_nav",
        "/wildboar_sim/cmd_vel",
        "/tf",
    } <= set(args)
    assert all("truth" not in topic and "gazebo" not in topic for topic in TOPICS)


def test_offline_cdr_streams(tmp_path):
    import sqlite3
    from nav_msgs.msg import Odometry, Path
    from geometry_msgs.msg import PoseStamped, Twist
    from rclpy.serialization import serialize_message
    from experiments.phase3d.diagnose import extract, compare
    from experiments.phase3d.navigation import TOPICS

    db = tmp_path / "test.db3"
    with sqlite3.connect(db) as conn:
        conn.executescript(
            "create table topics(id integer,name text,type text); create table messages(id integer primary key, topic_id integer,timestamp integer,data blob);"
        )

        def add(topic, msg, stamp):
            n = list(TOPICS).index(topic)
            conn.execute(
                "insert into topics select ?,?,? where not exists(select 1 from topics where id=?)",
                (n, topic, TOPICS[topic], n),
            )
            conn.execute(
                "insert into messages(topic_id,timestamp,data) values(?,?,?)",
                (n, stamp, serialize_message(msg)),
            )

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp.sec = 1
        for x, y in [(0.0, 0.0), (0.5, 0.1), (1.0, 0.0)]:
            p = PoseStamped()
            p.pose.position.x = x
            p.pose.position.y = y
            path.poses.append(p)
        add("/plan", path, 10**9)
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.header.stamp.sec = 1
        odom.pose.pose.position.x = 0.5
        odom.pose.pose.position.y = 0.12
        add("/global_odom", odom, 10**9 + 1000)
        add("/cmd_vel_nav", Twist(), 10**9 + 2000)
        add("/cmd_vel_nav", Twist(), 10**9 - 2000)
    streams, quality = extract(db, tmp_path, 900000000, 1100000000)
    assert quality["/cmd_vel_nav"]["backwards"] == 1
    assert quality["/received_global_plan"]["status"] == "FAIL"
    assert streams["/global_odom"][0]["stamp_ns"] == 10**9
    truth = np.array([[10**9, 0.5, 0.15, 0, 0.2, 0]])
    rows = compare(streams, truth, np.array([[0.0, 0.0], [1.0, 0.0]]), np.zeros(2))
    assert rows[0]["plan_peak_m"] == pytest.approx(0.1)
    assert rows[0]["estimate_xte_m"] == pytest.approx(0.12)
    assert rows[0]["truth_xte_m"] == pytest.approx(0.15)
    assert rows[0]["localization_m"] == pytest.approx(0.03)
    truth[:, 0] += 1e8
    assert (
        compare(streams, truth, np.array([[0.0, 0.0], [1.0, 0.0]]), np.zeros(2))[0][
            "truth_xte_m"
        ]
        is None
    )


def test_compare_controller_and_commands_with_age_limit():
    from experiments.phase3d.diagnose import compare

    t = 10**9
    plan = dict(
        receive_ns=t,
        stamp_ns=t,
        frame="map",
        path=[[0, 0, 0], [0.5, 0.1, 0], [1, 0, 0]],
    )
    od = dict(
        receive_ns=t, stamp_ns=t, frame="map", child="base_link", pose=[0.5, 0.12, 0]
    )
    streams = {
        "/plan": [plan],
        "/global_odom": [
            od,
            dict(od, receive_ns=t + 600000000, stamp_ns=t + 600000000),
        ],
        "/cmd_vel_nav": [dict(receive_ns=t, vx=0.2, wz=-0.1)],
        "/received_global_plan": [
            dict(plan, frame="base_link", path=[[0, -0.02, 0], [0.5, -0.12, 0]])
        ],
    }
    rows = compare(
        streams,
        np.array([[t, 0.5, 0.15, 0, 0.2, 0]]),
        np.array([[0.0, 0.0], [1.0, 0.0]]),
        np.zeros(2),
    )
    assert rows[0]["global_track_distance_m"] == pytest.approx(0.02)
    assert rows[0]["local_reference_distance_m"] == pytest.approx(0.02)
    assert rows[0]["nav_wz"] == -0.1
    assert rows[1]["nav_wz"] is None and rows[1]["local_reference_distance_m"] is None


def test_synthetic_run_end_to_end(tmp_path):
    """Minimal SQLite CDR fixture. No DDS, motion, simulation or archived data."""
    import hashlib
    import json
    import sqlite3
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.utilities import get_message
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from geozigzag.geometry import xy_to_ll
    from experiments.phase3d.diagnose import diagnose
    from experiments.phase3d.navigation import TOPICS
    import yaml

    nav = tmp_path / "navigation"
    bag = nav / "bag"
    execution = tmp_path / "studio_sessions/test/execution"
    world = tmp_path / "world"
    for folder in (bag, execution, world):
        folder.mkdir(parents=True)
    (bag / "metadata.yaml").write_text("synthetic: true")
    (world / "track.world").write_text("""<sdf><world><spherical_coordinates>
        <latitude_deg>42</latitude_deg><longitude_deg>-5</longitude_deg></spherical_coordinates>
        <model name="plant_1"><pose>.5 .4 0 0 0 0</pose><link><collision><geometry>
        <cylinder><radius>.01</radius></cylinder></geometry></collision></link></model></world></sdf>""")
    (world / "poses.csv").write_text(
        "header\n"
        + "".join(
            f"{t},.5,.05,0,0,0,0,1,0,0,0,0,0,0,1\n"
            for t in (995000000, 1000000000, 1005000000)
        )
    )
    (nav / "jabali_collision.json").write_text(
        json.dumps(dict(xy=[[-0.2, -0.1], [0.2, -0.1], [0.2, 0.1], [-0.2, 0.1]]))
    )
    raw = []
    goals = []
    for i in [0, 1]:
        lat, lon = xy_to_ll(i, 0.0, 42.0, -5.0)
        raw.append(dict(latitude=lat, longitude=lon, yaw=0))
        goals.append(dict(**raw[-1], source_indices=[i], map_x=i + 3, map_y=4))
    for folder in (execution, nav):
        (folder / "waypoints.yaml").write_text(yaml.safe_dump(dict(waypoints=raw)))
    (nav / "capture.json").write_text(
        json.dumps(
            dict(
                sha256={
                    p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in nav.iterdir()
                    if p.is_file()
                }
            )
        )
    )
    result = dict(
        dispatch_ns=995000000,
        terminal_ns=1005000000,
        accepted=True,
        status="MISSION_COMPLETE",
        goal_transitions=[],
        goals_map=goals,
    )
    (execution / "execution_result.json").write_text(json.dumps(result))
    with sqlite3.connect(bag / "fixture.db3") as conn:
        conn.executescript(
            "create table topics(id integer,name text,type text); create table messages(id integer primary key, topic_id integer,timestamp integer,data blob);"
        )
        for idx, (topic, kind) in enumerate(TOPICS.items()):
            msg = get_message(kind)()
            if hasattr(msg, "header"):
                msg.header.frame_id = "map"
                msg.header.stamp.sec = 1
            if topic == "/clock":
                msg.clock.sec = 1
            if topic == "/tf":
                for parent, child in [("map", "odom"), ("odom", "base_link")]:
                    tr = TransformStamped()
                    tr.header.frame_id = parent
                    tr.child_frame_id = child
                    tr.header.stamp.sec = 1
                    msg.transforms.append(tr)
            if kind == "nav_msgs/msg/Path":
                for x in (3.0, 4.0):
                    p = PoseStamped()
                    p.pose.position.x = x
                    p.pose.position.y = 4.0
                    msg.poses.append(p)
            if kind == "nav_msgs/msg/Odometry":
                msg.child_frame_id = "base_link"
                msg.pose.pose.position.x = 3.5
                msg.pose.pose.position.y = 4.02
            conn.execute("insert into topics values(?,?,?)", (idx, topic, kind))
            conn.execute(
                "insert into messages(topic_id,timestamp,data) values(?,?,?)",
                (idx, 10**9, serialize_message(msg)),
            )
    report = diagnose(tmp_path, tmp_path / "analysis")
    assert report["issues"] == []
    assert report["min_gap_m"] == pytest.approx(0.24)
    assert report["matched_leg_samples"] == 1
    assert (tmp_path / "analysis/comparison.csv").is_file()
    goals[1]["map_y"] += 0.1
    (execution / "execution_result.json").write_text(json.dumps(result))
    bad = diagnose(tmp_path, tmp_path / "rotated")
    assert "map axes or scale mismatch" in bad["issues"]
    assert not (tmp_path / "rotated/comparison.csv").exists()


def test_measured_footprint_requires_provenance_and_frame():
    from experiments.phase3d.diagnose import measured

    survey = dict(
        frame="base_link",
        units="m",
        robot_id="test",
        measurement_id="synthetic",
        xy=[[-0.2, -0.1], [0.2, -0.1], [0.2, 0.1], [-0.2, 0.1]],
    )
    assert measured(survey) == survey
    for wrong in (
        dict(frame="map"),
        dict(units="mm"),
        dict(measurement_id=""),
        dict(xy=[[0, 0], [1, 1]]),
    ):
        with pytest.raises(ValueError):
            measured({**survey, **wrong})


def test_capture_command_is_isolated_and_snapshots_plan(tmp_path, monkeypatch):
    from experiments.phase3d import navigation
    import json

    share = tmp_path / "install/geozigzag_gazebo/share/geozigzag_gazebo"
    for path in [
        share / "config/nav2/phase3c_nav2.yaml",
        share / "launch/phase3c_nav2.launch.py",
        tmp_path / "spawn_sim_only.yaml",
        tmp_path / "studio_sessions/test/mission/waypoints.yaml",
    ]:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("fixture")
    monkeypatch.setattr(
        navigation.subprocess, "check_output", lambda *a, **kw: "test-sha"
    )
    monkeypatch.setattr(navigation.subprocess, "Popen", lambda cmd, **kw: (cmd, kw))
    cmd, options = navigation.capture(tmp_path, tmp_path, 3.5)
    assert (
        options["env"]["ROS_DOMAIN_ID"] == "221"
        and options["env"]["ROS_LOCALHOST_ONLY"] == "1"
    )
    assert cmd[4:7] == ["ros2", "bag", "record"]
    assert (tmp_path / "navigation/waypoints.yaml").read_text() == "fixture"
    assert (
        json.loads((tmp_path / "navigation/capture.json").read_text())["min_spacing_m"]
        == 3.5
    )


def test_offline_boundary_only_contains_model():
    import json
    from pathlib import Path

    data = json.loads(Path(__file__).with_name("jabali_collision.json").read_text())
    assert set(data) == {
        "frame",
        "xy",
        "extent_m",
        "collisions",
        "parked",
        "urdf_sha256",
        "mesh_sha256",
    }
    assert data["frame"] == "base_link" and data["collisions"] == 46
    assert np.ptp(data["xy"], axis=0) == pytest.approx(data["extent_m"])
