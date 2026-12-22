import csv, json
from experiments.phase3b.terrain_score import score


def test_score_requires_phase3b_capture_and_simulated_drive(tmp_path):
    root = tmp_path / "run"
    (root / "world").mkdir(parents=True)
    (root / "drive").mkdir()
    (root / "capture.json").write_text(json.dumps({"terrain": {"level": "T1"}}))
    (root / "drive/terrain_drive.json").write_text(
        json.dumps({"simulation_only": True, "status": "completed"})
    )
    (root / "drive/telemetry.jsonl").write_text(
        "\n".join(
            [
                json.dumps({"kind": "clock", "sim_time_s": 0}),
                json.dumps(
                    {
                        "kind": "odom",
                        "sim_time_s": 1,
                        "x_m": 0,
                        "y_m": 0,
                        "z_m": 0.2,
                        "yaw_rad": 0,
                        "linear_x_mps": 0,
                    }
                ),
                json.dumps(
                    {"kind": "imu", "sim_time_s": 1, "roll_rad": 0, "pitch_rad": 0}
                ),
                json.dumps(
                    {
                        "kind": "joint_states",
                        "sim_time_s": 1,
                        "names": ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"],
                        "velocity_radps": [10, 10, 10, 10],
                    }
                ),
                json.dumps(
                    {
                        "kind": "joint_states",
                        "sim_time_s": 2,
                        "names": ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"],
                        "velocity_radps": [10, 10, 10, 10],
                    }
                ),
                json.dumps(
                    {
                        "kind": "odom",
                        "sim_time_s": 2,
                        "x_m": 1.9,
                        "y_m": 0,
                        "z_m": 0.2,
                        "yaw_rad": 0,
                        "linear_x_mps": 0.1,
                    }
                ),
            ]
        )
    )
    with (root / "world/poses.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("stamp_ns", "bx", "by", "bz", "bqx", "bqy", "bqz", "bqw"))
        w.writerows(
            [
                (0, 50, 50, 0.2, 0, 0, 0, 1),
                (1000000000, 1, 1, 0.2, 0, 0, 0, 1),
                (2000000000, 2.9, 1, 0.2, 0, 0, 0, 1),
            ]
        )
    (root / "world/contacts.csv").write_text(
        "stamp_ns,collision1,collision2,x,y,z,points\n1000000000,wildboar_sim::wheel::tire,terrain::ground,1,1,0,2\n"
    )
    result = score(root)
    assert result["terrain_level"] == "T1"
    assert result["pose"]["samples"] == 2
    assert result["pose"]["horizontal_displacement_m"] == 1.9
    assert result["drive"]["first_odom_sim_time_s"] == 1
    assert result["drive"]["odom_net_displacement_m"] == 1.9
    assert result["drive"]["wheel_slip"]["status"] == "computed"
    assert result["drive"]["wheel_slip"]["mean_wheel_travel_m"] == 0.8255
    assert result["drive"]["wheel_slip"]["signed_apparent_slip"] < 0


def test_simulation_only_gate(tmp_path):
    (tmp_path / "capture.json").write_text('{"terrain":{"level":"T0"}}')
    (tmp_path / "drive").mkdir()
    (tmp_path / "drive/terrain_drive.json").write_text(
        '{"simulation_only":false,"status":"completed"}'
    )
    try:
        score(tmp_path)
        assert False
    except ValueError as e:
        assert "simulation_only" in str(e)
